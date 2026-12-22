//! Construction inputs: `ConstructionPlaneInput`, `ConstructionAxisInput` and
//! `ConstructionPointInput`.
//!
//! An input belongs to a component and remembers only its last `setBy` call. A setter
//! checks the kinds of its arguments and the values it is given (an expression must
//! evaluate in the slot's unit, a proportional distance must lie in [0, 1]) and stores
//! them; the geometric work happens when the input is added.

use super::definition::{
    AxisDef, Definition, PlaneDef, PointDef, ProfileSpec, RefSpec, SlotUnit, SnapSpec, Value,
};
use super::entity::{
    ConstructionEntity, ConstructionKind, EdgeRef, FaceRef, PathDistanceType, PathMember,
    ProfileRef, SketchCurveRef, SketchPointRef, SketchRef, VertexRef,
};
use super::geometry::{AxisLine, PlaneFrame, SurfaceKind};
use super::messages as m;
use super::snap::ConstructionSnapPoint;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::types::{BodyKey, EntryKey, OccurrencePath, ValueInput};

/// How a construction plane input is defined.
// Value types that mirror the API definitions; references carry their geometry inline,
// so boxing variants is not worth the ergonomic cost.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum PlaneSetting {
    /// `setByPlane`.
    ByPlane(PlaneFrame),
    /// `setByOffset`.
    Offset {
        /// The planar entity.
        planar: ConstructionEntity,
        /// The signed offset.
        offset: ValueInput,
    },
    /// `setByAngle`.
    Angle {
        /// The linear entity.
        linear: ConstructionEntity,
        /// The angle.
        angle: ValueInput,
        /// The reference.
        planar: Option<ConstructionEntity>,
    },
    /// `setByAngleOnCurvedFace`.
    AngleOnCurvedFace {
        /// The cylindrical or conical face.
        face: ConstructionEntity,
        /// The angle.
        angle: ValueInput,
        /// The reference.
        planar: Option<ConstructionEntity>,
    },
    /// `setByTangent`.
    Tangent {
        /// The cylindrical or conical face.
        face: ConstructionEntity,
        /// The angle.
        angle: ValueInput,
        /// The reference.
        planar: Option<ConstructionEntity>,
    },
    /// `setByTwoPlanes`.
    TwoPlanes {
        /// The first planar entity.
        one: ConstructionEntity,
        /// The second planar entity.
        two: ConstructionEntity,
    },
    /// `setByTwoEdges`.
    TwoEdges {
        /// The first linear entity.
        one: ConstructionEntity,
        /// The second linear entity.
        two: ConstructionEntity,
    },
    /// `setByThreePoints`.
    ThreePoints {
        /// The first point.
        one: ConstructionEntity,
        /// The second point.
        two: ConstructionEntity,
        /// The third point.
        three: ConstructionEntity,
    },
    /// `setByThreeSnapPoints`.
    ThreeSnapPoints {
        /// The first snap point.
        one: ConstructionSnapPoint,
        /// The second snap point.
        two: ConstructionSnapPoint,
        /// The third snap point.
        three: ConstructionSnapPoint,
    },
    /// `setByTangentAtPoint`.
    TangentAtPoint {
        /// The face.
        face: ConstructionEntity,
        /// The point.
        point: ConstructionEntity,
    },
    /// `setByDistanceOnPath` (retired; proportional only).
    DistanceOnPath {
        /// The path entity.
        path: ConstructionEntity,
        /// The fraction.
        distance: ValueInput,
    },
    /// `setByPath`.
    Path {
        /// The path.
        path: ConstructionEntity,
        /// Proportional or physical.
        distance_type: PathDistanceType,
        /// The distance.
        distance: ValueInput,
    },
    /// `setByPathToObject`.
    PathToObject {
        /// The path.
        path: ConstructionEntity,
        /// The object projected onto the path.
        to_object: ConstructionEntity,
        /// The offset along the path.
        offset: ValueInput,
    },
    /// `setByOffsetThroughPoint`.
    OffsetThroughPoint {
        /// The planar entity.
        planar: ConstructionEntity,
        /// The point.
        point: ConstructionEntity,
    },
    /// `setByPerpendicularToPlane`.
    PerpendicularToPlane {
        /// The planar entity.
        planar: ConstructionEntity,
        /// The offset along the new normal.
        distance: Option<ValueInput>,
        /// The entity the plane passes through.
        reference: Option<ConstructionEntity>,
        /// Whether the plane follows the U direction.
        use_u: bool,
    },
}

/// How a construction axis input is defined.
// Value types that mirror the API definitions; references carry their geometry inline,
// so boxing variants is not worth the ergonomic cost.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum AxisSetting {
    /// `setByLine`.
    Line(AxisLine),
    /// `setByCircularFace`.
    CircularFace(ConstructionEntity),
    /// `setByPerpendicularAtPoint`.
    PerpendicularAtPoint {
        /// The face.
        face: ConstructionEntity,
        /// The point.
        point: ConstructionEntity,
    },
    /// `setByTwoPlanes`.
    TwoPlanes {
        /// The first planar entity.
        one: ConstructionEntity,
        /// The second planar entity.
        two: ConstructionEntity,
    },
    /// `setByTwoPoints`.
    TwoPoints {
        /// The first point.
        one: ConstructionEntity,
        /// The second point.
        two: ConstructionEntity,
    },
    /// `setByTwoSnapPoints`.
    TwoSnapPoints {
        /// The first snap point.
        one: ConstructionSnapPoint,
        /// The second snap point.
        two: ConstructionSnapPoint,
    },
    /// `setByEdge`.
    Edge(ConstructionEntity),
    /// `setByNormalToFaceAtPoint`.
    NormalToFaceAtPoint {
        /// The face.
        face: ConstructionEntity,
        /// The point.
        point: ConstructionEntity,
    },
    /// `setByNormalToFaceAtSnapPoint`.
    NormalToFaceAtSnapPoint {
        /// The face.
        face: ConstructionEntity,
        /// The snap point.
        snap: ConstructionSnapPoint,
    },
}

/// How a construction point input is defined.
// Value types that mirror the API definitions; references carry their geometry inline,
// so boxing variants is not worth the ergonomic cost.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum PointSetting {
    /// `setByTwoEdges`.
    TwoEdges {
        /// The first line.
        one: ConstructionEntity,
        /// The second line.
        two: ConstructionEntity,
    },
    /// `setByThreePlanes`.
    ThreePlanes {
        /// The first plane.
        one: ConstructionEntity,
        /// The second plane.
        two: ConstructionEntity,
        /// The third plane.
        three: ConstructionEntity,
    },
    /// `setByEdgePlane`.
    EdgePlane {
        /// The line.
        edge: ConstructionEntity,
        /// The plane.
        plane: ConstructionEntity,
    },
    /// `setByCenter`.
    Center(ConstructionEntity),
    /// `setByPoint`.
    Point(ConstructionEntity),
    /// `setByDistanceOnPath` (retired; proportional only).
    DistanceOnPath {
        /// The path entity.
        path: ConstructionEntity,
        /// The fraction.
        distance: ValueInput,
    },
    /// `setByPath`.
    Path {
        /// The path.
        path: ConstructionEntity,
        /// Proportional or physical.
        distance_type: PathDistanceType,
        /// The distance.
        distance: ValueInput,
    },
    /// `setBySnapPoint`.
    SnapPoint(ConstructionSnapPoint),
}

/// A construction input of a component: `ConstructionPlaneInput`,
/// `ConstructionAxisInput` or `ConstructionPointInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstructionInput<S> {
    pub(crate) design: u64,
    pub(crate) component: u64,
    pub(crate) creation_occurrence: Option<OccurrencePath>,
    pub(crate) target: Option<EntryKey>,
    pub(crate) extended: bool,
    pub(crate) setting: Option<S>,
}

/// `ConstructionPlaneInput`.
pub type ConstructionPlaneInput = ConstructionInput<PlaneSetting>;
/// `ConstructionAxisInput`.
pub type ConstructionAxisInput = ConstructionInput<AxisSetting>;
/// `ConstructionPointInput`.
pub type ConstructionPointInput = ConstructionInput<PointSetting>;

impl<S> ConstructionInput<S> {
    pub(crate) const fn new(
        design: u64,
        component: u64,
        occurrence: Option<OccurrencePath>,
    ) -> Self {
        Self {
            design,
            component,
            creation_occurrence: occurrence,
            target: None,
            extended: false,
            setting: None,
        }
    }

    /// The stored definition (the last `setBy` call), if any.
    #[must_use]
    pub const fn setting(&self) -> Option<&S> {
        self.setting.as_ref()
    }

    /// `creationOccurrence`.
    #[must_use]
    pub fn creation_occurrence(&self) -> Option<OccurrencePath> {
        self.creation_occurrence.clone()
    }

    /// Sets `creationOccurrence`.
    ///
    /// # Errors
    /// Code 3 for an occurrence of another design or one that no longer exists.
    pub fn set_creation_occurrence(
        &mut self,
        design: &Design,
        occurrence: Option<OccurrencePath>,
    ) -> DesignResult<bool> {
        api(|| {
            if let Some(o) = &occurrence {
                design
                    .path_indices(o)
                    .map_err(|_| DesignError::bad_call(m::invalid_argument("occurrence")))?;
            }
            self.creation_occurrence = occurrence;
            Ok(true)
        })
    }

    /// `targetBaseOrFormFeature`.
    #[must_use]
    pub const fn target_base_or_form_feature(&self) -> Option<EntryKey> {
        self.target
    }

    /// Sets `targetBaseOrFormFeature`: a base or form feature of the design, or `None`
    /// for no association.
    ///
    /// # Errors
    /// Code 3 when the entry is not a base or form feature of this design.
    pub fn set_target_base_or_form_feature(
        &mut self,
        design: &Design,
        feature: Option<EntryKey>,
    ) -> DesignResult<bool> {
        api(|| {
            if let Some(f) = feature
                && !design.is_base_or_form_feature(f)
            {
                return Err(DesignError::bad_call(m::TARGET_FEATURE));
            }
            self.target = feature;
            Ok(true)
        })
    }

    pub(crate) fn store(&mut self, design: &Design, setting: S) -> DesignResult<bool> {
        if design.state.uid != self.design {
            return Err(DesignError::bad_call(m::OTHER_DESIGN));
        }
        self.setting = Some(setting);
        Ok(true)
    }
}

impl ConstructionPlaneInput {
    /// `isExtended`.
    #[must_use]
    pub const fn is_extended(&self) -> bool {
        self.extended
    }

    /// Sets `isExtended`.
    pub fn set_is_extended(&mut self, on: bool) {
        self.extended = on;
    }

    /// `setByPlane`: a fixed plane (direct designs and base features only).
    ///
    /// # Errors
    /// Code 3 for a degenerate plane.
    pub fn set_by_plane(&mut self, design: &Design, plane: PlaneFrame) -> DesignResult<bool> {
        api(|| {
            if !plane.is_finite()
                || PlaneFrame::from_axes(plane.origin, plane.u_direction, plane.v_direction)
                    .is_none()
            {
                return Err(DesignError::bad_call(m::invalid_argument("plane")));
            }
            self.store(design, PlaneSetting::ByPlane(plane))
        })
    }

    /// `setByOffset`.
    ///
    /// # Errors
    /// Code 3 for an argument of the wrong kind or a value that does not evaluate to a
    /// length.
    pub fn set_by_offset(
        &mut self,
        design: &Design,
        planar: &ConstructionEntity,
        offset: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_planar(planar, "planarEntity")?;
            design.check_value(offset, SlotUnit::Length, "offset")?;
            self.store(
                design,
                PlaneSetting::Offset {
                    planar: planar.clone(),
                    offset: offset.clone(),
                },
            )
        })
    }

    /// `setByAngle`.
    ///
    /// # Errors
    /// Code 3 for a linear entity that is not straight, a reference of an unsupported
    /// kind or an angle that does not evaluate.
    pub fn set_by_angle(
        &mut self,
        design: &Design,
        linear: &ConstructionEntity,
        angle: &ValueInput,
        planar: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_linear(linear, "linearEntity")?;
            design.check_value(angle, SlotUnit::Angle, "angle")?;
            if let Some(r) = planar {
                design.check_angle_reference(r)?;
            }
            self.store(
                design,
                PlaneSetting::Angle {
                    linear: linear.clone(),
                    angle: angle.clone(),
                    planar: planar.cloned(),
                },
            )
        })
    }

    /// `setByAngleOnCurvedFace`.
    ///
    /// # Errors
    /// Code 3 for a face that is neither cylindrical nor conical, a reference that is not
    /// planar, or an angle that does not evaluate.
    pub fn set_by_angle_on_curved_face(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
        angle: &ValueInput,
        planar: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_curved_face(face, "curvedFace")?;
            design.check_value(angle, SlotUnit::Angle, "angle")?;
            if let Some(r) = planar {
                design.check_planar(r, "planarEntity")?;
            }
            self.store(
                design,
                PlaneSetting::AngleOnCurvedFace {
                    face: face.clone(),
                    angle: angle.clone(),
                    planar: planar.cloned(),
                },
            )
        })
    }

    /// `setByTangent`.
    ///
    /// # Errors
    /// As [`ConstructionPlaneInput::set_by_angle_on_curved_face`] (argument
    /// `tangentFace`).
    pub fn set_by_tangent(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
        angle: &ValueInput,
        planar: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_curved_face(face, "tangentFace")?;
            design.check_value(angle, SlotUnit::Angle, "angle")?;
            if let Some(r) = planar {
                design.check_planar(r, "planarEntity")?;
            }
            self.store(
                design,
                PlaneSetting::Tangent {
                    face: face.clone(),
                    angle: angle.clone(),
                    planar: planar.cloned(),
                },
            )
        })
    }

    /// `setByTwoPlanes` (the mid-plane).
    ///
    /// # Errors
    /// Code 3 for an entity that is not planar.
    pub fn set_by_two_planes(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_planar(one, "planarEntity1")?;
            design.check_planar(two, "planarEntity2")?;
            self.store(
                design,
                PlaneSetting::TwoPlanes {
                    one: one.clone(),
                    two: two.clone(),
                },
            )
        })
    }

    /// `setByTwoEdges`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not straight.
    pub fn set_by_two_edges(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_linear(one, "linearEntity1")?;
            design.check_linear(two, "linearEntity2")?;
            self.store(
                design,
                PlaneSetting::TwoEdges {
                    one: one.clone(),
                    two: two.clone(),
                },
            )
        })
    }

    /// `setByThreePoints`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not a point.
    pub fn set_by_three_points(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
        three: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_point(one, "pointEntity1")?;
            design.check_point(two, "pointEntity2")?;
            design.check_point(three, "pointEntity3")?;
            self.store(
                design,
                PlaneSetting::ThreePoints {
                    one: one.clone(),
                    two: two.clone(),
                    three: three.clone(),
                },
            )
        })
    }

    /// `setByThreeSnapPoints`.
    ///
    /// # Errors
    /// Code 3 for a missing snap point, one message per argument.
    pub fn set_by_three_snap_points(
        &mut self,
        design: &Design,
        one: Option<&ConstructionSnapPoint>,
        two: Option<&ConstructionSnapPoint>,
        three: Option<&ConstructionSnapPoint>,
    ) -> DesignResult<bool> {
        api(|| {
            const METHOD: &str = "ConstructionPlaneInput.setByThreeSnapPoints";
            let one = snap_arg(design, one, METHOD, "snapPointOne")?;
            let two = snap_arg(design, two, METHOD, "snapPointTwo")?;
            let three = snap_arg(design, three, METHOD, "snapPointThree")?;
            self.store(
                design,
                PlaneSetting::ThreeSnapPoints {
                    one: one.clone(),
                    two: two.clone(),
                    three: three.clone(),
                },
            )
        })
    }

    /// `setByTangentAtPoint`.
    ///
    /// # Errors
    /// Code 3 for a face argument that is not a face or a point that is not a point.
    pub fn set_by_tangent_at_point(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
        point: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_face(face, "tangentFace")?;
            design.check_point(point, "pointEntity")?;
            self.store(
                design,
                PlaneSetting::TangentAtPoint {
                    face: face.clone(),
                    point: point.clone(),
                },
            )
        })
    }

    /// `setByDistanceOnPath` (retired): a proportional distance in [0, 1].
    ///
    /// # Errors
    /// Code 3 for a path of the wrong kind or a fraction outside [0, 1].
    pub fn set_by_distance_on_path(
        &mut self,
        design: &Design,
        path: &ConstructionEntity,
        distance: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_path(path)?;
            design.check_path_distance(PathDistanceType::Proportional, distance)?;
            self.store(
                design,
                PlaneSetting::DistanceOnPath {
                    path: path.clone(),
                    distance: distance.clone(),
                },
            )
        })
    }

    /// `setByPath`.
    ///
    /// # Errors
    /// Code 3 for a path of the wrong kind, a proportional distance outside [0, 1] or a
    /// physical distance that is not a length.
    pub fn set_by_path(
        &mut self,
        design: &Design,
        path: &ConstructionEntity,
        distance_type: PathDistanceType,
        distance: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_path(path)?;
            design.check_path_distance(distance_type, distance)?;
            self.store(
                design,
                PlaneSetting::Path {
                    path: path.clone(),
                    distance_type,
                    distance: distance.clone(),
                },
            )
        })
    }

    /// `setByPathToObject`.
    ///
    /// # Errors
    /// Code 3 for a path or to-object of the wrong kind or an offset that is not a length.
    pub fn set_by_path_to_object(
        &mut self,
        design: &Design,
        path: &ConstructionEntity,
        to_object: &ConstructionEntity,
        offset: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_path(path)?;
            design.check_to_object(to_object)?;
            design.check_value(offset, SlotUnit::Length, "offset")?;
            self.store(
                design,
                PlaneSetting::PathToObject {
                    path: path.clone(),
                    to_object: to_object.clone(),
                    offset: offset.clone(),
                },
            )
        })
    }

    /// `setByOffsetThroughPoint`.
    ///
    /// # Errors
    /// Code 3 for an argument of the wrong kind.
    pub fn set_by_offset_through_point(
        &mut self,
        design: &Design,
        planar: &ConstructionEntity,
        point: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_planar(planar, "planarEntity")?;
            design.check_point(point, "point")?;
            self.store(
                design,
                PlaneSetting::OffsetThroughPoint {
                    planar: planar.clone(),
                    point: point.clone(),
                },
            )
        })
    }

    /// `setByPerpendicularToPlane`.
    ///
    /// # Errors
    /// Code 3 for a planar entity or reference of an unsupported kind, a sketch without
    /// profiles, or a distance that is not a length.
    pub fn set_by_perpendicular_to_plane(
        &mut self,
        design: &Design,
        planar: &ConstructionEntity,
        distance: Option<&ValueInput>,
        reference: Option<&ConstructionEntity>,
        use_u: bool,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_perpendicular(planar, reference)?;
            if let Some(d) = distance {
                design.check_value(d, SlotUnit::Length, "distance")?;
            }
            self.store(
                design,
                PlaneSetting::PerpendicularToPlane {
                    planar: planar.clone(),
                    distance: distance.cloned(),
                    reference: reference.cloned(),
                    use_u,
                },
            )
        })
    }
}

impl ConstructionAxisInput {
    /// `isExtended`.
    #[must_use]
    pub const fn is_extended(&self) -> bool {
        self.extended
    }

    /// Sets `isExtended`.
    pub fn set_is_extended(&mut self, on: bool) {
        self.extended = on;
    }

    /// `setByLine`: a fixed line (direct designs and base features only).
    ///
    /// # Errors
    /// Code 3 for a degenerate line.
    pub fn set_by_line(&mut self, design: &Design, line: AxisLine) -> DesignResult<bool> {
        api(|| {
            let Some(line) = AxisLine::new(line.origin, line.direction)
                .filter(|l| super::geometry::finite(l.origin))
            else {
                return Err(DesignError::bad_call(m::invalid_argument("line")));
            };
            self.store(design, AxisSetting::Line(line))
        })
    }

    /// `setByCircularFace`.
    ///
    /// # Errors
    /// Code 3 for a face that is not cylindrical, conical or toroidal.
    pub fn set_by_circular_face(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_face(face, "circularFace")?;
            if !matches!(
                face_kind(face),
                Some(SurfaceKind::Cylinder | SurfaceKind::Cone | SurfaceKind::Torus)
            ) {
                return Err(DesignError::bad_call(m::NOT_CIRCULAR_FACE));
            }
            self.store(design, AxisSetting::CircularFace(face.clone()))
        })
    }

    /// `setByPerpendicularAtPoint`.
    ///
    /// # Errors
    /// Code 3 for a face that is not a face or a point that is not a point.
    pub fn set_by_perpendicular_at_point(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
        point: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_face(face, "face")?;
            design.check_point(point, "point")?;
            self.store(
                design,
                AxisSetting::PerpendicularAtPoint {
                    face: face.clone(),
                    point: point.clone(),
                },
            )
        })
    }

    /// `setByTwoPlanes`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not planar.
    pub fn set_by_two_planes(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_planar(one, "planarEntity1")?;
            design.check_planar(two, "planarEntity2")?;
            self.store(
                design,
                AxisSetting::TwoPlanes {
                    one: one.clone(),
                    two: two.clone(),
                },
            )
        })
    }

    /// `setByTwoPoints`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not a point.
    pub fn set_by_two_points(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_point(one, "pointEntity1")?;
            design.check_point(two, "pointEntity2")?;
            self.store(
                design,
                AxisSetting::TwoPoints {
                    one: one.clone(),
                    two: two.clone(),
                },
            )
        })
    }

    /// `setByTwoSnapPoints`.
    ///
    /// # Errors
    /// Code 3 for a missing snap point.
    pub fn set_by_two_snap_points(
        &mut self,
        design: &Design,
        one: Option<&ConstructionSnapPoint>,
        two: Option<&ConstructionSnapPoint>,
    ) -> DesignResult<bool> {
        api(|| {
            const METHOD: &str = "ConstructionAxisInput.setByTwoSnapPoints";
            let one = snap_arg(design, one, METHOD, "snapPointOne")?;
            let two = snap_arg(design, two, METHOD, "snapPointTwo")?;
            if super::geometry::p3(one.point).distance_to(super::geometry::p3(two.point))
                <= super::geometry::POINT_TOLERANCE
            {
                return Err(DesignError::bad_call(m::SNAP_COINCIDENT));
            }
            self.store(
                design,
                AxisSetting::TwoSnapPoints {
                    one: one.clone(),
                    two: two.clone(),
                },
            )
        })
    }

    /// `setByEdge`.
    ///
    /// # Errors
    /// Code 3 for an entity that is neither straight nor circular.
    pub fn set_by_edge(
        &mut self,
        design: &Design,
        edge: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_handle(edge, "edgeEntity")?;
            let ok = is_linear(edge)
                || matches!(edge, ConstructionEntity::Edge(e) if e.curve.is_conic());
            if !ok {
                return Err(DesignError::bad_call(m::invalid_argument("edgeEntity")));
            }
            self.store(design, AxisSetting::Edge(edge.clone()))
        })
    }

    /// `setByNormalToFaceAtPoint`.
    ///
    /// # Errors
    /// Code 3 for a face that is not a face or a point that is not a point.
    pub fn set_by_normal_to_face_at_point(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
        point: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_face(face, "face")?;
            design.check_point(point, "pointEntity")?;
            self.store(
                design,
                AxisSetting::NormalToFaceAtPoint {
                    face: face.clone(),
                    point: point.clone(),
                },
            )
        })
    }

    /// `setByNormalToFaceAtSnapPoint`.
    ///
    /// # Errors
    /// Code 3 for a face that is not a face or a missing snap point.
    pub fn set_by_normal_to_face_at_snap_point(
        &mut self,
        design: &Design,
        face: &ConstructionEntity,
        snap: Option<&ConstructionSnapPoint>,
    ) -> DesignResult<bool> {
        api(|| {
            const METHOD: &str = "ConstructionAxisInput.setByNormalToFaceAtSnapPoint";
            if !matches!(face, ConstructionEntity::Face(_))
                || design.check_handle(face, "face").is_err()
            {
                return Err(DesignError::bad_call(m::snap(
                    METHOD,
                    "invalid argument face.",
                )));
            }
            let snap = snap_arg(design, snap, METHOD, "snapPoint")?;
            self.store(
                design,
                AxisSetting::NormalToFaceAtSnapPoint {
                    face: face.clone(),
                    snap: snap.clone(),
                },
            )
        })
    }
}

impl ConstructionPointInput {
    /// `setByTwoEdges`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not straight.
    pub fn set_by_two_edges(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_linear(one, "edgeOne")?;
            design.check_linear(two, "edgeTwo")?;
            self.store(
                design,
                PointSetting::TwoEdges {
                    one: one.clone(),
                    two: two.clone(),
                },
            )
        })
    }

    /// `setByThreePlanes`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not planar.
    pub fn set_by_three_planes(
        &mut self,
        design: &Design,
        one: &ConstructionEntity,
        two: &ConstructionEntity,
        three: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_planar(one, "planeOne")?;
            design.check_planar(two, "planeTwo")?;
            design.check_planar(three, "planeThree")?;
            self.store(
                design,
                PointSetting::ThreePlanes {
                    one: one.clone(),
                    two: two.clone(),
                    three: three.clone(),
                },
            )
        })
    }

    /// `setByEdgePlane`.
    ///
    /// # Errors
    /// Code 3 for a line that is not straight or a plane that is not planar.
    pub fn set_by_edge_plane(
        &mut self,
        design: &Design,
        edge: &ConstructionEntity,
        plane: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_linear(edge, "edge")?;
            design.check_planar(plane, "plane")?;
            self.store(
                design,
                PointSetting::EdgePlane {
                    edge: edge.clone(),
                    plane: plane.clone(),
                },
            )
        })
    }

    /// `setByCenter`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not a sphere or torus face or a circular edge or
    /// sketch curve.
    pub fn set_by_center(
        &mut self,
        design: &Design,
        entity: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_handle(entity, "circularEntity")?;
            let ok = match entity {
                ConstructionEntity::Face(f) => {
                    matches!(f.surface.kind(), SurfaceKind::Sphere | SurfaceKind::Torus)
                }
                ConstructionEntity::Edge(e) => e.curve.is_circular(),
                ConstructionEntity::SketchCurve(c) => c.curve.is_circular(),
                _ => false,
            };
            if !ok {
                return Err(DesignError::bad_call(m::invalid_argument("circularEntity")));
            }
            self.store(design, PointSetting::Center(entity.clone()))
        })
    }

    /// `setByPoint`.
    ///
    /// # Errors
    /// Code 3 for an entity that is not a point.
    pub fn set_by_point(
        &mut self,
        design: &Design,
        point: &ConstructionEntity,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_point(point, "point")?;
            self.store(design, PointSetting::Point(point.clone()))
        })
    }

    /// `setByDistanceOnPath` (retired): a proportional distance in [0, 1].
    ///
    /// # Errors
    /// Code 3 for a path of the wrong kind or a fraction outside [0, 1].
    pub fn set_by_distance_on_path(
        &mut self,
        design: &Design,
        path: &ConstructionEntity,
        distance: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_path(path)?;
            design.check_path_distance(PathDistanceType::Proportional, distance)?;
            self.store(
                design,
                PointSetting::DistanceOnPath {
                    path: path.clone(),
                    distance: distance.clone(),
                },
            )
        })
    }

    /// `setByPath`.
    ///
    /// # Errors
    /// As [`ConstructionPlaneInput::set_by_path`].
    pub fn set_by_path(
        &mut self,
        design: &Design,
        path: &ConstructionEntity,
        distance_type: PathDistanceType,
        distance: &ValueInput,
    ) -> DesignResult<bool> {
        api(|| {
            design.check_path(path)?;
            design.check_path_distance(distance_type, distance)?;
            self.store(
                design,
                PointSetting::Path {
                    path: path.clone(),
                    distance_type,
                    distance: distance.clone(),
                },
            )
        })
    }

    /// `setBySnapPoint`.
    ///
    /// # Errors
    /// Code 3 for a missing snap point.
    pub fn set_by_snap_point(
        &mut self,
        design: &Design,
        snap: Option<&ConstructionSnapPoint>,
    ) -> DesignResult<bool> {
        api(|| {
            let snap = snap_arg(
                design,
                snap,
                "ConstructionPointInput.setBySnapPoint",
                "snapPoint",
            )?;
            self.store(design, PointSetting::SnapPoint(snap.clone()))
        })
    }
}

/// A snap point argument, or the message for a missing one.
///
/// A snap point made in another design has no object path in this one; one whose host
/// no longer exists cannot give parametric snap data.
pub(crate) fn snap_arg<'a>(
    design: &Design,
    snap: Option<&'a ConstructionSnapPoint>,
    method: &str,
    argument: &str,
) -> DesignResult<&'a ConstructionSnapPoint> {
    let snap = snap.ok_or_else(|| DesignError::bad_call(m::snap_null(method, argument)))?;
    if snap.design != design.state.uid {
        return Err(DesignError::bad_call(m::snap_no_path(method, argument)));
    }
    if design.check_handle(&snap.entity, argument).is_err() {
        return Err(DesignError::bad_call(m::snap_no_data(method, argument)));
    }
    Ok(snap)
}

/// Whether an entity is straight: a transient line, a straight edge or sketch curve, or
/// a construction axis.
pub(crate) fn is_linear(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Line(_) => true,
        ConstructionEntity::Edge(edge) => edge.curve.is_linear(),
        ConstructionEntity::SketchCurve(c) => c.curve.is_linear(),
        ConstructionEntity::Construction(k) => k.kind == ConstructionKind::Axis,
        _ => false,
    }
}

/// Whether an entity is a point: a transient point, a vertex, a sketch point or a
/// construction point.
pub(crate) fn is_point(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Point(_)
        | ConstructionEntity::Vertex(_)
        | ConstructionEntity::SketchPoint(_) => true,
        ConstructionEntity::Construction(k) => k.kind == ConstructionKind::Point,
        _ => false,
    }
}

/// Whether an entity is planar: a transient plane, a planar face, a construction plane
/// or a profile.
pub(crate) fn is_planar(e: &ConstructionEntity) -> bool {
    match e {
        ConstructionEntity::Plane(_) | ConstructionEntity::Profile(_) => true,
        ConstructionEntity::Face(f) => f.surface.kind() == SurfaceKind::Plane,
        ConstructionEntity::Construction(k) => k.kind == ConstructionKind::Plane,
        _ => false,
    }
}

/// The surface kind of a face entity.
pub(crate) fn face_kind(e: &ConstructionEntity) -> Option<SurfaceKind> {
    match e {
        ConstructionEntity::Face(f) => Some(f.surface.kind()),
        _ => None,
    }
}

impl Design {
    /// Checks that an entity handle belongs to this design and exists at the marker.
    pub(crate) fn check_handle(&self, e: &ConstructionEntity, argument: &str) -> DesignResult<()> {
        let bad = || DesignError::bad_call(m::invalid_argument(argument));
        let uid = self.state.uid;
        let body_ok = |b: &Option<BodyKey>| b.is_none_or(|b| b.design == uid);
        let sketch_ok = |k: &EntryKey| {
            k.design == uid
                && matches!(
                    self.state.entry(k.index).map(|e| &e.data),
                    Some(crate::state::EntryData::Sketch { .. })
                )
        };
        let ok = match e {
            ConstructionEntity::Plane(f) => f.is_finite(),
            ConstructionEntity::Point(p) => super::geometry::finite(*p),
            ConstructionEntity::Line(l) => {
                super::geometry::finite(l.origin) && super::geometry::finite(l.direction)
            }
            ConstructionEntity::Construction(k) => self.construction_key_live(k),
            ConstructionEntity::Face(f) => body_ok(&f.body),
            ConstructionEntity::Edge(edge) => body_ok(&edge.body),
            ConstructionEntity::Vertex(v) => body_ok(&v.body),
            ConstructionEntity::SketchPoint(p) => sketch_ok(&p.sketch),
            ConstructionEntity::SketchCurve(c) => sketch_ok(&c.sketch),
            ConstructionEntity::Profile(p) => sketch_ok(&p.sketch),
            ConstructionEntity::Sketch(s) => sketch_ok(&s.sketch),
            ConstructionEntity::Path(members) => {
                !members.is_empty()
                    && members.iter().all(|m| match m {
                        PathMember::Edge(edge) => body_ok(&edge.body),
                        PathMember::SketchCurve(c) => sketch_ok(&c.sketch),
                    })
            }
            ConstructionEntity::Other(_) => false,
        };
        if ok { Ok(()) } else { Err(bad()) }
    }

    pub(crate) fn check_planar(&self, e: &ConstructionEntity, argument: &str) -> DesignResult<()> {
        self.check_handle(e, argument)?;
        if matches!(e, ConstructionEntity::Face(_)) && !is_planar(e) {
            return Err(DesignError::bad_call(m::not_planar(argument)));
        }
        if !is_planar(e) {
            return Err(DesignError::bad_call(m::invalid_argument(argument)));
        }
        Ok(())
    }

    pub(crate) fn check_linear(&self, e: &ConstructionEntity, argument: &str) -> DesignResult<()> {
        self.check_handle(e, argument)?;
        if matches!(
            e,
            ConstructionEntity::Edge(_) | ConstructionEntity::SketchCurve(_)
        ) && !is_linear(e)
        {
            return Err(DesignError::bad_call(m::not_linear(argument)));
        }
        if !is_linear(e) {
            return Err(DesignError::bad_call(m::invalid_argument(argument)));
        }
        Ok(())
    }

    pub(crate) fn check_point(&self, e: &ConstructionEntity, argument: &str) -> DesignResult<()> {
        self.check_handle(e, argument)?;
        if !is_point(e) {
            return Err(DesignError::bad_call(m::invalid_argument(argument)));
        }
        Ok(())
    }

    pub(crate) fn check_face(&self, e: &ConstructionEntity, argument: &str) -> DesignResult<()> {
        self.check_handle(e, argument)?;
        if !matches!(e, ConstructionEntity::Face(_)) {
            return Err(DesignError::bad_call(m::invalid_argument(argument)));
        }
        Ok(())
    }

    pub(crate) fn check_curved_face(
        &self,
        e: &ConstructionEntity,
        argument: &str,
    ) -> DesignResult<()> {
        self.check_face(e, argument)?;
        if !matches!(
            face_kind(e),
            Some(SurfaceKind::Cylinder | SurfaceKind::Cone)
        ) {
            return Err(DesignError::bad_call(m::NOT_CYLINDER_OR_CONE));
        }
        Ok(())
    }

    fn check_angle_reference(&self, e: &ConstructionEntity) -> DesignResult<()> {
        self.check_handle(e, "planarEntity")?;
        if is_planar(e) || is_linear(e) || is_point(e) {
            Ok(())
        } else {
            Err(DesignError::bad_call(m::ANGLE_REFERENCE_KIND))
        }
    }

    pub(crate) fn check_path(&self, e: &ConstructionEntity) -> DesignResult<()> {
        let ok = matches!(
            e,
            ConstructionEntity::Edge(_)
                | ConstructionEntity::SketchCurve(_)
                | ConstructionEntity::Path(_)
        );
        if !ok {
            return Err(DesignError::bad_call(m::PATH_KIND));
        }
        self.check_handle(e, "pathEntity")
    }

    fn check_to_object(&self, e: &ConstructionEntity) -> DesignResult<()> {
        let ok = match e {
            ConstructionEntity::Vertex(_) | ConstructionEntity::SketchPoint(_) => true,
            ConstructionEntity::Construction(k) => k.kind == ConstructionKind::Point,
            _ => false,
        };
        if !ok {
            return Err(DesignError::bad_call(m::TO_OBJECT_KIND));
        }
        self.check_handle(e, "toObject")
    }

    fn check_perpendicular(
        &self,
        planar: &ConstructionEntity,
        reference: Option<&ConstructionEntity>,
    ) -> DesignResult<()> {
        let curved = match planar {
            ConstructionEntity::Face(f) => match f.surface.kind() {
                SurfaceKind::Plane => false,
                SurfaceKind::Cylinder | SurfaceKind::Cone | SurfaceKind::Torus => true,
                _ => return Err(DesignError::bad_call(m::PERPENDICULAR_PLANAR_KIND)),
            },
            ConstructionEntity::Construction(k) if k.kind == ConstructionKind::Plane => false,
            ConstructionEntity::Profile(_) => false,
            ConstructionEntity::Sketch(s) => {
                if s.profiles.is_empty() {
                    return Err(DesignError::bad_call(m::SKETCH_NO_PROFILES));
                }
                false
            }
            _ => return Err(DesignError::bad_call(m::PERPENDICULAR_PLANAR_KIND)),
        };
        self.check_handle(planar, "planarEntity")?;
        if let Some(r) = reference {
            self.check_handle(r, "referenceEntity")?;
            let point = matches!(
                r,
                ConstructionEntity::Vertex(_) | ConstructionEntity::SketchPoint(_)
            ) || matches!(r, ConstructionEntity::Construction(k) if k.kind == ConstructionKind::Point);
            let plane = matches!(r, ConstructionEntity::Face(_))
                || matches!(r, ConstructionEntity::Construction(k) if k.kind == ConstructionKind::Plane);
            if !point && !plane {
                return Err(DesignError::bad_call(m::PERPENDICULAR_REFERENCE_KIND));
            }
            if curved && plane {
                return Err(DesignError::bad_call(m::PERPENDICULAR_CURVED_REFERENCE));
            }
            if matches!(r, ConstructionEntity::Face(f) if f.surface.kind() != SurfaceKind::Plane) {
                return Err(DesignError::bad_call(m::PERPENDICULAR_REFERENCE_NOT_PLANAR));
            }
        }
        Ok(())
    }

    /// Checks a value for a slot: a finite real, or an expression that evaluates in the
    /// slot's unit.
    pub(crate) fn check_value(
        &self,
        v: &ValueInput,
        unit: SlotUnit,
        argument: &str,
    ) -> DesignResult<f64> {
        match v {
            ValueInput::Boolean(_) => Err(DesignError::bad_call(m::BOOLEAN_VALUE)),
            ValueInput::Real(r) => {
                if r.is_finite() {
                    Ok(*r)
                } else {
                    Err(DesignError::bad_call(m::NON_FINITE))
                }
            }
            ValueInput::Expression(e) => {
                if e.is_empty() {
                    return Err(DesignError::bad_call(m::EMPTY_EXPRESSION));
                }
                super::record::evaluate(&self.state, e, unit).map_err(|_| {
                    DesignError::bad_call(format!("{} ({argument})", m::DISTANCE_UNITS))
                })
            }
        }
    }

    fn check_path_distance(&self, t: PathDistanceType, v: &ValueInput) -> DesignResult<()> {
        match t {
            PathDistanceType::Proportional => {
                let f = self.check_value(v, SlotUnit::Unitless, "distance")?;
                if !(0.0..=1.0).contains(&f) {
                    return Err(DesignError::bad_call(m::PROPORTIONAL_RANGE));
                }
            }
            PathDistanceType::Physical => {
                self.check_value(v, SlotUnit::Length, "distance")?;
            }
        }
        Ok(())
    }

    // ------------------------------------------------------------------ conversion

    /// The stored reference of an entity.
    pub(crate) fn ref_spec(&self, e: &ConstructionEntity) -> DesignResult<RefSpec> {
        let body = |b: &Option<BodyKey>| b.map(|b| (b.source, b.ordinal));
        Ok(match e {
            ConstructionEntity::Plane(f) => RefSpec::Plane(*f),
            ConstructionEntity::Point(p) => RefSpec::Point(*p),
            ConstructionEntity::Line(l) => RefSpec::Line(*l),
            ConstructionEntity::Construction(k) => RefSpec::Construction {
                kind: k.kind,
                target: k.target,
                context: k.context.clone(),
            },
            ConstructionEntity::Face(f) => RefSpec::Face {
                body: body(&f.body),
                id: f.id,
                surface: f.surface.clone(),
                reversed: f.reversed,
                point_on_face: f.point_on_face,
                centroid: f.centroid,
                axial_extent: f.axial_extent,
                edge_ids: f.edge_ids.clone(),
                context: f.context.clone(),
            },
            ConstructionEntity::Edge(edge) => RefSpec::Edge {
                body: body(&edge.body),
                id: edge.id,
                curve: edge.curve.clone(),
                context: edge.context.clone(),
            },
            ConstructionEntity::Vertex(v) => RefSpec::Vertex {
                body: body(&v.body),
                id: v.id,
                point: v.point,
                context: v.context.clone(),
            },
            ConstructionEntity::SketchPoint(p) => RefSpec::SketchPoint {
                sketch: p.sketch.index,
                id: p.id,
                point: p.point,
            },
            ConstructionEntity::SketchCurve(c) => RefSpec::SketchCurve {
                sketch: c.sketch.index,
                id: c.id,
                curve: c.curve.clone(),
            },
            ConstructionEntity::Profile(p) => RefSpec::Profile {
                sketch: p.sketch.index,
                id: p.id,
                plane: p.plane,
                centroid: p.centroid,
                point: p.point_on_profile,
                curves: p.curves.iter().map(|c| (c.id, c.curve.clone())).collect(),
            },
            ConstructionEntity::Sketch(s) => RefSpec::Sketch {
                sketch: s.sketch.index,
                plane: s.plane,
                profiles: s
                    .profiles
                    .iter()
                    .map(|p| ProfileSpec {
                        id: p.id,
                        plane: p.plane,
                        centroid: p.centroid,
                        point: p.point_on_profile,
                        curves: p.curves.iter().map(|c| (c.id, c.curve.clone())).collect(),
                    })
                    .collect(),
            },
            ConstructionEntity::Path(members) => RefSpec::Path(
                members
                    .iter()
                    .map(|m| match m {
                        PathMember::Edge(edge) => {
                            self.ref_spec(&ConstructionEntity::Edge(edge.clone()))
                        }
                        PathMember::SketchCurve(c) => {
                            self.ref_spec(&ConstructionEntity::SketchCurve(c.clone()))
                        }
                    })
                    .collect::<DesignResult<Vec<_>>>()?,
            ),
            ConstructionEntity::Other(name) => {
                return Err(DesignError::bad_call(format!(
                    "an object of class {name} cannot be used here"
                )));
            }
        })
    }

    /// The stored reference of a snap point.
    pub(crate) fn snap_spec(&self, s: &ConstructionSnapPoint) -> DesignResult<RefSpec> {
        Ok(RefSpec::Snap(Box::new(SnapSpec {
            host: self.ref_spec(&s.entity)?,
            reference: s.reference.as_ref().map(|r| self.ref_spec(r)).transpose()?,
            point: s.point,
            explicit: s.explicit,
            snap_type: s.snap_type,
        })))
    }

    /// The entity a stored reference names, as the API reports it.
    pub(crate) fn ref_entity(&self, r: &RefSpec) -> ConstructionEntity {
        let uid = self.state.uid;
        let body = |b: &Option<(u64, u32)>| {
            b.map(|(source, ordinal)| BodyKey {
                design: uid,
                source,
                ordinal,
            })
        };
        let sketch = |i: u64| self.state.entry_key(i);
        match r {
            RefSpec::Plane(f) => ConstructionEntity::Plane(*f),
            RefSpec::Point(p) => ConstructionEntity::Point(*p),
            RefSpec::Line(l) => ConstructionEntity::Line(*l),
            RefSpec::Construction {
                kind,
                target,
                context,
            } => ConstructionEntity::Construction(super::entity::ConstructionKey {
                design: uid,
                kind: *kind,
                target: *target,
                context: context.clone(),
            }),
            RefSpec::Face {
                body: b,
                id,
                surface,
                reversed,
                point_on_face,
                centroid,
                axial_extent,
                edge_ids,
                context,
            } => ConstructionEntity::Face(FaceRef {
                body: body(b),
                id: *id,
                surface: surface.clone(),
                reversed: *reversed,
                point_on_face: *point_on_face,
                centroid: *centroid,
                axial_extent: *axial_extent,
                edge_ids: edge_ids.clone(),
                boundary: Vec::new(),
                context: context.clone(),
            }),
            RefSpec::Edge {
                body: b,
                id,
                curve,
                context,
            } => ConstructionEntity::Edge(EdgeRef {
                body: body(b),
                id: *id,
                curve: curve.clone(),
                context: context.clone(),
            }),
            RefSpec::Vertex {
                body: b,
                id,
                point,
                context,
            } => ConstructionEntity::Vertex(VertexRef {
                body: body(b),
                id: *id,
                point: *point,
                context: context.clone(),
            }),
            RefSpec::SketchPoint {
                sketch: s,
                id,
                point,
            } => ConstructionEntity::SketchPoint(SketchPointRef {
                sketch: sketch(*s),
                id: *id,
                point: *point,
            }),
            RefSpec::SketchCurve {
                sketch: s,
                id,
                curve,
            } => ConstructionEntity::SketchCurve(SketchCurveRef {
                sketch: sketch(*s),
                id: *id,
                curve: curve.clone(),
            }),
            RefSpec::Profile {
                sketch: s,
                id,
                plane,
                centroid,
                point,
                curves,
            } => ConstructionEntity::Profile(ProfileRef {
                sketch: sketch(*s),
                id: *id,
                plane: *plane,
                centroid: *centroid,
                point_on_profile: *point,
                curves: curves
                    .iter()
                    .map(|(cid, c)| SketchCurveRef {
                        sketch: sketch(*s),
                        id: *cid,
                        curve: c.clone(),
                    })
                    .collect(),
            }),
            RefSpec::Sketch {
                sketch: s,
                plane,
                profiles,
            } => ConstructionEntity::Sketch(SketchRef {
                sketch: sketch(*s),
                plane: *plane,
                profiles: profiles
                    .iter()
                    .map(|p| ProfileRef {
                        sketch: sketch(*s),
                        id: p.id,
                        plane: p.plane,
                        centroid: p.centroid,
                        point_on_profile: p.point,
                        curves: p
                            .curves
                            .iter()
                            .map(|(cid, c)| SketchCurveRef {
                                sketch: sketch(*s),
                                id: *cid,
                                curve: c.clone(),
                            })
                            .collect(),
                    })
                    .collect(),
            }),
            RefSpec::Path(members) => ConstructionEntity::Path(
                members
                    .iter()
                    .filter_map(|m| match self.ref_entity(m) {
                        ConstructionEntity::Edge(e) => Some(PathMember::Edge(e)),
                        ConstructionEntity::SketchCurve(c) => Some(PathMember::SketchCurve(c)),
                        _ => None,
                    })
                    .collect(),
            ),
            RefSpec::Snap(s) => self.ref_entity(&s.host),
        }
    }

    /// The stored definition of a plane setting.
    pub(crate) fn plane_definition(&self, s: &PlaneSetting) -> DesignResult<Definition> {
        let r = |e: &ConstructionEntity| self.ref_spec(e);
        let ro = |e: &Option<ConstructionEntity>| e.as_ref().map(|e| self.ref_spec(e)).transpose();
        Ok(Definition::Plane(match s {
            PlaneSetting::ByPlane(f) => PlaneDef::ByPlane(*f),
            PlaneSetting::Offset { planar, offset } => PlaneDef::Offset {
                planar: r(planar)?,
                offset: value(offset),
            },
            PlaneSetting::Angle {
                linear,
                angle,
                planar,
            } => PlaneDef::AtAngle {
                linear: r(linear)?,
                angle: value(angle),
                planar: ro(planar)?,
                frame: None,
            },
            PlaneSetting::AngleOnCurvedFace {
                face,
                angle,
                planar,
            } => PlaneDef::AtAngleOnCurvedFace {
                face: r(face)?,
                angle: value(angle),
                planar: ro(planar)?,
                frame: None,
            },
            PlaneSetting::Tangent {
                face,
                angle,
                planar,
            } => PlaneDef::Tangent {
                face: r(face)?,
                angle: value(angle),
                planar: ro(planar)?,
            },
            PlaneSetting::TwoPlanes { one, two } => PlaneDef::Midplane {
                one: r(one)?,
                two: r(two)?,
            },
            PlaneSetting::TwoEdges { one, two } => PlaneDef::TwoEdges {
                one: r(one)?,
                two: r(two)?,
            },
            PlaneSetting::ThreePoints { one, two, three } => PlaneDef::ThreePoints {
                one: r(one)?,
                two: r(two)?,
                three: r(three)?,
            },
            PlaneSetting::ThreeSnapPoints { one, two, three } => PlaneDef::ThreePoints {
                one: self.snap_spec(one)?,
                two: self.snap_spec(two)?,
                three: self.snap_spec(three)?,
            },
            PlaneSetting::TangentAtPoint { face, point } => PlaneDef::TangentAtPoint {
                face: r(face)?,
                point: r(point)?,
            },
            PlaneSetting::DistanceOnPath { path, distance } => PlaneDef::Path {
                path: path_members(r(path)?),
                distance_type: PathDistanceType::Proportional,
                distance: value(distance),
                to_object: None,
                offset: None,
            },
            PlaneSetting::Path {
                path,
                distance_type,
                distance,
            } => PlaneDef::Path {
                path: path_members(r(path)?),
                distance_type: *distance_type,
                distance: value(distance),
                to_object: None,
                offset: None,
            },
            PlaneSetting::PathToObject {
                path,
                to_object,
                offset,
            } => PlaneDef::Path {
                path: path_members(r(path)?),
                distance_type: PathDistanceType::Physical,
                distance: Value::Real(0.0),
                to_object: Some(r(to_object)?),
                offset: Some(value(offset)),
            },
            PlaneSetting::OffsetThroughPoint { planar, point } => PlaneDef::OffsetThroughPoint {
                planar: r(planar)?,
                point: r(point)?,
            },
            PlaneSetting::PerpendicularToPlane {
                planar,
                distance,
                reference,
                use_u,
            } => PlaneDef::Perpendicular {
                planar: r(planar)?,
                distance: distance.as_ref().map(value),
                reference: ro(reference)?,
                use_u: *use_u,
            },
        }))
    }

    /// The stored definition of an axis setting.
    pub(crate) fn axis_definition(&self, s: &AxisSetting) -> DesignResult<Definition> {
        let r = |e: &ConstructionEntity| self.ref_spec(e);
        Ok(Definition::Axis(match s {
            AxisSetting::Line(l) => AxisDef::ByLine(*l),
            AxisSetting::CircularFace(f) => AxisDef::CircularFace { face: r(f)? },
            AxisSetting::PerpendicularAtPoint { face, point } => AxisDef::PerpendicularAtPoint {
                face: r(face)?,
                point: r(point)?,
            },
            AxisSetting::TwoPlanes { one, two } => AxisDef::TwoPlanes {
                one: r(one)?,
                two: r(two)?,
            },
            AxisSetting::TwoPoints { one, two } => AxisDef::TwoPoints {
                one: r(one)?,
                two: r(two)?,
            },
            AxisSetting::TwoSnapPoints { one, two } => AxisDef::TwoPoints {
                one: self.snap_spec(one)?,
                two: self.snap_spec(two)?,
            },
            AxisSetting::Edge(e) => AxisDef::Edge { edge: r(e)? },
            AxisSetting::NormalToFaceAtPoint { face, point } => AxisDef::NormalToFaceAtPoint {
                face: r(face)?,
                point: r(point)?,
            },
            AxisSetting::NormalToFaceAtSnapPoint { face, snap } => AxisDef::NormalToFaceAtPoint {
                face: r(face)?,
                point: self.snap_spec(snap)?,
            },
        }))
    }

    /// The stored definition of a point setting.
    pub(crate) fn point_definition(&self, s: &PointSetting) -> DesignResult<Definition> {
        let r = |e: &ConstructionEntity| self.ref_spec(e);
        Ok(Definition::Point(match s {
            PointSetting::TwoEdges { one, two } => PointDef::TwoEdges {
                one: r(one)?,
                two: r(two)?,
            },
            PointSetting::ThreePlanes { one, two, three } => PointDef::ThreePlanes {
                one: r(one)?,
                two: r(two)?,
                three: r(three)?,
            },
            PointSetting::EdgePlane { edge, plane } => PointDef::EdgePlane {
                edge: r(edge)?,
                plane: r(plane)?,
            },
            PointSetting::Center(e) => PointDef::Center { entity: r(e)? },
            PointSetting::Point(e) => PointDef::Point { point: r(e)? },
            PointSetting::DistanceOnPath { path, distance } => PointDef::Path {
                path: path_members(r(path)?),
                distance_type: PathDistanceType::Proportional,
                distance: value(distance),
            },
            PointSetting::Path {
                path,
                distance_type,
                distance,
            } => PointDef::Path {
                path: path_members(r(path)?),
                distance_type: *distance_type,
                distance: value(distance),
            },
            PointSetting::SnapPoint(s) => PointDef::Point {
                point: self.snap_spec(s)?,
            },
        }))
    }
}

/// The members of a path reference (a single edge or curve is a path of one).
fn path_members(r: RefSpec) -> Vec<RefSpec> {
    match r {
        RefSpec::Path(members) => members,
        other => vec![other],
    }
}

/// The stored value of a value input.
pub(crate) fn value(v: &ValueInput) -> Value {
    match v {
        ValueInput::Real(r) => Value::Real(*r),
        ValueInput::Expression(e) => Value::Expression(e.clone()),
        ValueInput::Boolean(b) => Value::Real(f64::from(u8::from(*b))),
    }
}
