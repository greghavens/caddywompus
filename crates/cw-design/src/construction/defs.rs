//! The definition objects of construction planes, axes and points: what each reports
//! (its class, its inputs as entities and the parameters that carry its values), the
//! `redefine` calls that change the inputs of a parametric entity, and the setters of the
//! fixed definitions of entities without history.

use super::api::{check_parametric_inputs, request_failure};
use super::compute::Mode;
use super::definition::{
    AxisDef, Definition, PlaneDef, PointDef, RefSpec, RequestKind, Value, request_pair,
};
use super::entity::{ConstructionKey, ConstructionKind, Target};
use super::geometry::{AxisLine, PlaneFrame};
use super::input::{AxisSetting, ConstructionInput, PlaneSetting, PointSetting};
use super::messages as m;
use super::record::{ConstructionOp, fixed_definition, fixed_shape, origin_shape};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, ErrorCode, api};
use crate::journal::Op;
use crate::types::{ParamKey, ValueInput};

/// The class of a construction definition.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DefinitionClass {
    /// `ConstructionPlaneByPlaneDefinition` (origin planes and every plane without history).
    PlaneByPlane,
    /// `ConstructionPlaneOffsetDefinition`.
    PlaneOffset,
    /// `ConstructionPlaneAtAngleDefinition`.
    PlaneAtAngle,
    /// `ConstructionPlaneAtAngleOnCurvedFaceDefinition`.
    PlaneAtAngleOnCurvedFace,
    /// `ConstructionPlaneTangentDefinition`.
    PlaneTangent,
    /// `ConstructionPlaneMidplaneDefinition`.
    PlaneMidplane,
    /// `ConstructionPlaneTwoEdgesDefinition`.
    PlaneTwoEdges,
    /// `ConstructionPlaneThreePointsDefinition`.
    PlaneThreePoints,
    /// `ConstructionPlaneTangentAtPointDefinition`.
    PlaneTangentAtPoint,
    /// `ConstructionPlanePathDefinition`.
    PlanePath,
    /// `ConstructionPlaneOffsetThroughPointDefinition`.
    PlaneOffsetThroughPoint,
    /// `ConstructionPlanePerpendicularDefinition`.
    PlanePerpendicular,
    /// `ConstructionAxisByLineDefinition` (origin axes and every axis without history).
    AxisByLine,
    /// `ConstructionAxisCircularFaceDefinition`.
    AxisCircularFace,
    /// `ConstructionAxisPerpendicularAtPointDefinition`.
    AxisPerpendicularAtPoint,
    /// `ConstructionAxisTwoPlaneDefinition`.
    AxisTwoPlane,
    /// `ConstructionAxisTwoPointDefinition`.
    AxisTwoPoint,
    /// `ConstructionAxisEdgeDefinition`.
    AxisEdge,
    /// `ConstructionAxisNormalToFaceAtPointDefinition`.
    AxisNormalToFaceAtPoint,
    /// `ConstructionPointPointDefinition` (the origin point and every point without
    /// history).
    PointPoint,
    /// `ConstructionPointTwoEdgesDefinition`.
    PointTwoEdges,
    /// `ConstructionPointThreePlanesDefinition`.
    PointThreePlanes,
    /// `ConstructionPointEdgePlaneDefinition`.
    PointEdgePlane,
    /// `ConstructionPointCenterDefinition`.
    PointCenter,
    /// `ConstructionPointPathDefinition`.
    PointPath,
}

impl DefinitionClass {
    /// The class of a stored definition.
    #[must_use]
    pub(crate) const fn of(def: &Definition) -> Self {
        match def {
            Definition::Plane(p) => match p {
                PlaneDef::ByPlane(_) => Self::PlaneByPlane,
                PlaneDef::Offset { .. } => Self::PlaneOffset,
                PlaneDef::AtAngle { .. } => Self::PlaneAtAngle,
                PlaneDef::AtAngleOnCurvedFace { .. } => Self::PlaneAtAngleOnCurvedFace,
                PlaneDef::Tangent { .. } => Self::PlaneTangent,
                PlaneDef::Midplane { .. } => Self::PlaneMidplane,
                PlaneDef::TwoEdges { .. } => Self::PlaneTwoEdges,
                PlaneDef::ThreePoints { .. } => Self::PlaneThreePoints,
                PlaneDef::TangentAtPoint { .. } => Self::PlaneTangentAtPoint,
                PlaneDef::Path { .. } => Self::PlanePath,
                PlaneDef::OffsetThroughPoint { .. } => Self::PlaneOffsetThroughPoint,
                PlaneDef::Perpendicular { .. } => Self::PlanePerpendicular,
            },
            Definition::Axis(a) => match a {
                AxisDef::ByLine(_) => Self::AxisByLine,
                AxisDef::CircularFace { .. } => Self::AxisCircularFace,
                AxisDef::PerpendicularAtPoint { .. } => Self::AxisPerpendicularAtPoint,
                AxisDef::TwoPlanes { .. } => Self::AxisTwoPlane,
                AxisDef::TwoPoints { .. } => Self::AxisTwoPoint,
                AxisDef::Edge { .. } => Self::AxisEdge,
                AxisDef::NormalToFaceAtPoint { .. } => Self::AxisNormalToFaceAtPoint,
            },
            Definition::Point(p) => match p {
                PointDef::Point { .. } => Self::PointPoint,
                PointDef::TwoEdges { .. } => Self::PointTwoEdges,
                PointDef::ThreePlanes { .. } => Self::PointThreePlanes,
                PointDef::EdgePlane { .. } => Self::PointEdgePlane,
                PointDef::Center { .. } => Self::PointCenter,
                PointDef::Path { .. } => Self::PointPath,
            },
        }
    }

    /// The `classType` of the definition object.
    #[must_use]
    pub const fn class_type(self) -> &'static str {
        match self {
            Self::PlaneByPlane => "adsk::fusion::ConstructionPlaneByPlaneDefinition",
            Self::PlaneOffset => "adsk::fusion::ConstructionPlaneOffsetDefinition",
            Self::PlaneAtAngle => "adsk::fusion::ConstructionPlaneAtAngleDefinition",
            Self::PlaneAtAngleOnCurvedFace => {
                "adsk::fusion::ConstructionPlaneAtAngleOnCurvedFaceDefinition"
            }
            Self::PlaneTangent => "adsk::fusion::ConstructionPlaneTangentDefinition",
            Self::PlaneMidplane => "adsk::fusion::ConstructionPlaneMidplaneDefinition",
            Self::PlaneTwoEdges => "adsk::fusion::ConstructionPlaneTwoEdgesDefinition",
            Self::PlaneThreePoints => "adsk::fusion::ConstructionPlaneThreePointsDefinition",
            Self::PlaneTangentAtPoint => "adsk::fusion::ConstructionPlaneTangentAtPointDefinition",
            Self::PlanePath => "adsk::fusion::ConstructionPlanePathDefinition",
            Self::PlaneOffsetThroughPoint => {
                "adsk::fusion::ConstructionPlaneOffsetThroughPointDefinition"
            }
            Self::PlanePerpendicular => "adsk::fusion::ConstructionPlanePerpendicularDefinition",
            Self::AxisByLine => "adsk::fusion::ConstructionAxisByLineDefinition",
            Self::AxisCircularFace => "adsk::fusion::ConstructionAxisCircularFaceDefinition",
            Self::AxisPerpendicularAtPoint => {
                "adsk::fusion::ConstructionAxisPerpendicularAtPointDefinition"
            }
            Self::AxisTwoPlane => "adsk::fusion::ConstructionAxisTwoPlaneDefinition",
            Self::AxisTwoPoint => "adsk::fusion::ConstructionAxisTwoPointDefinition",
            Self::AxisEdge => "adsk::fusion::ConstructionAxisEdgeDefinition",
            Self::AxisNormalToFaceAtPoint => {
                "adsk::fusion::ConstructionAxisNormalToFaceAtPointDefinition"
            }
            Self::PointPoint => "adsk::fusion::ConstructionPointPointDefinition",
            Self::PointTwoEdges => "adsk::fusion::ConstructionPointTwoEdgesDefinition",
            Self::PointThreePlanes => "adsk::fusion::ConstructionPointThreePlanesDefinition",
            Self::PointEdgePlane => "adsk::fusion::ConstructionPointEdgePlaneDefinition",
            Self::PointCenter => "adsk::fusion::ConstructionPointCenterDefinition",
            Self::PointPath => "adsk::fusion::ConstructionPointPathDefinition",
        }
    }

    /// The undo label of a redefine of this class (in our own words).
    const fn redefine_label(self, snaps: bool) -> &'static str {
        match (self, snaps) {
            (Self::PlaneOffset | Self::PlaneOffsetThroughPoint, _) => "edit offset plane",
            (Self::PlaneAtAngle, _) => "edit plane at angle",
            (Self::PlaneAtAngleOnCurvedFace, _) => "edit plane at angle on curved face",
            (Self::PlaneTangent, _) => "edit tangent plane",
            (Self::PlaneMidplane, _) => "edit midplane",
            (Self::PlaneTwoEdges, _) => "edit plane through two edges",
            (Self::PlaneThreePoints, false) => "edit plane through three points",
            (Self::PlaneThreePoints, true) => "edit plane through three snap points",
            (Self::PlaneTangentAtPoint, _) => "edit plane tangent at point",
            (Self::PlanePath, _) => "edit plane along path",
            (Self::PlanePerpendicular, _) => "edit plane perpendicular to plane",
            (Self::AxisCircularFace, _) => "edit axis through cylinder, cone or torus",
            (Self::AxisPerpendicularAtPoint, _) => "edit axis perpendicular at point",
            (Self::AxisTwoPlane, _) => "edit axis through two planes",
            (Self::AxisTwoPoint, false) => "edit axis through two points",
            (Self::AxisTwoPoint, true) => "edit axis through two snap points",
            (Self::AxisEdge, _) => "edit axis through edge",
            (Self::AxisNormalToFaceAtPoint, false) => "edit axis normal to face at point",
            (Self::AxisNormalToFaceAtPoint, true) => "edit axis normal to face at snap point",
            (Self::PointTwoEdges, _) => "edit point at two edges",
            (Self::PointThreePlanes, _) => "edit point through three planes",
            (Self::PointEdgePlane | Self::PointCenter, _) => "edit point at edge and plane",
            (Self::PointPath, _) => "edit point along path",
            (Self::PointPoint, false) => "edit point through point",
            (Self::PointPoint, true) => "edit point through snap point",
            (Self::PlaneByPlane, _) => "edit construction plane",
            (Self::AxisByLine, _) => "edit construction axis",
        }
    }
}

/// The inputs a definition reports, in the shape of the input setting that makes it.
/// Value inputs read back as the expression of the parameter that carries them now.
// Value types that mirror the API definitions; references carry their geometry inline,
// so boxing variants is not worth the ergonomic cost.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum DefinitionSetting {
    /// A plane definition.
    Plane(PlaneSetting),
    /// An axis definition.
    Axis(AxisSetting),
    /// A point definition.
    Point(PointSetting),
}

/// A named value of a definition: the getter that returns its parameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DefinitionValue {
    /// `offset` (offset planes, and the user offset of a to-object path plane).
    Offset,
    /// `angle`.
    Angle,
    /// `distance` (path planes and points, perpendicular planes).
    Distance,
}

/// A construction definition object.
#[derive(Clone, Debug, PartialEq)]
pub struct ConstructionDefinition {
    /// The class.
    pub class: DefinitionClass,
    /// The inputs.
    pub setting: DefinitionSetting,
    /// The parent entity (`parentConstructionPlane`, `parentConstructionAxis` or
    /// `parentConstructionPoint`).
    pub parent: ConstructionKey,
}

impl Design {
    /// `ConstructionPlane.definition`, `ConstructionAxis.definition` or
    /// `ConstructionPoint.definition`: origin entities and entities without history
    /// report their fixed placement.
    ///
    /// # Errors
    /// Code 3 for a handle of another design; code 2 when the entity no longer exists.
    pub fn construction_definition(
        &self,
        k: &ConstructionKey,
    ) -> DesignResult<ConstructionDefinition> {
        api(|| {
            let def = match self.user_index(k)? {
                None => {
                    let Target::Origin(_, item) = k.target else {
                        return Err(DesignError::internal(
                            "an origin handle without an origin item",
                        ));
                    };
                    fixed_definition(origin_shape(item))
                }
                Some(i) => {
                    let r = self.record(i)?;
                    // In a parametric design the entities of a coordinate system belong to
                    // its feature, which is not a plane, axis or point definition.
                    if r.ucs.is_some_and(|u| {
                        self.state
                            .construction
                            .ucs
                            .records
                            .get(&u)
                            .is_some_and(|s| s.parametric)
                    }) {
                        return Err(DesignError::internal(
                            "the entity belongs to a user coordinate system feature",
                        ));
                    }
                    r.definition.clone()
                }
            };
            Ok(ConstructionDefinition {
                class: DefinitionClass::of(&def),
                setting: self.definition_setting(&def),
                parent: k.clone(),
            })
        })
    }

    /// The parameter that carries a value of a parametric entity's definition, or `None`
    /// when the definition has no such value (or the entity has no history).
    ///
    /// # Errors
    /// As [`Design::construction_definition`].
    pub fn construction_definition_parameter(
        &self,
        k: &ConstructionKey,
        which: DefinitionValue,
    ) -> DesignResult<Option<ParamKey>> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Ok(None);
            };
            let r = self.record(i)?;
            if !r.parametric {
                return Ok(None);
            }
            let slot = match (&r.definition, which) {
                (Definition::Plane(PlaneDef::Offset { offset, .. }), DefinitionValue::Offset) => {
                    Some(offset)
                }
                (
                    Definition::Plane(
                        PlaneDef::AtAngle { angle, .. }
                        | PlaneDef::AtAngleOnCurvedFace { angle, .. }
                        | PlaneDef::Tangent { angle, .. },
                    ),
                    DefinitionValue::Angle,
                ) => Some(angle),
                (
                    Definition::Plane(PlaneDef::Path {
                        to_object: None,
                        distance,
                        ..
                    })
                    | Definition::Point(PointDef::Path { distance, .. }),
                    DefinitionValue::Distance,
                ) => Some(distance),
                (
                    Definition::Plane(PlaneDef::Path {
                        to_object: Some(_),
                        offset: Some(offset),
                        ..
                    }),
                    DefinitionValue::Offset,
                ) => Some(offset),
                (
                    Definition::Plane(PlaneDef::Perpendicular {
                        distance: Some(distance),
                        ..
                    }),
                    DefinitionValue::Distance,
                ) => Some(distance),
                _ => None,
            };
            Ok(match slot {
                Some(Value::Param(p)) => Some(self.state.param_key(*p)),
                _ => None,
            })
        })
    }

    /// The `creationType` the timeline feature of a parametric entity persists, or `None`
    /// for an entity without history and an origin entity.
    ///
    /// # Errors
    /// As [`Design::construction_definition`].
    pub fn construction_creation_type(&self, k: &ConstructionKey) -> DesignResult<Option<u32>> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Ok(None);
            };
            let r = self.record(i)?;
            Ok(if r.parametric {
                r.definition.creation_type()
            } else {
                None
            })
        })
    }

    /// The requests the entity's definition submits: the design-capture request that
    /// creates and recomputes its timeline feature (`None` for an input that only exists
    /// without history) and the direct request every input runs first.
    ///
    /// # Errors
    /// As [`Design::construction_definition`]; code 3 for an origin entity.
    pub fn construction_requests(
        &self,
        k: &ConstructionKey,
    ) -> DesignResult<(Option<RequestKind>, RequestKind)> {
        api(|| {
            let Some(i) = self.user_index(k)? else {
                return Err(DesignError::bad_call(
                    "origin construction geometry is not made by a request",
                ));
            };
            Ok(request_pair(&self.record(i)?.definition))
        })
    }

    /// The input setting a stored definition reports.
    fn definition_setting(&self, def: &Definition) -> DefinitionSetting {
        let e = |r: &RefSpec| self.ref_entity(r);
        let eo = |r: &Option<RefSpec>| r.as_ref().map(|r| self.ref_entity(r));
        let path = |members: &[RefSpec]| match members {
            [one] => self.ref_entity(one),
            _ => self.ref_entity(&RefSpec::Path(members.to_vec())),
        };
        let v = |value: &Value| self.value_input(value);
        match def {
            Definition::Plane(p) => DefinitionSetting::Plane(match p {
                PlaneDef::ByPlane(f) => PlaneSetting::ByPlane(*f),
                PlaneDef::Offset { planar, offset } => PlaneSetting::Offset {
                    planar: e(planar),
                    offset: v(offset),
                },
                PlaneDef::AtAngle {
                    linear,
                    angle,
                    planar,
                    ..
                } => PlaneSetting::Angle {
                    linear: e(linear),
                    angle: v(angle),
                    planar: eo(planar),
                },
                PlaneDef::AtAngleOnCurvedFace {
                    face,
                    angle,
                    planar,
                    ..
                } => PlaneSetting::AngleOnCurvedFace {
                    face: e(face),
                    angle: v(angle),
                    planar: eo(planar),
                },
                PlaneDef::Tangent {
                    face,
                    angle,
                    planar,
                } => PlaneSetting::Tangent {
                    face: e(face),
                    angle: v(angle),
                    planar: eo(planar),
                },
                PlaneDef::Midplane { one, two } => PlaneSetting::TwoPlanes {
                    one: e(one),
                    two: e(two),
                },
                PlaneDef::TwoEdges { one, two } => PlaneSetting::TwoEdges {
                    one: e(one),
                    two: e(two),
                },
                PlaneDef::ThreePoints { one, two, three } => PlaneSetting::ThreePoints {
                    one: e(one),
                    two: e(two),
                    three: e(three),
                },
                PlaneDef::TangentAtPoint { face, point } => PlaneSetting::TangentAtPoint {
                    face: e(face),
                    point: e(point),
                },
                PlaneDef::Path {
                    path: members,
                    distance_type,
                    distance,
                    to_object,
                    offset,
                } => match (to_object, offset) {
                    (Some(object), Some(offset)) => PlaneSetting::PathToObject {
                        path: path(members),
                        to_object: e(object),
                        offset: v(offset),
                    },
                    _ => PlaneSetting::Path {
                        path: path(members),
                        distance_type: *distance_type,
                        distance: v(distance),
                    },
                },
                PlaneDef::OffsetThroughPoint { planar, point } => {
                    PlaneSetting::OffsetThroughPoint {
                        planar: e(planar),
                        point: e(point),
                    }
                }
                PlaneDef::Perpendicular {
                    planar,
                    distance,
                    reference,
                    use_u,
                } => PlaneSetting::PerpendicularToPlane {
                    planar: e(planar),
                    distance: distance.as_ref().map(v),
                    reference: eo(reference),
                    use_u: *use_u,
                },
            }),
            Definition::Axis(a) => DefinitionSetting::Axis(match a {
                AxisDef::ByLine(l) => AxisSetting::Line(*l),
                AxisDef::CircularFace { face } => AxisSetting::CircularFace(e(face)),
                AxisDef::PerpendicularAtPoint { face, point } => {
                    AxisSetting::PerpendicularAtPoint {
                        face: e(face),
                        point: e(point),
                    }
                }
                AxisDef::TwoPlanes { one, two } => AxisSetting::TwoPlanes {
                    one: e(one),
                    two: e(two),
                },
                AxisDef::TwoPoints { one, two } => AxisSetting::TwoPoints {
                    one: e(one),
                    two: e(two),
                },
                AxisDef::Edge { edge } => AxisSetting::Edge(e(edge)),
                AxisDef::NormalToFaceAtPoint { face, point } => AxisSetting::NormalToFaceAtPoint {
                    face: e(face),
                    point: e(point),
                },
            }),
            Definition::Point(p) => DefinitionSetting::Point(match p {
                PointDef::Point { point } => PointSetting::Point(e(point)),
                PointDef::TwoEdges { one, two } => PointSetting::TwoEdges {
                    one: e(one),
                    two: e(two),
                },
                PointDef::ThreePlanes { one, two, three } => PointSetting::ThreePlanes {
                    one: e(one),
                    two: e(two),
                    three: e(three),
                },
                PointDef::EdgePlane { edge, plane } => PointSetting::EdgePlane {
                    edge: e(edge),
                    plane: e(plane),
                },
                PointDef::Center { entity } => PointSetting::Center(e(entity)),
                PointDef::Path {
                    path: members,
                    distance_type,
                    distance,
                } => PointSetting::Path {
                    path: path(members),
                    distance_type: *distance_type,
                    distance: v(distance),
                },
            }),
        }
    }

    /// A stored value as a value input: a parameter reads back as its expression.
    fn value_input(&self, value: &Value) -> ValueInput {
        match value {
            Value::Real(r) => ValueInput::Real(*r),
            Value::Expression(e) => ValueInput::Expression(e.clone()),
            Value::Param(p) => self.state.params.param(*p).map_or(
                ValueInput::Real(self.state.params.value(*p).unwrap_or(0.0)),
                |q| ValueInput::Expression(q.expression().to_owned()),
            ),
        }
    }

    // =================================================================== redefine

    /// `redefine` of a plane definition: the setting must be of the definition's class
    /// (a path plane moves between the proportional or physical and the to-object forms;
    /// the three-points definition takes points or snap points).
    ///
    /// # Errors
    /// Code 3 for an entity without history, a setting of another class, the retired
    /// distance-on-path setting, inputs that fail their checks or come after the entity
    /// in the timeline, or inputs that no longer define a plane.
    pub fn redefine_construction_plane(
        &mut self,
        k: &ConstructionKey,
        setting: &PlaneSetting,
    ) -> DesignResult<bool> {
        api(|| {
            if matches!(setting, PlaneSetting::DistanceOnPath { .. }) {
                return Err(DesignError::bad_call(m::RETIRED));
            }
            if matches!(setting, PlaneSetting::ByPlane(_)) {
                return Err(DesignError::bad_call(m::WRONG_DEFINITION));
            }
            let index = self.redefinable(k, ConstructionKind::Plane)?;
            let mut scratch = self.scratch_input(index);
            self.apply_plane_setting(&mut scratch, setting)?;
            let def = self.plane_definition(setting)?;
            let snaps = matches!(setting, PlaneSetting::ThreeSnapPoints { .. });
            self.redefine(index, def, snaps)
        })
    }

    /// `redefine` of an axis definition.
    ///
    /// # Errors
    /// As [`Design::redefine_construction_plane`].
    pub fn redefine_construction_axis(
        &mut self,
        k: &ConstructionKey,
        setting: &AxisSetting,
    ) -> DesignResult<bool> {
        api(|| {
            if matches!(setting, AxisSetting::Line(_)) {
                return Err(DesignError::bad_call(m::WRONG_DEFINITION));
            }
            let index = self.redefinable(k, ConstructionKind::Axis)?;
            let mut scratch = self.scratch_input(index);
            self.apply_axis_setting(&mut scratch, setting)?;
            let def = self.axis_definition(setting)?;
            let snaps = matches!(
                setting,
                AxisSetting::TwoSnapPoints { .. } | AxisSetting::NormalToFaceAtSnapPoint { .. }
            );
            self.redefine(index, def, snaps)
        })
    }

    /// `redefine` of a point definition.
    ///
    /// # Errors
    /// As [`Design::redefine_construction_plane`].
    pub fn redefine_construction_point(
        &mut self,
        k: &ConstructionKey,
        setting: &PointSetting,
    ) -> DesignResult<bool> {
        api(|| {
            if matches!(setting, PointSetting::DistanceOnPath { .. }) {
                return Err(DesignError::bad_call(m::RETIRED));
            }
            let index = self.redefinable(k, ConstructionKind::Point)?;
            let mut scratch = self.scratch_input(index);
            self.apply_point_setting(&mut scratch, setting)?;
            let def = self.point_definition(setting)?;
            let snaps = matches!(setting, PointSetting::SnapPoint(_));
            self.redefine(index, def, snaps)
        })
    }

    /// The user entity a redefine targets: a parametric entity of the kind whose entry
    /// still exists (it may be rolled back: the marker is usually moved before it).
    fn redefinable(&self, k: &ConstructionKey, kind: ConstructionKind) -> DesignResult<u64> {
        if k.design != self.state.uid {
            return Err(DesignError::bad_call(m::OTHER_DESIGN));
        }
        let Target::User(index) = k.target else {
            return Err(DesignError::bad_call(m::NOT_PARAMETRIC));
        };
        let r = self.record(index)?;
        if r.kind != kind || !self.state.component_live(r.component) {
            return Err(DesignError::new(ErrorCode::ObjectDeleted, m::DELETED));
        }
        if !r.parametric {
            return Err(DesignError::bad_call(m::NOT_PARAMETRIC));
        }
        if self.state.entry(index).is_none() {
            return Err(DesignError::new(ErrorCode::ObjectDeleted, m::DELETED));
        }
        Ok(index)
    }

    /// An input of the entity's component, used to run the setter checks on a redefine's
    /// arguments.
    fn scratch_input<S>(&self, index: u64) -> ConstructionInput<S> {
        let component = self
            .state
            .construction
            .records
            .get(&index)
            .map_or(crate::components::ROOT, |r| r.component);
        ConstructionInput::new(self.state.uid, component, None)
    }

    fn redefine(&mut self, index: u64, mut def: Definition, snaps: bool) -> DesignResult<bool> {
        let old = self.record(index)?.definition.clone();
        let class = DefinitionClass::of(&old);
        if DefinitionClass::of(&def) != class {
            return Err(DesignError::bad_call(m::WRONG_DEFINITION));
        }
        check_parametric_inputs(&def)?;
        if let Definition::Plane(PlaneDef::OffsetThroughPoint { planar, point }) = &def {
            if !self.parametric_input(planar) {
                return Err(DesignError::bad_call(m::must_be_parametric("planarEntity")));
            }
            if !self.parametric_input(point) {
                return Err(DesignError::bad_call(m::must_be_parametric("point")));
            }
        }
        // Every input must exist before the entity in the timeline, with the marker past
        // it.
        let position = self.state.pos(index);
        for supplier in def.suppliers() {
            if supplier == index {
                return Err(DesignError::bad_call(m::INPUTS_AFTER_ENTITY));
            }
            if self.state.entry(supplier).is_none() {
                continue;
            }
            if self.state.pos(supplier) > position || self.state.is_rolled_back(supplier) {
                return Err(DesignError::bad_call(m::INPUTS_AFTER_ENTITY));
            }
        }
        let to_target = self.state.target_map(index);
        self.state
            .evaluate_definition(&def, to_target.as_ref(), Mode::Direct)
            .map_err(request_failure)?;
        self.state.fix_angle_frame(&mut def, to_target.as_ref());
        self.commit(
            class.redefine_label(snaps),
            true,
            vec![Op::Construction(ConstructionOp::Redefine {
                index,
                definition: Box::new(def),
            })],
        )?;
        self.withdraw_failed_compute(index)?;
        Ok(true)
    }

    /// Whether a reference reads a parametric entity: a timeline feature, a body made by
    /// one, a sketch, or an origin entity.
    fn parametric_input(&self, r: &RefSpec) -> bool {
        match r {
            RefSpec::Plane(_) | RefSpec::Line(_) | RefSpec::Point(_) => false,
            RefSpec::Construction {
                target: Target::User(i),
                ..
            } => self
                .state
                .construction
                .records
                .get(i)
                .is_some_and(|r| r.parametric),
            RefSpec::Face { body, .. }
            | RefSpec::Edge { body, .. }
            | RefSpec::Vertex { body, .. } => {
                body.is_some_and(|(source, _)| self.state.entry(source).is_some())
            }
            RefSpec::Snap(s) => self.parametric_input(&s.host),
            _ => true,
        }
    }

    // =================================================================== fixed setters

    /// `ConstructionPlaneByPlaneDefinition.plane` set: moves a plane without history.
    ///
    /// # Errors
    /// Code 3 for an origin or parametric plane or a degenerate plane.
    pub fn set_construction_plane_by_plane(
        &mut self,
        k: &ConstructionKey,
        plane: PlaneFrame,
    ) -> DesignResult<bool> {
        api(|| {
            if !plane.is_finite()
                || PlaneFrame::from_axes(plane.origin, plane.u_direction, plane.v_direction)
                    .is_none()
            {
                return Err(DesignError::bad_call(m::invalid_argument("plane")));
            }
            self.set_fixed(
                k,
                ConstructionKind::Plane,
                Definition::Plane(PlaneDef::ByPlane(plane)),
            )
        })
    }

    /// `ConstructionAxisByLineDefinition.axis` set: moves an axis without history.
    ///
    /// # Errors
    /// Code 3 for an origin or parametric axis or a degenerate line.
    pub fn set_construction_axis_by_line(
        &mut self,
        k: &ConstructionKey,
        line: AxisLine,
    ) -> DesignResult<bool> {
        api(|| {
            if AxisLine::new(line.origin, line.direction).is_none() {
                return Err(DesignError::bad_call(m::invalid_argument("InfiniteLine3D")));
            }
            self.set_fixed(
                k,
                ConstructionKind::Axis,
                Definition::Axis(AxisDef::ByLine(line)),
            )
        })
    }

    /// `ConstructionPointPointDefinition.pointEntity` set on a point without history:
    /// moves it to the given position.
    ///
    /// # Errors
    /// Code 3 for an origin or parametric point or a non-finite position.
    pub fn set_construction_point_position(
        &mut self,
        k: &ConstructionKey,
        point: [f64; 3],
    ) -> DesignResult<bool> {
        api(|| {
            if point.iter().any(|c| !c.is_finite()) {
                return Err(DesignError::bad_call(m::invalid_argument("pointEntity")));
            }
            self.set_fixed(
                k,
                ConstructionKind::Point,
                Definition::Point(PointDef::Point {
                    point: RefSpec::Point(point),
                }),
            )
        })
    }

    fn set_fixed(
        &mut self,
        k: &ConstructionKey,
        kind: ConstructionKind,
        def: Definition,
    ) -> DesignResult<bool> {
        let Some(index) = self.user_index(k)? else {
            return Err(DesignError::bad_call(
                "origin construction geometry cannot be moved",
            ));
        };
        let r = self.record(index)?;
        if r.kind != kind {
            return Err(DesignError::bad_call(m::WRONG_DEFINITION));
        }
        if r.parametric {
            return Err(DesignError::bad_call(m::TRANSFORM_READ_ONLY));
        }
        if r.ucs.is_some() {
            return Err(DesignError::bad_call(m::UCS_OWNED));
        }
        debug_assert!(fixed_shape(&def).is_some());
        let label = DefinitionClass::of(&def).redefine_label(false);
        self.commit(
            label,
            true,
            vec![Op::Construction(ConstructionOp::SetFixed {
                index,
                definition: Box::new(def),
            })],
        )?;
        Ok(true)
    }

    // =================================================================== setter checks

    fn apply_plane_setting(
        &self,
        input: &mut ConstructionInput<PlaneSetting>,
        s: &PlaneSetting,
    ) -> DesignResult<bool> {
        match s {
            PlaneSetting::ByPlane(f) => input.set_by_plane(self, *f),
            PlaneSetting::Offset { planar, offset } => input.set_by_offset(self, planar, offset),
            PlaneSetting::Angle {
                linear,
                angle,
                planar,
            } => input.set_by_angle(self, linear, angle, planar.as_ref()),
            PlaneSetting::AngleOnCurvedFace {
                face,
                angle,
                planar,
            } => input.set_by_angle_on_curved_face(self, face, angle, planar.as_ref()),
            PlaneSetting::Tangent {
                face,
                angle,
                planar,
            } => input.set_by_tangent(self, face, angle, planar.as_ref()),
            PlaneSetting::TwoPlanes { one, two } => input.set_by_two_planes(self, one, two),
            PlaneSetting::TwoEdges { one, two } => input.set_by_two_edges(self, one, two),
            PlaneSetting::ThreePoints { one, two, three } => {
                input.set_by_three_points(self, one, two, three)
            }
            PlaneSetting::ThreeSnapPoints { one, two, three } => {
                input.set_by_three_snap_points(self, Some(one), Some(two), Some(three))
            }
            PlaneSetting::TangentAtPoint { face, point } => {
                input.set_by_tangent_at_point(self, face, point)
            }
            PlaneSetting::DistanceOnPath { path, distance } => {
                input.set_by_distance_on_path(self, path, distance)
            }
            PlaneSetting::Path {
                path,
                distance_type,
                distance,
            } => input.set_by_path(self, path, *distance_type, distance),
            PlaneSetting::PathToObject {
                path,
                to_object,
                offset,
            } => input.set_by_path_to_object(self, path, to_object, offset),
            PlaneSetting::OffsetThroughPoint { planar, point } => {
                input.set_by_offset_through_point(self, planar, point)
            }
            PlaneSetting::PerpendicularToPlane {
                planar,
                distance,
                reference,
                use_u,
            } => input.set_by_perpendicular_to_plane(
                self,
                planar,
                distance.as_ref(),
                reference.as_ref(),
                *use_u,
            ),
        }
    }

    fn apply_axis_setting(
        &self,
        input: &mut ConstructionInput<AxisSetting>,
        s: &AxisSetting,
    ) -> DesignResult<bool> {
        match s {
            AxisSetting::Line(l) => input.set_by_line(self, *l),
            AxisSetting::CircularFace(f) => input.set_by_circular_face(self, f),
            AxisSetting::PerpendicularAtPoint { face, point } => {
                input.set_by_perpendicular_at_point(self, face, point)
            }
            AxisSetting::TwoPlanes { one, two } => input.set_by_two_planes(self, one, two),
            AxisSetting::TwoPoints { one, two } => input.set_by_two_points(self, one, two),
            AxisSetting::TwoSnapPoints { one, two } => {
                input.set_by_two_snap_points(self, Some(one), Some(two))
            }
            AxisSetting::Edge(e) => input.set_by_edge(self, e),
            AxisSetting::NormalToFaceAtPoint { face, point } => {
                input.set_by_normal_to_face_at_point(self, face, point)
            }
            AxisSetting::NormalToFaceAtSnapPoint { face, snap } => {
                input.set_by_normal_to_face_at_snap_point(self, face, Some(snap))
            }
        }
    }

    fn apply_point_setting(
        &self,
        input: &mut ConstructionInput<PointSetting>,
        s: &PointSetting,
    ) -> DesignResult<bool> {
        match s {
            PointSetting::TwoEdges { one, two } => input.set_by_two_edges(self, one, two),
            PointSetting::ThreePlanes { one, two, three } => {
                input.set_by_three_planes(self, one, two, three)
            }
            PointSetting::EdgePlane { edge, plane } => input.set_by_edge_plane(self, edge, plane),
            PointSetting::Center(e) => input.set_by_center(self, e),
            PointSetting::Point(e) => input.set_by_point(self, e),
            PointSetting::DistanceOnPath { path, distance } => {
                input.set_by_distance_on_path(self, path, distance)
            }
            PointSetting::Path {
                path,
                distance_type,
                distance,
            } => input.set_by_path(self, path, *distance_type, distance),
            PointSetting::SnapPoint(s) => input.set_by_snap_point(self, Some(s)),
        }
    }
}
