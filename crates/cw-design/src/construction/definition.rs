//! Stored construction definitions: what a construction entity was made from, in the
//! design-local form the history records and the state keeps.
//!
//! A definition names its inputs as [`RefSpec`]s and its values as [`Value`]s. In the
//! history a value is the expression or real the caller gave; once applied to a
//! parametric entity it is the model parameter that now controls it, and in an entity
//! without history it is the plain number it was evaluated to.

use serde::{Deserialize, Serialize};

use super::entity::{ConstructionKind, PathDistanceType, SnapPointType, Target};
use super::geometry::{AxisLine, CurveGeometry, PlaneFrame, SurfaceGeometry};

/// A value of a definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Value {
    /// An expression, evaluated in the slot's unit.
    Expression(String),
    /// A real number in internal units (cm, rad or unitless).
    Real(f64),
    /// The model parameter (by index) that controls the value.
    Param(u64),
}

/// The unit kind of a value slot.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub(crate) enum SlotUnit {
    /// A length (cm).
    Length,
    /// An angle (rad).
    Angle,
    /// No unit.
    Unitless,
}

/// A reference to an input, by design-local indices.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum RefSpec {
    /// A transient plane.
    Plane(PlaneFrame),
    /// A transient point.
    Point([f64; 3]),
    /// A transient unbounded line.
    Line(AxisLine),
    /// A construction entity, seen through an occurrence path when `context` is not empty.
    Construction {
        /// The kind.
        kind: ConstructionKind,
        /// The entity.
        target: Target,
        /// The occurrence path.
        context: Vec<u64>,
    },
    /// A B-Rep face.
    Face {
        /// The body (producing entry and ordinal), when the face is on a design body.
        body: Option<(u64, u32)>,
        /// The face id.
        id: u32,
        /// The surface.
        surface: SurfaceGeometry,
        /// Whether the face normal is reversed.
        reversed: bool,
        /// A point on the face.
        point_on_face: [f64; 3],
        /// The centroid.
        centroid: [f64; 3],
        /// The extent along the surface axis.
        #[serde(default)]
        axial_extent: Option<[f64; 2]>,
        /// The edge ids.
        edge_ids: Vec<u32>,
        /// The occurrence path.
        context: Vec<u64>,
    },
    /// A B-Rep edge.
    Edge {
        /// The body.
        body: Option<(u64, u32)>,
        /// The edge id.
        id: u32,
        /// The curve.
        curve: CurveGeometry,
        /// The occurrence path.
        context: Vec<u64>,
    },
    /// A B-Rep vertex.
    Vertex {
        /// The body.
        body: Option<(u64, u32)>,
        /// The vertex id.
        id: u32,
        /// The position.
        point: [f64; 3],
        /// The occurrence path.
        context: Vec<u64>,
    },
    /// A sketch point.
    SketchPoint {
        /// The sketch entry.
        sketch: u64,
        /// The point id.
        id: u32,
        /// The position.
        point: [f64; 3],
    },
    /// A sketch curve.
    SketchCurve {
        /// The sketch entry.
        sketch: u64,
        /// The curve id.
        id: u32,
        /// The curve.
        curve: CurveGeometry,
    },
    /// A profile.
    Profile {
        /// The sketch entry.
        sketch: u64,
        /// The profile id.
        id: u32,
        /// The profile plane.
        plane: PlaneFrame,
        /// The centroid.
        centroid: [f64; 3],
        /// A point inside.
        point: [f64; 3],
        /// The bounding curves (id and geometry).
        curves: Vec<(u32, CurveGeometry)>,
    },
    /// A sketch.
    Sketch {
        /// The sketch entry.
        sketch: u64,
        /// The sketch plane.
        plane: PlaneFrame,
        /// The profiles (id, plane, centroid, inside point, curves).
        profiles: Vec<ProfileSpec>,
    },
    /// A path of edges and sketch curves.
    Path(Vec<RefSpec>),
    /// A snap point.
    Snap(Box<SnapSpec>),
}

/// A profile of a sketch reference.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ProfileSpec {
    /// The profile id.
    pub id: u32,
    /// The plane.
    pub plane: PlaneFrame,
    /// The centroid.
    pub centroid: [f64; 3],
    /// A point inside.
    pub point: [f64; 3],
    /// The bounding curves.
    pub curves: Vec<(u32, CurveGeometry)>,
}

/// A snap point as a definition input.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SnapSpec {
    /// The host entity.
    pub host: RefSpec,
    /// The disambiguating reference entity.
    pub reference: Option<RefSpec>,
    /// The snapped point (world space of the host's design) when the snap was created.
    pub point: [f64; 3],
    /// Whether the point was given explicitly.
    pub explicit: bool,
    /// The snap type.
    pub snap_type: SnapPointType,
}

impl RefSpec {
    /// The construction entities, sketches and bodies the reference reads, as
    /// `(kind, index)` for dependency recording: constructions by index, sketches by entry,
    /// bodies by their producing entry.
    pub(crate) fn suppliers(&self, out: &mut Vec<u64>) {
        match self {
            Self::Construction {
                target: Target::User(i),
                ..
            } => out.push(*i),
            Self::Face { body, .. } | Self::Edge { body, .. } | Self::Vertex { body, .. } => {
                if let Some((source, _)) = body {
                    out.push(*source);
                }
            }
            Self::SketchPoint { sketch, .. }
            | Self::SketchCurve { sketch, .. }
            | Self::Profile { sketch, .. }
            | Self::Sketch { sketch, .. } => out.push(*sketch),
            Self::Path(members) => {
                for m in members {
                    m.suppliers(out);
                }
            }
            Self::Snap(s) => {
                s.host.suppliers(out);
                if let Some(r) = &s.reference {
                    r.suppliers(out);
                }
            }
            Self::Plane(_) | Self::Point(_) | Self::Line(_) | Self::Construction { .. } => {}
        }
    }
}

/// The zero-angle frame of an angle plane made without a reference: the line direction
/// and the reference normal when the plane was made. A recompute turns the stored normal
/// with the line.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct AngleFrame {
    /// The line direction when the plane was made.
    pub direction: [f64; 3],
    /// The reference normal when the plane was made.
    pub normal: [f64; 3],
}

/// How a construction plane is defined.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum PlaneDef {
    /// A fixed plane (`ConstructionPlaneByPlaneDefinition`): origin planes, planes without
    /// history and `setByPlane`.
    ByPlane(PlaneFrame),
    /// Offset from a planar entity along its normal.
    Offset {
        /// The planar entity.
        planar: RefSpec,
        /// The signed offset (length).
        offset: Value,
    },
    /// Through a line at an angle to a reference.
    AtAngle {
        /// The linear entity.
        linear: RefSpec,
        /// The angle.
        angle: Value,
        /// The reference.
        planar: Option<RefSpec>,
        /// Without a reference, the zero-angle frame fixed when the plane was made.
        #[serde(default)]
        frame: Option<AngleFrame>,
    },
    /// Through the axis of a cylindrical or conical face at an angle to a reference.
    AtAngleOnCurvedFace {
        /// The curved face.
        face: RefSpec,
        /// The angle.
        angle: Value,
        /// The reference.
        planar: Option<RefSpec>,
        /// Without a reference, the zero-angle frame fixed when the plane was made.
        #[serde(default)]
        frame: Option<AngleFrame>,
    },
    /// Tangent to a cylindrical or conical face.
    Tangent {
        /// The face.
        face: RefSpec,
        /// The angle about the face axis.
        angle: Value,
        /// The reference.
        planar: Option<RefSpec>,
    },
    /// The mid-plane of two planar entities.
    Midplane {
        /// The first planar entity.
        one: RefSpec,
        /// The second planar entity.
        two: RefSpec,
    },
    /// Through two coplanar lines.
    TwoEdges {
        /// The first line.
        one: RefSpec,
        /// The second line.
        two: RefSpec,
    },
    /// Through three points.
    ThreePoints {
        /// The first point (the origin).
        one: RefSpec,
        /// The second point.
        two: RefSpec,
        /// The third point.
        three: RefSpec,
    },
    /// Tangent to a face at the face point nearest a point.
    TangentAtPoint {
        /// The face.
        face: RefSpec,
        /// The point.
        point: RefSpec,
    },
    /// Normal to a path.
    Path {
        /// The path members.
        path: Vec<RefSpec>,
        /// Proportional or physical.
        distance_type: PathDistanceType,
        /// The distance (unitless fraction or length).
        distance: Value,
        /// The object projected onto the path (To-Object positioning).
        to_object: Option<RefSpec>,
        /// The offset along the path from the projected object.
        offset: Option<Value>,
    },
    /// Parallel to a planar entity through a point.
    OffsetThroughPoint {
        /// The planar entity.
        planar: RefSpec,
        /// The point.
        point: RefSpec,
    },
    /// Perpendicular to a planar entity.
    Perpendicular {
        /// The planar entity.
        planar: RefSpec,
        /// The offset along the new normal (length).
        distance: Option<Value>,
        /// The entity the plane passes through.
        reference: Option<RefSpec>,
        /// Whether the plane follows the reference's U (else V) direction.
        use_u: bool,
    },
}

/// How a construction axis is defined.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum AxisDef {
    /// A fixed line (`ConstructionAxisByLineDefinition`).
    ByLine(AxisLine),
    /// The axis of a cylindrical, conical or toroidal face.
    CircularFace {
        /// The face.
        face: RefSpec,
    },
    /// Along the face normal at the face point of a point.
    PerpendicularAtPoint {
        /// The face.
        face: RefSpec,
        /// The point.
        point: RefSpec,
    },
    /// The intersection line of two planar entities.
    TwoPlanes {
        /// The first planar entity.
        one: RefSpec,
        /// The second planar entity.
        two: RefSpec,
    },
    /// Through two points.
    TwoPoints {
        /// The first point.
        one: RefSpec,
        /// The second point.
        two: RefSpec,
    },
    /// Along an edge or line.
    Edge {
        /// The edge, axis or line.
        edge: RefSpec,
    },
    /// Through a point along the face normal at the nearest face point.
    NormalToFaceAtPoint {
        /// The face.
        face: RefSpec,
        /// The point.
        point: RefSpec,
    },
}

/// How a construction point is defined.
// Value types that mirror the API definitions; references carry their geometry inline,
// so boxing variants is not worth the ergonomic cost.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum PointDef {
    /// At a point entity or a fixed position (`ConstructionPointPointDefinition`).
    Point {
        /// The point entity (a transient point for a point without history).
        point: RefSpec,
    },
    /// Where two lines meet.
    TwoEdges {
        /// The first line.
        one: RefSpec,
        /// The second line.
        two: RefSpec,
    },
    /// Where three planes meet.
    ThreePlanes {
        /// The first plane.
        one: RefSpec,
        /// The second plane.
        two: RefSpec,
        /// The third plane.
        three: RefSpec,
    },
    /// Where a line meets a plane.
    EdgePlane {
        /// The line.
        edge: RefSpec,
        /// The plane.
        plane: RefSpec,
    },
    /// The centre of a circular entity or a sphere or torus.
    Center {
        /// The circular entity.
        entity: RefSpec,
    },
    /// Along a path.
    Path {
        /// The path members.
        path: Vec<RefSpec>,
        /// Proportional or physical.
        distance_type: PathDistanceType,
        /// The distance.
        distance: Value,
    },
}

/// A construction definition of any kind.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Definition {
    /// A plane.
    Plane(PlaneDef),
    /// An axis.
    Axis(AxisDef),
    /// A point.
    Point(PointDef),
}

impl Definition {
    /// The kind of entity it defines.
    pub(crate) const fn kind(&self) -> ConstructionKind {
        match self {
            Self::Plane(_) => ConstructionKind::Plane,
            Self::Axis(_) => ConstructionKind::Axis,
            Self::Point(_) => ConstructionKind::Point,
        }
    }

    /// Whether the definition is a fixed one (no inputs): the definition of every entity
    /// without history.
    pub(crate) const fn is_fixed(&self) -> bool {
        matches!(
            self,
            Self::Plane(PlaneDef::ByPlane(_))
                | Self::Axis(AxisDef::ByLine(_))
                | Self::Point(PointDef::Point {
                    point: RefSpec::Point(_)
                })
        )
    }

    /// The references the definition reads, in argument order.
    pub(crate) fn refs(&self) -> Vec<&RefSpec> {
        let mut out: Vec<&RefSpec> = Vec::new();
        match self {
            Self::Plane(p) => match p {
                PlaneDef::ByPlane(_) => {}
                PlaneDef::Offset { planar, .. } => out.push(planar),
                PlaneDef::AtAngle { linear, planar, .. } => {
                    out.push(linear);
                    out.extend(planar);
                }
                PlaneDef::AtAngleOnCurvedFace { face, planar, .. }
                | PlaneDef::Tangent { face, planar, .. } => {
                    out.push(face);
                    out.extend(planar);
                }
                PlaneDef::Midplane { one, two } | PlaneDef::TwoEdges { one, two } => {
                    out.push(one);
                    out.push(two);
                }
                PlaneDef::ThreePoints { one, two, three } => {
                    out.push(one);
                    out.push(two);
                    out.push(three);
                }
                PlaneDef::TangentAtPoint { face, point } => {
                    out.push(face);
                    out.push(point);
                }
                PlaneDef::Path {
                    path, to_object, ..
                } => {
                    out.extend(path.iter());
                    out.extend(to_object);
                }
                PlaneDef::OffsetThroughPoint { planar, point } => {
                    out.push(planar);
                    out.push(point);
                }
                PlaneDef::Perpendicular {
                    planar, reference, ..
                } => {
                    out.push(planar);
                    out.extend(reference);
                }
            },
            Self::Axis(a) => match a {
                AxisDef::ByLine(_) => {}
                AxisDef::CircularFace { face } => out.push(face),
                AxisDef::PerpendicularAtPoint { face, point }
                | AxisDef::NormalToFaceAtPoint { face, point } => {
                    out.push(face);
                    out.push(point);
                }
                AxisDef::TwoPlanes { one, two } | AxisDef::TwoPoints { one, two } => {
                    out.push(one);
                    out.push(two);
                }
                AxisDef::Edge { edge } => out.push(edge),
            },
            Self::Point(p) => match p {
                PointDef::Point { point } => out.push(point),
                PointDef::TwoEdges { one, two } => {
                    out.push(one);
                    out.push(two);
                }
                PointDef::ThreePlanes { one, two, three } => {
                    out.push(one);
                    out.push(two);
                    out.push(three);
                }
                PointDef::EdgePlane { edge, plane } => {
                    out.push(edge);
                    out.push(plane);
                }
                PointDef::Center { entity } => out.push(entity),
                PointDef::Path { path, .. } => out.extend(path.iter()),
            },
        }
        out
    }

    /// The entries the definition depends on, without repeats, in first-use order.
    pub(crate) fn suppliers(&self) -> Vec<u64> {
        let mut all = Vec::new();
        for r in self.refs() {
            r.suppliers(&mut all);
        }
        let mut out: Vec<u64> = Vec::new();
        for s in all {
            if !out.contains(&s) {
                out.push(s);
            }
        }
        out
    }

    /// The value slots in order, with their unit kind.
    pub(crate) fn values(&self) -> Vec<(&Value, SlotUnit)> {
        let mut out = Vec::new();
        match self {
            Self::Plane(p) => match p {
                PlaneDef::Offset { offset, .. } => out.push((offset, SlotUnit::Length)),
                PlaneDef::AtAngle { angle, .. }
                | PlaneDef::AtAngleOnCurvedFace { angle, .. }
                | PlaneDef::Tangent { angle, .. } => out.push((angle, SlotUnit::Angle)),
                PlaneDef::Path {
                    distance_type,
                    distance,
                    offset,
                    ..
                } => {
                    out.push((distance, path_unit(*distance_type)));
                    if let Some(o) = offset {
                        out.push((o, SlotUnit::Length));
                    }
                }
                PlaneDef::Perpendicular {
                    distance: Some(d), ..
                } => out.push((d, SlotUnit::Length)),
                _ => {}
            },
            Self::Point(PointDef::Path {
                distance_type,
                distance,
                ..
            }) => out.push((distance, path_unit(*distance_type))),
            _ => {}
        }
        out
    }

    /// The value slots, mutable, in the order of [`Definition::values`].
    pub(crate) fn values_mut(&mut self) -> Vec<&mut Value> {
        let mut out = Vec::new();
        match self {
            Self::Plane(p) => match p {
                PlaneDef::Offset { offset, .. } => out.push(offset),
                PlaneDef::AtAngle { angle, .. }
                | PlaneDef::AtAngleOnCurvedFace { angle, .. }
                | PlaneDef::Tangent { angle, .. } => out.push(angle),
                PlaneDef::Path {
                    distance, offset, ..
                } => {
                    out.push(distance);
                    if let Some(o) = offset {
                        out.push(o);
                    }
                }
                PlaneDef::Perpendicular {
                    distance: Some(d), ..
                } => out.push(d),
                _ => {}
            },
            Self::Point(PointDef::Path { distance, .. }) => out.push(distance),
            _ => {}
        }
        out
    }

    /// The `creationType` a parametric feature of this definition persists.
    pub(crate) fn creation_type(&self) -> Option<u32> {
        Some(match self {
            Self::Plane(p) => match p {
                PlaneDef::ByPlane(_) => return None,
                PlaneDef::Offset { .. } | PlaneDef::OffsetThroughPoint { .. } => 0,
                PlaneDef::Tangent { planar, .. } => {
                    if planar.is_some() {
                        10
                    } else {
                        1
                    }
                }
                PlaneDef::ThreePoints { .. } => 2,
                PlaneDef::Midplane { .. } => 3,
                PlaneDef::AtAngle { linear, planar, .. } => angle_creation_type(linear, planar),
                PlaneDef::AtAngleOnCurvedFace { face, planar, .. } => {
                    angle_creation_type(face, planar)
                }
                PlaneDef::Path { to_object, .. } => {
                    if to_object.is_some() {
                        15
                    } else {
                        6
                    }
                }
                PlaneDef::TwoEdges { .. } => 7,
                PlaneDef::TangentAtPoint { .. } => 9,
                PlaneDef::Perpendicular { .. } => 12,
            },
            Self::Axis(a) => match a {
                AxisDef::ByLine(_) => return None,
                AxisDef::CircularFace { .. } => 0,
                AxisDef::NormalToFaceAtPoint { .. } => 1,
                AxisDef::TwoPlanes { .. } => 2,
                AxisDef::TwoPoints { .. } => 3,
                AxisDef::Edge { .. } => 4,
                AxisDef::PerpendicularAtPoint { .. } => 6,
            },
            Self::Point(p) => match p {
                PointDef::Point { .. } => 0,
                PointDef::TwoEdges { .. } => 1,
                PointDef::ThreePlanes { .. } => 2,
                PointDef::Center { .. } => 3,
                PointDef::EdgePlane { .. } => 4,
                PointDef::Path { .. } => 6,
            },
        })
    }
}

/// The unit of a path distance.
const fn path_unit(t: PathDistanceType) -> SlotUnit {
    match t {
        PathDistanceType::Proportional => SlotUnit::Unitless,
        PathDistanceType::Physical => SlotUnit::Length,
    }
}

/// The `creationType` of a plane through a line at an angle: with no reference 5 + 8·f,
/// with one 14 when f else 11, where f is set when the first input is a face.
fn angle_creation_type(first: &RefSpec, reference: &Option<RefSpec>) -> u32 {
    let f = u32::from(matches!(first, RefSpec::Face { .. }));
    match reference {
        None => 5 + 8 * f,
        Some(_) => {
            if f == 1 {
                14
            } else {
                11
            }
        }
    }
}

/// The work one `add` submits: the non-parametric request every input builds, and for a
/// parametric target the design-capture request that creates the timeline feature.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum RequestKind {
    /// A plane offset from a plane (also a fixed plane and an offset through a point).
    PlaneOffset,
    /// A plane through a line at an angle.
    PlaneLineAndAngle,
    /// A plane tangent to a cylinder or cone.
    PlaneTangentToCylinder,
    /// The mid-plane of two planes.
    PlaneTwoPlanes,
    /// A plane through two lines.
    PlaneTwoLines,
    /// A plane through three points.
    PlaneThreePoints,
    /// A plane tangent to a face at a point.
    PlaneTangentAtPoint,
    /// A plane from a location and a vector (path planes, direct).
    PlaneLocationAndVector,
    /// A plane along a path (parametric).
    PlaneAlongPath,
    /// A plane perpendicular to a plane.
    PlanePerpendicular,
    /// An axis from a line.
    AxisLine,
    /// An axis from a cylindrical face.
    AxisCylinderFace,
    /// An axis from a location and a vector.
    AxisLocationAndVector,
    /// An axis from two planes.
    AxisTwoPlanes,
    /// An axis from two points.
    AxisTwoPoints,
    /// An axis normal to a face through a point.
    AxisPointAndFace,
    /// The parametric axis request (one request with a creation type).
    AxisParametric,
    /// A point from a point.
    PointPoint,
    /// A point from two lines.
    PointTwoLines,
    /// A point from three planes.
    PointThreePlanes,
    /// A point from a line and a plane.
    PointLineAndPlane,
    /// A point at a centre.
    PointCircleOrSphere,
    /// The parametric point request.
    PointParametric,
    /// A point along a path (parametric).
    PointAlongPath,
}

/// The request pair an input submits: `(parametric, direct)`. The parametric request is
/// `None` for the inputs that only exist without history.
pub(crate) fn request_pair(def: &Definition) -> (Option<RequestKind>, RequestKind) {
    use RequestKind as R;
    match def {
        Definition::Plane(p) => match p {
            PlaneDef::ByPlane(_) => (None, R::PlaneOffset),
            PlaneDef::Offset { .. } | PlaneDef::OffsetThroughPoint { .. } => {
                (Some(R::PlaneOffset), R::PlaneOffset)
            }
            PlaneDef::AtAngle { .. } | PlaneDef::AtAngleOnCurvedFace { .. } => {
                (Some(R::PlaneLineAndAngle), R::PlaneLineAndAngle)
            }
            PlaneDef::Tangent { .. } => {
                (Some(R::PlaneTangentToCylinder), R::PlaneTangentToCylinder)
            }
            PlaneDef::Midplane { .. } => (Some(R::PlaneTwoPlanes), R::PlaneTwoPlanes),
            PlaneDef::TwoEdges { .. } => (Some(R::PlaneTwoLines), R::PlaneTwoLines),
            PlaneDef::ThreePoints { .. } => (Some(R::PlaneThreePoints), R::PlaneThreePoints),
            PlaneDef::TangentAtPoint { .. } => {
                (Some(R::PlaneTangentAtPoint), R::PlaneTangentAtPoint)
            }
            PlaneDef::Path { .. } => (Some(R::PlaneAlongPath), R::PlaneLocationAndVector),
            PlaneDef::Perpendicular { .. } => (Some(R::PlanePerpendicular), R::PlanePerpendicular),
        },
        Definition::Axis(a) => match a {
            AxisDef::ByLine(_) => (None, R::AxisLine),
            AxisDef::CircularFace { .. } => (Some(R::AxisParametric), R::AxisCylinderFace),
            AxisDef::PerpendicularAtPoint { .. } => {
                (Some(R::AxisParametric), R::AxisLocationAndVector)
            }
            AxisDef::TwoPlanes { .. } => (Some(R::AxisParametric), R::AxisTwoPlanes),
            AxisDef::TwoPoints { .. } => (Some(R::AxisParametric), R::AxisTwoPoints),
            AxisDef::Edge { .. } => (Some(R::AxisParametric), R::AxisLine),
            AxisDef::NormalToFaceAtPoint { .. } => (Some(R::AxisParametric), R::AxisPointAndFace),
        },
        Definition::Point(p) => match p {
            PointDef::Point {
                point: RefSpec::Point(_),
            } => (None, R::PointPoint),
            PointDef::Point { .. } => (Some(R::PointParametric), R::PointPoint),
            PointDef::TwoEdges { .. } => (Some(R::PointParametric), R::PointTwoLines),
            PointDef::ThreePlanes { .. } => (Some(R::PointParametric), R::PointThreePlanes),
            PointDef::EdgePlane { .. } => (Some(R::PointParametric), R::PointLineAndPlane),
            PointDef::Center { .. } => (Some(R::PointParametric), R::PointCircleOrSphere),
            PointDef::Path { .. } => (Some(R::PointAlongPath), R::PointAlongPath),
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane_ref() -> RefSpec {
        RefSpec::Plane(PlaneFrame::XY)
    }

    fn face() -> RefSpec {
        RefSpec::Face {
            body: Some((7, 0)),
            id: 0,
            surface: SurfaceGeometry::Cylinder {
                origin: [0.0; 3],
                axis: [0.0, 0.0, 1.0],
                radius: 1.0,
            },
            reversed: false,
            point_on_face: [1.0, 0.0, 0.0],
            centroid: [0.0; 3],
            axial_extent: None,
            edge_ids: Vec::new(),
            context: Vec::new(),
        }
    }

    #[test]
    fn creation_types_follow_the_persisted_codes() {
        let line = RefSpec::Line(AxisLine::X);
        let angle = |first: RefSpec, planar: Option<RefSpec>| {
            Definition::Plane(PlaneDef::AtAngle {
                linear: first,
                angle: Value::Real(0.0),
                planar,
                frame: None,
            })
            .creation_type()
        };
        assert_eq!(angle(line.clone(), None), Some(5));
        assert_eq!(angle(face(), None), Some(13));
        assert_eq!(angle(line, Some(plane_ref())), Some(11));
        assert_eq!(angle(face(), Some(plane_ref())), Some(14));
        let tangent = |planar| {
            Definition::Plane(PlaneDef::Tangent {
                face: face(),
                angle: Value::Real(0.0),
                planar,
            })
            .creation_type()
        };
        assert_eq!(tangent(None), Some(1));
        assert_eq!(tangent(Some(plane_ref())), Some(10));
        assert_eq!(
            Definition::Plane(PlaneDef::ByPlane(PlaneFrame::XY)).creation_type(),
            None
        );
        assert_eq!(
            Definition::Axis(AxisDef::PerpendicularAtPoint {
                face: face(),
                point: RefSpec::Point([0.0; 3])
            })
            .creation_type(),
            Some(6)
        );
    }

    #[test]
    fn suppliers_are_collected_once_in_order() {
        let d = Definition::Plane(PlaneDef::ThreePoints {
            one: RefSpec::SketchPoint {
                sketch: 4,
                id: 1,
                point: [0.0; 3],
            },
            two: face(),
            three: RefSpec::SketchPoint {
                sketch: 4,
                id: 2,
                point: [1.0, 0.0, 0.0],
            },
        });
        assert_eq!(d.suppliers(), vec![4, 7]);
        assert!(Definition::Plane(PlaneDef::ByPlane(PlaneFrame::XY)).is_fixed());
    }
}
