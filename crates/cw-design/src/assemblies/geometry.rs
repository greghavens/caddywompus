//! `JointGeometry` (design-structure.md §10.1): the coordinate system a joint or joint
//! origin is built on, made by twelve static factories.
//!
//! A factory validates its arguments and either returns the finished geometry or fails
//! (code 3 for an argument problem, code 2 for an internal check); no partial object is
//! ever returned. The frame itself is computed by the design ([`Design::joint_geometry_frame`])
//! from the referenced entities' current geometry, in the space of the component that
//! owns them, and carried into the assembly through the entities' occurrence path.

use cw_math::CurveEvaluator;
use serde::{Deserialize, Serialize};

use super::frame::{Frame, project_on_line};
use crate::construction::definition::RefSpec;
use crate::construction::geometry::{CurveGeometry, PlaneFrame, SurfaceGeometry, SurfaceKind};
use crate::construction::{ConstructionEntity, ConstructionKind};
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::matrix;
use crate::properties::solid::{add, cross, dot, norm, scale, sub, unit};
use crate::types::{IDENTITY, Transform};

/// `JointGeometryTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum JointGeometryType {
    /// A construction point.
    ConstructionPoint = 0,
    /// A sketch point.
    SketchPoint = 1,
    /// A B-Rep vertex.
    BRepVertex = 2,
    /// A B-Rep edge.
    BRepEdge = 3,
    /// A sketch curve.
    SketchCurve = 4,
    /// A sketch profile.
    Profile = 5,
    /// A planar face.
    PlanarBRepFace = 6,
    /// A non-planar face.
    NonPlanarBRepFace = 7,
    /// Between two planes.
    BetweenTwoPlanes = 8,
    /// The intersection of two edges.
    ByTwoEdgeIntersection = 9,
    /// A point tangent on a face.
    TangentBRepFace = 10,
    /// A point on an edge of a tangent face.
    TangentBRepFaceEdge = 11,
}

impl JointGeometryType {
    /// The type of a stored value.
    #[must_use]
    pub const fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::ConstructionPoint,
            1 => Self::SketchPoint,
            2 => Self::BRepVertex,
            3 => Self::BRepEdge,
            4 => Self::SketchCurve,
            5 => Self::Profile,
            6 => Self::PlanarBRepFace,
            7 => Self::NonPlanarBRepFace,
            8 => Self::BetweenTwoPlanes,
            9 => Self::ByTwoEdgeIntersection,
            10 => Self::TangentBRepFace,
            11 => Self::TangentBRepFaceEdge,
            _ => return None,
        })
    }
}

/// `JointKeyPointTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum KeyPoint {
    /// The start.
    Start = 0,
    /// The middle.
    Middle = 1,
    /// The end.
    End = 2,
    /// The centre.
    Center = 3,
}

impl KeyPoint {
    /// The key point of an API value; values above 3 are rejected (code 3).
    ///
    /// # Errors
    /// Code 3 for a value outside 0..=3.
    pub fn from_api(v: i32) -> DesignResult<Self> {
        Ok(match v {
            0 => Self::Start,
            1 => Self::Middle,
            2 => Self::End,
            3 => Self::Center,
            _ => return Err(DesignError::bad_call("invalid parameter keyPointType")),
        })
    }
}

/// `JointQuadrantAngleTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum QuadrantAngle {
    /// 0.
    Start = 0,
    /// π/2.
    Quarter = 1,
    /// π.
    Middle = 2,
    /// 3π/2.
    ThirdQuarter = 3,
}

/// `JointTangentFaceTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum TangentFaceType {
    /// Not a tangent face geometry.
    None = 0,
    /// A cylinder or cone.
    CylinderOrCone = 1,
    /// A sphere.
    Sphere = 2,
    /// A torus.
    Torus = 3,
    /// A spline.
    Spline = 4,
}

/// `JointTangentFaceEdgePointTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum TangentFaceEdgePoint {
    /// The start.
    Start = 0,
    /// A quarter along.
    Quarter = 1,
    /// Halfway.
    Middle = 2,
    /// Three quarters along.
    ThirdQuarter = 3,
    /// The end.
    End = 4,
}

const QUADRANTS: [f64; 4] = [
    0.0,
    std::f64::consts::FRAC_PI_2,
    std::f64::consts::PI,
    3.0 * std::f64::consts::FRAC_PI_2,
];

/// A quadrant enum value as its stored angle; values above 3 are rejected.
fn quadrant(v: i32, name: &str) -> DesignResult<f64> {
    usize::try_from(v)
        .ok()
        .and_then(|i| QUADRANTS.get(i).copied())
        .ok_or_else(|| DesignError::bad_call(format!("invalid parameter {name}")))
}

/// A Start/Middle/End value as a fraction 0, 0.5, 1; Center and above are rejected.
fn fraction(v: i32, name: &str) -> DesignResult<f64> {
    match v {
        0 => Ok(0.0),
        1 => Ok(0.5),
        2 => Ok(1.0),
        _ => Err(DesignError::bad_call(format!("invalid parameter {name}"))),
    }
}

/// The stored, serializable form of a joint geometry.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GeometrySpec {
    /// The stored type (0–11).
    pub stored: JointGeometryType,
    /// The key point.
    pub key_point: KeyPoint,
    /// The defining entity.
    pub entity_one: RefSpec,
    /// The second entity (an edge of a planar face, a profile curve, the second edge).
    pub entity_two: Option<RefSpec>,
    /// The first plane of a between-two-planes geometry.
    pub plane_one: Option<RefSpec>,
    /// The second plane.
    pub plane_two: Option<RefSpec>,
    /// The tangent face type.
    pub tangent_face: TangentFaceType,
    /// The first tangent-face parameter.
    pub param_one: f64,
    /// The second tangent-face parameter.
    pub param_two: f64,
}

/// A joint geometry (transient until used).
#[derive(Clone, Debug, PartialEq)]
pub struct JointGeometry {
    stored: JointGeometryType,
    key_point: KeyPoint,
    entity_one: ConstructionEntity,
    entity_two: Option<ConstructionEntity>,
    plane_one: Option<ConstructionEntity>,
    plane_two: Option<ConstructionEntity>,
    tangent_face: TangentFaceType,
    param_one: f64,
    param_two: f64,
}

fn face_kind(e: &ConstructionEntity) -> Option<SurfaceKind> {
    match e {
        ConstructionEntity::Face(f) => Some(f.surface.kind()),
        _ => None,
    }
}

fn is_sketch_curve(e: &ConstructionEntity) -> bool {
    matches!(e, ConstructionEntity::SketchCurve(_))
}

fn curve_of(e: &ConstructionEntity) -> Option<&CurveGeometry> {
    match e {
        ConstructionEntity::Edge(x) => Some(&x.curve),
        ConstructionEntity::SketchCurve(c) => Some(&c.curve),
        _ => None,
    }
}

fn is_closed_conic(c: &CurveGeometry) -> bool {
    matches!(c, CurveGeometry::Circle { .. })
        || (matches!(c, CurveGeometry::Ellipse { .. }) && c.is_closed())
}

fn bad(msg: &str) -> DesignError {
    DesignError::bad_call(msg.to_owned())
}

fn null(e: Option<&ConstructionEntity>, name: &str) -> DesignResult<()> {
    if e.is_none() {
        return Err(DesignError::bad_call(format!("invalid argument {name}")));
    }
    Ok(())
}

impl JointGeometry {
    fn new(stored: JointGeometryType, key_point: KeyPoint, one: ConstructionEntity) -> Self {
        Self {
            stored,
            key_point,
            entity_one: one,
            entity_two: None,
            plane_one: None,
            plane_two: None,
            tangent_face: TangentFaceType::None,
            param_one: 0.0,
            param_two: 0.0,
        }
    }

    /// `createByPlanarFace(face, edge, keyPointType)`.
    ///
    /// # Errors
    /// Code 3: a missing or non-planar face; a key point outside 0..=3; with a key point
    /// other than Center, a missing edge, an edge not on the face or a closed circle or
    /// ellipse.
    pub fn create_by_planar_face(
        face: Option<&ConstructionEntity>,
        edge: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<Self> {
        api(|| {
            let kp = KeyPoint::from_api(key_point)?;
            null(face, "face")?;
            let face = face.unwrap_or(&ConstructionEntity::Point([0.0; 3]));
            let ConstructionEntity::Face(f) = face else {
                return Err(bad("the face is not a BRepFace"));
            };
            if f.surface.kind() != SurfaceKind::Plane {
                return Err(bad("the face is not planar"));
            }
            let mut g = Self::new(JointGeometryType::PlanarBRepFace, kp, face.clone());
            // The edge is kept as given; with Center it is not even looked at.
            g.entity_two = edge.cloned();
            if kp == KeyPoint::Center {
                return Ok(g);
            }
            null(edge, "edge")?;
            let Some(ConstructionEntity::Edge(e)) = edge else {
                return Err(bad("the edge is not a BRepEdge"));
            };
            if e.body != f.body || !f.edge_ids.contains(&e.id) {
                return Err(bad("the edge is not an edge of the face"));
            }
            if is_closed_conic(&e.curve) {
                return Err(bad("a closed edge needs the center key point"));
            }
            Ok(g)
        })
    }

    /// `createByNonPlanarFace(face, keyPointType)`.
    ///
    /// # Errors
    /// Code 3: a planar or other unsupported face; Center on a cylinder or cone; another
    /// key point on a sphere or torus.
    pub fn create_by_non_planar_face(
        face: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<Self> {
        api(|| {
            let kp = KeyPoint::from_api(key_point)?;
            null(face, "face")?;
            let face = face.unwrap_or(&ConstructionEntity::Point([0.0; 3]));
            match face_kind(face) {
                Some(SurfaceKind::Cylinder | SurfaceKind::Cone) if kp != KeyPoint::Center => {}
                Some(SurfaceKind::Sphere | SurfaceKind::Torus) if kp == KeyPoint::Center => {}
                Some(
                    SurfaceKind::Cylinder
                    | SurfaceKind::Cone
                    | SurfaceKind::Sphere
                    | SurfaceKind::Torus,
                ) => {
                    return Err(bad("invalid parameter keyPointType"));
                }
                _ => return Err(bad("the face is not a supported non-planar face")),
            }
            Ok(Self::new(
                JointGeometryType::NonPlanarBRepFace,
                kp,
                face.clone(),
            ))
        })
    }

    /// `createByProfile(profile, sketchCurve, keyPointType)`.
    ///
    /// # Errors
    /// Code 3: not a profile; an open single-line profile; with a key point other than
    /// Center, a missing curve, one that is not a boundary curve, or a closed curve.
    pub fn create_by_profile(
        profile: Option<&ConstructionEntity>,
        curve: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<Self> {
        api(|| {
            let kp = KeyPoint::from_api(key_point)?;
            null(profile, "profile")?;
            let Some(ConstructionEntity::Profile(p)) = profile else {
                return Err(bad("the argument is not a Profile"));
            };
            if p.curves.len() == 1 && p.curves[0].curve.is_linear() {
                return Err(bad("an open profile cannot define a joint"));
            }
            let mut g = Self::new(
                JointGeometryType::Profile,
                kp,
                ConstructionEntity::Profile(p.clone()),
            );
            // The curve is kept as given; a curve that is not a sketch curve is an
            // internal failure whatever the key point.
            g.entity_two = curve.cloned();
            if curve.is_some_and(|c| !is_sketch_curve(c)) {
                return Err(DesignError::internal(
                    "InternalValidationError : the curve is not a sketch curve",
                ));
            }
            if kp == KeyPoint::Center {
                return Ok(g);
            }
            let Some(c) = curve.and_then(curve_of) else {
                return Err(bad(
                    "the center key point is needed when there is no sketch curve",
                ));
            };
            if !p.curves.iter().any(|b| &b.curve == c) {
                return Err(bad("the curve is not a curve of the profile"));
            }
            if c.is_closed() {
                return Err(bad("a closed curve needs the center key point"));
            }
            Ok(g)
        })
    }

    /// `createByCurve(curve, keyPointType)`.
    ///
    /// # Errors
    /// Code 3: not an edge or sketch curve; for an edge, Center on an edge that is not
    /// circular or another key point on a closed circle or ellipse; for a sketch curve,
    /// Center on an open curve or another key point on a closed one.
    pub fn create_by_curve(
        curve: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<Self> {
        api(|| {
            let kp = KeyPoint::from_api(key_point)?;
            null(curve, "curve")?;
            let curve = curve.unwrap_or(&ConstructionEntity::Point([0.0; 3]));
            let center = kp == KeyPoint::Center;
            match curve {
                ConstructionEntity::Edge(e) => {
                    if is_closed_conic(&e.curve) != center && !(center && e.curve.is_circular()) {
                        return Err(bad("invalid parameter keyPointType"));
                    }
                    Ok(Self::new(JointGeometryType::BRepEdge, kp, curve.clone()))
                }
                ConstructionEntity::SketchCurve(c) => {
                    if c.curve.is_closed() != center {
                        return Err(bad("invalid parameter keyPointType"));
                    }
                    Ok(Self::new(JointGeometryType::SketchCurve, kp, curve.clone()))
                }
                _ => Err(bad("the argument is not a curve")),
            }
        })
    }

    /// `createByPoint(point)`.
    ///
    /// # Errors
    /// Code 3 for anything but a construction point, sketch point or vertex.
    pub fn create_by_point(point: Option<&ConstructionEntity>) -> DesignResult<Self> {
        api(|| {
            null(point, "point")?;
            let point = point.unwrap_or(&ConstructionEntity::Point([0.0; 3]));
            let t = match point {
                ConstructionEntity::Construction(k) if k.kind() == ConstructionKind::Point => {
                    JointGeometryType::ConstructionPoint
                }
                ConstructionEntity::SketchPoint(_) => JointGeometryType::SketchPoint,
                ConstructionEntity::Vertex(_) => JointGeometryType::BRepVertex,
                _ => return Err(bad("the argument is not a point")),
            };
            Ok(Self::new(t, KeyPoint::Center, point.clone()))
        })
    }

    /// `createByBetweenTwoPlanes(planeOne, planeTwo, entityOne, entityTwo, keyPointType)`.
    /// The key point is range-checked but not checked against the entity, and the planes
    /// are not checked here.
    ///
    /// # Errors
    /// Code 3 for a key point above 3, a missing plane or entity, or an entity
    /// combination that is not allowed; code 2 when the entity and planes are not in the
    /// same occurrence path.
    pub fn create_by_between_two_planes(
        plane_one: Option<&ConstructionEntity>,
        plane_two: Option<&ConstructionEntity>,
        entity_one: Option<&ConstructionEntity>,
        entity_two: Option<&ConstructionEntity>,
        key_point: i32,
    ) -> DesignResult<Self> {
        api(|| {
            // The key point is read and range-checked first, as for every method; it is not
            // checked against the entity.
            let kp = KeyPoint::from_api(key_point)?;
            null(plane_one, "planeOne")?;
            null(plane_two, "planeTwo")?;
            null(entity_one, "entityOne")?;
            let (p1, p2, e1) = (
                plane_one.unwrap_or(&ConstructionEntity::Point([0.0; 3])),
                plane_two.unwrap_or(&ConstructionEntity::Point([0.0; 3])),
                entity_one.unwrap_or(&ConstructionEntity::Point([0.0; 3])),
            );
            let stored = match (e1, entity_two) {
                (ConstructionEntity::Construction(k), None)
                    if k.kind() == ConstructionKind::Point =>
                {
                    JointGeometryType::ConstructionPoint
                }
                (ConstructionEntity::SketchPoint(_), None) => JointGeometryType::SketchPoint,
                (ConstructionEntity::Vertex(_), None) => JointGeometryType::BRepVertex,
                (ConstructionEntity::Edge(_), None) => JointGeometryType::BRepEdge,
                (ConstructionEntity::SketchCurve(_), None) => JointGeometryType::SketchCurve,
                (ConstructionEntity::Face(f), two) if f.surface.kind() == SurfaceKind::Plane => {
                    if two.is_some_and(|t| !matches!(t, ConstructionEntity::Edge(_))) {
                        return Err(bad("the second entity of a planar face must be an edge"));
                    }
                    JointGeometryType::PlanarBRepFace
                }
                (ConstructionEntity::Face(_), None) => JointGeometryType::NonPlanarBRepFace,
                // A profile takes no second entity: the check meant for its curve looks at
                // the profile itself, so any second entity is refused.
                (ConstructionEntity::Profile(_), None) => JointGeometryType::Profile,
                _ => return Err(bad("the entity cannot define a joint between two planes")),
            };
            let ctx = |e: &ConstructionEntity| entity_context(e);
            if ctx(e1) != ctx(p1) || ctx(e1) != ctx(p2) {
                return Err(DesignError::internal(
                    "InternalValidationError : the entity and planes share an occurrence path",
                ));
            }
            let mut g = Self::new(stored, kp, e1.clone());
            g.entity_two = entity_two.cloned();
            g.plane_one = Some(p1.clone());
            g.plane_two = Some(p2.clone());
            Ok(g)
        })
    }

    /// `createByTwoEdgeIntersection(edgeOne, edgeTwo)`.
    ///
    /// # Errors
    /// Code 3 when an edge is missing or not linear, the edges are on different bodies
    /// and occurrence paths, not coplanar, parallel or coincident.
    pub fn create_by_two_edge_intersection(
        edge_one: Option<&ConstructionEntity>,
        edge_two: Option<&ConstructionEntity>,
    ) -> DesignResult<Self> {
        api(|| {
            null(edge_one, "edgeOne")?;
            null(edge_two, "edgeTwo")?;
            let (Some(ConstructionEntity::Edge(a)), Some(ConstructionEntity::Edge(b))) =
                (edge_one, edge_two)
            else {
                return Err(bad("the arguments must be BRepEdges"));
            };
            let (Some(la), Some(lb)) = (a.curve.line(), b.curve.line()) else {
                return Err(bad("the edges must be linear"));
            };
            if a.context != b.context && a.body != b.body {
                return Err(bad("the edges must be on the same body or occurrence"));
            }
            if line_intersection(la.origin, la.direction, lb.origin, lb.direction).is_none() {
                return Err(bad(
                    "the edges must be coplanar and intersecting, not parallel",
                ));
            }
            let mut g = Self::new(
                JointGeometryType::ByTwoEdgeIntersection,
                KeyPoint::Center,
                ConstructionEntity::Edge(a.clone()),
            );
            g.entity_two = Some(ConstructionEntity::Edge(b.clone()));
            Ok(g)
        })
    }

    /// A tangent-face geometry: the face is checked first, then the two enum values
    /// (`params`), in argument order.
    fn tangent(
        face: Option<&ConstructionEntity>,
        kinds: &[SurfaceKind],
        tangent: TangentFaceType,
        params: impl FnOnce() -> DesignResult<(f64, f64)>,
    ) -> DesignResult<Self> {
        null(face, "face")?;
        let face = face.unwrap_or(&ConstructionEntity::Point([0.0; 3]));
        if !matches!(face, ConstructionEntity::Face(_)) {
            return Err(bad("the face must be a BRep face"));
        }
        if !face_kind(face).is_some_and(|k| kinds.contains(&k)) {
            return Err(bad("the face is not of the required surface kind"));
        }
        let (one, two) = params()?;
        let mut g = Self::new(
            JointGeometryType::TangentBRepFace,
            KeyPoint::Center,
            face.clone(),
        );
        g.tangent_face = tangent;
        g.param_one = one;
        g.param_two = two;
        Ok(g)
    }

    /// `createByCylinderOrConeFace(face, angle, height)`.
    ///
    /// # Errors
    /// Code 3, in this order, for another face kind, a quadrant above 3 or a height above
    /// 2.
    pub fn create_by_cylinder_or_cone_face(
        face: Option<&ConstructionEntity>,
        angle: i32,
        height: i32,
    ) -> DesignResult<Self> {
        api(|| {
            Self::tangent(
                face,
                &[SurfaceKind::Cylinder, SurfaceKind::Cone],
                TangentFaceType::CylinderOrCone,
                || Ok((quadrant(angle, "angle")?, fraction(height, "height")?)),
            )
        })
    }

    /// `createBySphereFace(face, azimuthAngle, polarAngle)`: polar Start/Middle/End are
    /// stored as π/2, 0, 3π/2.
    ///
    /// # Errors
    /// Code 3 for another face kind or an out-of-range enum.
    pub fn create_by_sphere_face(
        face: Option<&ConstructionEntity>,
        azimuth: i32,
        polar: i32,
    ) -> DesignResult<Self> {
        api(|| {
            Self::tangent(
                face,
                &[SurfaceKind::Sphere],
                TangentFaceType::Sphere,
                || {
                    let a = quadrant(azimuth, "azimuthAngle")?;
                    let p = match polar {
                        0 => std::f64::consts::FRAC_PI_2,
                        1 => 0.0,
                        2 => 3.0 * std::f64::consts::FRAC_PI_2,
                        _ => return Err(bad("invalid parameter polarAngle")),
                    };
                    Ok((a, p))
                },
            )
        })
    }

    /// `createByTorusFace(face, azimuthAngle, sectionAngle)`.
    ///
    /// # Errors
    /// Code 3 for another face kind or a quadrant above 3.
    pub fn create_by_torus_face(
        face: Option<&ConstructionEntity>,
        azimuth: i32,
        section: i32,
    ) -> DesignResult<Self> {
        api(|| {
            Self::tangent(face, &[SurfaceKind::Torus], TangentFaceType::Torus, || {
                Ok((
                    quadrant(azimuth, "azimuthAngle")?,
                    quadrant(section, "sectionAngle")?,
                ))
            })
        })
    }

    /// `createBySplineFace(face, paramU, paramV)`.
    ///
    /// # Errors
    /// Code 3 for another face kind or a value above 2.
    pub fn create_by_spline_face(
        face: Option<&ConstructionEntity>,
        u: i32,
        v: i32,
    ) -> DesignResult<Self> {
        api(|| {
            Self::tangent(face, &[SurfaceKind::Nurbs], TangentFaceType::Spline, || {
                Ok((fraction(u, "paramU")?, fraction(v, "paramV")?))
            })
        })
    }

    /// `createByTangentFaceEdge(face, edge, edgePointType)`: a closed edge takes Start to
    /// ThirdQuarter, an open edge Start, Middle or End; the value is stored as the
    /// fraction 0, 0.25, 0.5, 0.75 or 1.
    ///
    /// # Errors
    /// Code 3 for a planar face, an edge not on the face or a point type the edge does not
    /// take.
    pub fn create_by_tangent_face_edge(
        face: Option<&ConstructionEntity>,
        edge: Option<&ConstructionEntity>,
        point: i32,
    ) -> DesignResult<Self> {
        api(|| {
            null(face, "face")?;
            let Some(ConstructionEntity::Face(f)) = face else {
                return Err(bad("the face is not a BRepFace"));
            };
            if f.surface.kind() == SurfaceKind::Plane {
                return Err(bad("the face must be curved"));
            }
            null(edge, "edge")?;
            let Some(ConstructionEntity::Edge(e)) = edge else {
                return Err(bad("the edge is not a BRepEdge"));
            };
            if e.body != f.body || !f.edge_ids.contains(&e.id) {
                return Err(bad("the edge is not an edge of the face"));
            }
            let closed = e.curve.is_closed();
            let fraction = match (closed, point) {
                (_, 0) => 0.0,
                (true, 1) => 0.25,
                (_, 2) => 0.5,
                (true, 3) => 0.75,
                (false, 4) => 1.0,
                _ => return Err(bad("invalid parameter edgePointType")),
            };
            let mut g = Self::new(
                JointGeometryType::TangentBRepFaceEdge,
                KeyPoint::Center,
                face.cloned().unwrap_or(ConstructionEntity::Point([0.0; 3])),
            );
            g.entity_two = edge.cloned();
            g.param_one = fraction;
            Ok(g)
        })
    }

    /// `geometryType`: BetweenTwoPlanes whenever both planes are present, else the stored
    /// type.
    #[must_use]
    pub const fn geometry_type(&self) -> JointGeometryType {
        if self.plane_one.is_some() && self.plane_two.is_some() {
            JointGeometryType::BetweenTwoPlanes
        } else {
            self.stored
        }
    }

    /// The stored type.
    #[must_use]
    pub const fn stored_type(&self) -> JointGeometryType {
        self.stored
    }

    /// `keyPointType`.
    #[must_use]
    pub const fn key_point_type(&self) -> KeyPoint {
        self.key_point
    }

    /// `entityOne`.
    #[must_use]
    pub const fn entity_one(&self) -> &ConstructionEntity {
        &self.entity_one
    }

    /// `entityTwo` (only for profiles, planar faces, between two planes and two-edge
    /// intersections).
    #[must_use]
    pub fn entity_two(&self) -> Option<&ConstructionEntity> {
        match self.geometry_type() {
            JointGeometryType::Profile
            | JointGeometryType::PlanarBRepFace
            | JointGeometryType::BetweenTwoPlanes
            | JointGeometryType::ByTwoEdgeIntersection => self.entity_two.as_ref(),
            _ => None,
        }
    }

    /// `planeOne`.
    #[must_use]
    pub const fn plane_one(&self) -> Option<&ConstructionEntity> {
        self.plane_one.as_ref()
    }

    /// `planeTwo`.
    #[must_use]
    pub const fn plane_two(&self) -> Option<&ConstructionEntity> {
        self.plane_two.as_ref()
    }

    /// `tangentFaceType`.
    #[must_use]
    pub const fn tangent_face_type(&self) -> TangentFaceType {
        self.tangent_face
    }

    /// `tangentFaceParamOne`.
    #[must_use]
    pub const fn tangent_face_param_one(&self) -> f64 {
        self.param_one
    }

    /// `tangentFaceParamTwo`.
    #[must_use]
    pub const fn tangent_face_param_two(&self) -> f64 {
        self.param_two
    }

    /// The occurrence path the geometry's entities are seen through.
    #[must_use]
    pub fn context(&self) -> Vec<u64> {
        entity_context(&self.entity_one)
    }
}

/// The occurrence path an entity is seen through (empty for a native entity).
#[must_use]
pub fn entity_context(e: &ConstructionEntity) -> Vec<u64> {
    match e {
        ConstructionEntity::Construction(k) => {
            k.assembly_context().map(|p| p.path).unwrap_or_default()
        }
        ConstructionEntity::Face(f) => f.context.clone(),
        ConstructionEntity::Edge(x) => x.context.clone(),
        ConstructionEntity::Vertex(v) => v.context.clone(),
        _ => Vec::new(),
    }
}

/// The occurrence path of a stored reference.
#[must_use]
pub fn spec_context(r: &RefSpec) -> Vec<u64> {
    match r {
        RefSpec::Construction { context, .. }
        | RefSpec::Face { context, .. }
        | RefSpec::Edge { context, .. }
        | RefSpec::Vertex { context, .. } => context.clone(),
        _ => Vec::new(),
    }
}

/// The same reference seen natively (its context removed).
fn native(r: &RefSpec) -> RefSpec {
    let mut r = r.clone();
    match &mut r {
        RefSpec::Construction { context, .. }
        | RefSpec::Face { context, .. }
        | RefSpec::Edge { context, .. }
        | RefSpec::Vertex { context, .. } => context.clear(),
        _ => {}
    }
    r
}

/// The meeting point of two coplanar, non-parallel lines (`None` for parallel, coincident
/// or skew lines).
#[must_use]
pub fn line_intersection(
    o1: [f64; 3],
    d1: [f64; 3],
    o2: [f64; 3],
    d2: [f64; 3],
) -> Option<[f64; 3]> {
    let (d1, d2) = (unit(d1)?, unit(d2)?);
    let n = cross(d1, d2);
    if norm(n) <= 1e-9 {
        return None;
    }
    let w = sub(o2, o1);
    if dot(w, n).abs() > 1e-7 {
        return None;
    }
    let n2 = dot(n, n);
    let t = dot(cross(w, d2), n) / n2;
    Some(add(o1, scale(d1, t)))
}

fn plane_normal(p: &PlaneFrame) -> [f64; 3] {
    p.normal()
}

/// The point of a curve at a fraction of its parameter range.
fn curve_at(c: &CurveGeometry, t: f64) -> Option<[f64; 3]> {
    let cv = c.curve()?;
    let r = cv.parameter_range();
    let p = cv.point_at(r.start + (r.end - r.start) * t).ok()?;
    Some([p.x, p.y, p.z])
}

fn curve_key_point(c: &CurveGeometry, kp: KeyPoint) -> Option<[f64; 3]> {
    match kp {
        KeyPoint::Start => c.start_point(),
        KeyPoint::Middle => c.parameter_midpoint(),
        KeyPoint::End => c.end_point(),
        KeyPoint::Center => c.center().or_else(|| c.parameter_midpoint()),
    }
}

/// The primary axis of a curve: a line's start → end direction, a conic's normal, the
/// plane normal of a planar spline.
fn curve_z(c: &CurveGeometry) -> Option<[f64; 3]> {
    match c {
        CurveGeometry::Line { start, end } => unit(sub(*end, *start)),
        CurveGeometry::Arc { normal, .. }
        | CurveGeometry::Circle { normal, .. }
        | CurveGeometry::Ellipse { normal, .. } => unit(*normal),
        CurveGeometry::Nurbs { .. } => c.plane().map(|p| p.normal()),
    }
}

/// The candidate X of an X entity: a line's direction, a conic's normal.
fn curve_x_candidate(c: &CurveGeometry) -> Option<[f64; 3]> {
    curve_z(c)
}

/// The resolved inputs of a frame computation, in component space.
struct Local<'a> {
    state: &'a crate::state::State,
}

impl Local<'_> {
    fn construction_point(&self, r: &RefSpec) -> Option<[f64; 3]> {
        self.state.resolve_ref(&native(r), None)?.point()
    }

    fn plane_of(&self, r: &RefSpec) -> Option<PlaneFrame> {
        self.state.resolve_ref(&native(r), None)?.plane()
    }

    /// The frame of an entity (the `entityOne` of a geometry) with an optional second
    /// entity and key point.
    fn entity_frame(&self, one: &RefSpec, two: Option<&RefSpec>, kp: KeyPoint) -> Option<Frame> {
        match one {
            RefSpec::Construction { .. } | RefSpec::Vertex { .. } | RefSpec::Point(_) => {
                let p = match one {
                    RefSpec::Vertex { point, .. } => *point,
                    RefSpec::Point(p) => *p,
                    _ => self.construction_point(one)?,
                };
                Some(Frame {
                    origin: p,
                    ..Frame::WORLD
                })
            }
            RefSpec::SketchPoint { point, .. } => Frame::from_z(*point, [0.0, 0.0, 1.0], None),
            RefSpec::Edge { curve, .. } | RefSpec::SketchCurve { curve, .. } => {
                let origin = curve_key_point(curve, kp)?;
                let z = match (one, curve) {
                    (RefSpec::SketchCurve { .. }, c) if !c.is_linear() => {
                        c.plane().map(|p| p.normal()).or_else(|| curve_z(c))?
                    }
                    (_, c) => curve_z(c)?,
                };
                Frame::from_z(origin, z, None)
            }
            RefSpec::Face {
                surface,
                reversed,
                centroid,
                axial_extent,
                ..
            } => self.face_frame(surface, *reversed, *centroid, *axial_extent, two, kp),
            RefSpec::Profile {
                plane, centroid, ..
            } => {
                let z = plane_normal(plane);
                match (kp, two) {
                    (KeyPoint::Center, _) | (_, None) => Frame::from_z(*centroid, z, None),
                    (_, Some(RefSpec::SketchCurve { curve, .. } | RefSpec::Edge { curve, .. })) => {
                        let origin = curve_key_point(curve, kp)?;
                        Frame::from_z(origin, z, curve_x_candidate(curve))
                    }
                    _ => None,
                }
            }
            RefSpec::Plane(p) => Frame::from_z(p.origin, plane_normal(p), None),
            _ => None,
        }
    }

    fn face_frame(
        &self,
        surface: &SurfaceGeometry,
        reversed: bool,
        centroid: [f64; 3],
        axial_extent: Option<[f64; 2]>,
        two: Option<&RefSpec>,
        kp: KeyPoint,
    ) -> Option<Frame> {
        let sign = if reversed { -1.0 } else { 1.0 };
        match surface {
            SurfaceGeometry::Plane(p) => {
                let z = scale(plane_normal(p), sign);
                match (kp, two) {
                    (KeyPoint::Center, _) | (_, None) => Frame::from_z(centroid, z, None),
                    (_, Some(RefSpec::Edge { curve, .. })) => {
                        let origin = curve_key_point(curve, kp)?;
                        Frame::from_z(origin, z, curve_x_candidate(curve))
                    }
                    _ => None,
                }
            }
            SurfaceGeometry::Cylinder { origin, axis, .. }
            | SurfaceGeometry::Cone { origin, axis, .. } => {
                let a = unit(*axis)?;
                let [s, e] = axial_extent.unwrap_or([0.0, 0.0]);
                let t = match kp {
                    KeyPoint::Start => s,
                    KeyPoint::End => e,
                    _ => (s + e) * 0.5,
                };
                Frame::from_z(add(*origin, scale(a, t)), a, None)
            }
            SurfaceGeometry::Sphere { center, .. } => Some(Frame {
                origin: *center,
                ..Frame::WORLD
            }),
            SurfaceGeometry::Torus { center, axis, .. } => Frame::from_z(*center, *axis, None),
            SurfaceGeometry::Nurbs { .. } => None,
        }
    }

    fn tangent_frame(&self, spec: &GeometrySpec) -> Option<Frame> {
        let RefSpec::Face {
            surface,
            reversed,
            axial_extent,
            ..
        } = &spec.entity_one
        else {
            return None;
        };
        let sign = if *reversed { -1.0 } else { 1.0 };
        let (one, two) = (spec.param_one, spec.param_two);
        if spec.stored == JointGeometryType::TangentBRepFaceEdge {
            let Some(RefSpec::Edge { curve, .. }) = &spec.entity_two else {
                return None;
            };
            let p = curve_at(curve, one)?;
            let (_, n) = surface.closest_point(p)?;
            return Frame::from_z(p, scale(n, sign), None);
        }
        match surface {
            SurfaceGeometry::Cylinder {
                origin,
                axis,
                radius,
            }
            | SurfaceGeometry::Cone {
                origin,
                axis,
                radius,
                ..
            } => {
                let a = unit(*axis)?;
                // Angle zero lies along the secondary axis the rule gives the axis.
                let e1 = super::frame::secondary_axis(a, None);
                let e2 = cross(a, e1);
                let [s, e] = axial_extent.unwrap_or([0.0, 0.0]);
                let h = s + (e - s) * two;
                let radial = add(scale(e1, one.cos()), scale(e2, one.sin()));
                let r = match surface {
                    SurfaceGeometry::Cone { half_angle, .. } => radius + h * half_angle.tan(),
                    _ => *radius,
                };
                let p = add(add(*origin, scale(a, h)), scale(radial, r));
                let (_, n) = surface.closest_point(p)?;
                Frame::from_z(p, scale(n, sign), None)
            }
            SurfaceGeometry::Sphere { center, radius } => {
                let d = [one.cos() * two.cos(), one.sin() * two.cos(), two.sin()];
                Frame::from_z(add(*center, scale(d, *radius)), scale(d, sign), None)
            }
            SurfaceGeometry::Torus {
                center,
                axis,
                major_radius,
                minor_radius,
            } => {
                let a = unit(*axis)?;
                let e1 = super::frame::secondary_axis(a, None);
                let e2 = cross(a, e1);
                let radial = add(scale(e1, one.cos()), scale(e2, one.sin()));
                let tube = add(*center, scale(radial, *major_radius));
                let d = add(scale(radial, two.cos()), scale(a, two.sin()));
                Frame::from_z(add(tube, scale(d, *minor_radius)), d, None)
            }
            SurfaceGeometry::Nurbs {
                knots_u, knots_v, ..
            } => {
                let span = |k: &[f64], f: f64| {
                    let (a, b) = (*k.first()?, *k.last()?);
                    Some(a + (b - a) * f)
                };
                let (p, n) = surface.point_at(span(knots_u, one)?, span(knots_v, two)?)?;
                Frame::from_z(p, scale(n, sign), None)
            }
            SurfaceGeometry::Plane(_) => None,
        }
    }

    fn frame(&self, spec: &GeometrySpec) -> Option<Frame> {
        if let (Some(p1), Some(p2)) = (&spec.plane_one, &spec.plane_two) {
            let (a, b) = (self.plane_of(p1)?, self.plane_of(p2)?);
            let mid = mid_plane(&a, &b)?;
            let inner =
                self.entity_frame(&spec.entity_one, spec.entity_two.as_ref(), spec.key_point)?;
            let n = mid.normal();
            let origin = mid.project(inner.origin);
            let strip = |v: [f64; 3]| sub(v, scale(n, dot(v, n)));
            let x = unit(strip(inner.x))
                .or_else(|| unit(strip(inner.z)))
                .unwrap_or_else(|| super::frame::secondary_axis(n, None));
            return Some(Frame {
                origin,
                x,
                y: cross(n, x),
                z: n,
            });
        }
        match spec.stored {
            JointGeometryType::TangentBRepFace | JointGeometryType::TangentBRepFaceEdge => {
                self.tangent_frame(spec)
            }
            JointGeometryType::ByTwoEdgeIntersection => {
                let (RefSpec::Edge { curve: c1, .. }, Some(RefSpec::Edge { curve: c2, .. })) =
                    (&spec.entity_one, &spec.entity_two)
                else {
                    return None;
                };
                let (l1, l2) = (c1.line()?, c2.line()?);
                let p = line_intersection(l1.origin, l1.direction, l2.origin, l2.direction)?;
                Frame::from_z(p, cross(l1.direction, l2.direction), None)
            }
            _ => self.entity_frame(&spec.entity_one, spec.entity_two.as_ref(), spec.key_point),
        }
    }
}

/// The plane halfway between two planes: plane one moved halfway to plane two when they
/// are parallel, otherwise plane one turned about their intersection by half the angle
/// between them. `None` for coplanar planes.
#[must_use]
pub fn mid_plane(a: &PlaneFrame, b: &PlaneFrame) -> Option<PlaneFrame> {
    let (na, nb) = (a.normal(), b.normal());
    let axis = cross(na, nb);
    if norm(axis) <= 1e-9 {
        let d = dot(sub(b.origin, a.origin), na);
        if d.abs() <= 1e-9 {
            return None;
        }
        return Some(a.offset(d * 0.5));
    }
    // Turn plane one about the intersection line by half the angle to plane two.
    let k = unit(axis)?;
    let angle = dot(cross(na, nb), k).atan2(dot(na, nb)) * 0.5;
    let (s, c) = angle.sin_cos();
    let rot = |v: [f64; 3]| {
        add(
            add(scale(v, c), scale(cross(k, v), s)),
            scale(k, dot(k, v) * (1.0 - c)),
        )
    };
    // A point on the intersection line.
    let p = {
        let d1 = dot(na, a.origin);
        let d2 = dot(nb, b.origin);
        let n1n2 = dot(na, nb);
        let det = 1.0 - n1n2 * n1n2;
        let c1 = (d1 - d2 * n1n2) / det;
        let c2 = (d2 - d1 * n1n2) / det;
        add(scale(na, c1), scale(nb, c2))
    };
    let n = rot(na);
    PlaneFrame::from_normal(project_on_line(a.origin, p, k), n)
}

impl Design {
    /// The stored form of a geometry (entities as references).
    ///
    /// # Errors
    /// Code 3 when an entity cannot be referenced.
    pub(crate) fn geometry_spec(&self, g: &JointGeometry) -> DesignResult<GeometrySpec> {
        let opt = |e: &Option<ConstructionEntity>| -> DesignResult<Option<RefSpec>> {
            e.as_ref().map(|x| self.ref_spec(x)).transpose()
        };
        Ok(GeometrySpec {
            stored: g.stored,
            key_point: g.key_point,
            entity_one: self.ref_spec(&g.entity_one)?,
            entity_two: opt(&g.entity_two)?,
            plane_one: opt(&g.plane_one)?,
            plane_two: opt(&g.plane_two)?,
            tangent_face: g.tangent_face,
            param_one: g.param_one,
            param_two: g.param_two,
        })
    }

    /// The geometry a stored form describes, with its entities as the API reports them.
    pub(crate) fn geometry_of_spec(&self, s: &GeometrySpec) -> JointGeometry {
        JointGeometry {
            stored: s.stored,
            key_point: s.key_point,
            entity_one: self.ref_entity(&s.entity_one),
            entity_two: s.entity_two.as_ref().map(|r| self.ref_entity(r)),
            plane_one: s.plane_one.as_ref().map(|r| self.ref_entity(r)),
            plane_two: s.plane_two.as_ref().map(|r| self.ref_entity(r)),
            tangent_face: s.tangent_face,
            param_one: s.param_one,
            param_two: s.param_two,
        }
    }

    /// The frame of a stored geometry in the space of the component that owns its
    /// entities. `None` when the entities cannot be read.
    pub(crate) fn spec_local_frame(&self, s: &GeometrySpec) -> Option<Frame> {
        self.state().spec_local_frame(s)
    }

    /// The placement of a stored geometry's occurrence path in the root context
    /// (identity for native entities).
    pub(crate) fn spec_context_transform(&self, s: &GeometrySpec) -> Option<Transform> {
        let ctx = spec_context(&s.entity_one);
        if ctx.is_empty() {
            return Some(IDENTITY);
        }
        self.state().path_transform(&ctx)
    }

    /// `JointGeometry.origin`, `primaryAxisVector`, `secondaryAxisVector`,
    /// `thirdAxisVector`: the geometry's frame in the root context.
    ///
    /// # Errors
    /// Code 3 when an entity cannot be referenced; code 2 when the frame cannot be
    /// computed from the entities' current geometry.
    pub fn joint_geometry_frame(&self, g: &JointGeometry) -> DesignResult<Frame> {
        api(|| {
            let spec = self.geometry_spec(g)?;
            let local = self
                .spec_local_frame(&spec)
                .ok_or_else(|| DesignError::internal("the joint geometry cannot be computed"))?;
            let t = self
                .spec_context_transform(&spec)
                .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
            Ok(if t == IDENTITY {
                local
            } else {
                local.transformed(&t)
            })
        })
    }
}

/// The placement that takes frame `from` onto frame `to` (`to · from⁻¹`).
#[must_use]
pub fn frame_delta(from: &Frame, to: &Frame) -> Option<Transform> {
    Some(matrix::multiply(
        &to.to_transform(),
        &matrix::inverse(&from.to_transform())?,
    ))
}

impl crate::state::State {
    /// The frame of a stored geometry in the space of the component that owns its
    /// entities. `None` when the entities cannot be read.
    pub(crate) fn spec_local_frame(&self, s: &GeometrySpec) -> Option<Frame> {
        let f = Local { state: self }.frame(s)?;
        f.is_finite().then_some(f)
    }
}
