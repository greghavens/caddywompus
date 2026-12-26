//! The handles of construction entities and the entities a construction input can refer
//! to.
//!
//! The design layer keeps no B-Rep or sketch topology of its own: a face, edge, vertex,
//! sketch entity, profile or sketch reference carries the geometry the owning layer reports
//! for it, together with the body or sketch that produced it. A parametric construction
//! keeps that geometry as its data reference and depends on the producing timeline entry,
//! so deleting the producer leaves the construction without its input. References to
//! other construction entities are live: every recompute reads their current geometry.
//!
//! Geometry is given in the space of the component that owns the referenced object. A
//! reference seen through an occurrence path (a proxy) carries that path, and the design
//! maps its geometry through the path's placement.

use serde::{Deserialize, Serialize};

use super::geometry::{AxisLine, CurveGeometry, PlaneFrame, SurfaceGeometry};
use crate::types::{BodyKey, EntryKey, OccurrencePath};

/// Which kind of construction entity a handle names.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum ConstructionKind {
    /// A construction plane.
    Plane,
    /// A construction axis.
    Axis,
    /// A construction point.
    Point,
}

/// The origin construction entities every component has.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum OriginItem {
    /// The XY plane.
    XyPlane,
    /// The XZ plane.
    XzPlane,
    /// The YZ plane.
    YzPlane,
    /// The X axis.
    XAxis,
    /// The Y axis.
    YAxis,
    /// The Z axis.
    ZAxis,
    /// The origin point.
    Point,
}

impl OriginItem {
    /// The three origin axes in collection order.
    pub const AXES: [Self; 3] = [Self::XAxis, Self::YAxis, Self::ZAxis];
    /// The three origin planes.
    pub const PLANES: [Self; 3] = [Self::XyPlane, Self::XzPlane, Self::YzPlane];

    /// The kind of the item.
    #[must_use]
    pub const fn kind(self) -> ConstructionKind {
        match self {
            Self::XyPlane | Self::XzPlane | Self::YzPlane => ConstructionKind::Plane,
            Self::XAxis | Self::YAxis | Self::ZAxis => ConstructionKind::Axis,
            Self::Point => ConstructionKind::Point,
        }
    }

    /// The item's name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::XyPlane => "XY",
            Self::XzPlane => "XZ",
            Self::YzPlane => "YZ",
            Self::XAxis => "X",
            Self::YAxis => "Y",
            Self::ZAxis => "Z",
            Self::Point => "Origin",
        }
    }
}

/// What a construction handle points at, by design-local indices.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
pub enum Target {
    /// An origin item of a component.
    Origin(u64, OriginItem),
    /// A user construction entity.
    User(u64),
}

/// A construction plane, axis or point, natively or seen through an occurrence path.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ConstructionKey {
    pub(crate) design: u64,
    pub(crate) kind: ConstructionKind,
    pub(crate) target: Target,
    pub(crate) context: Vec<u64>,
}

impl ConstructionKey {
    /// The kind.
    #[must_use]
    pub const fn kind(&self) -> ConstructionKind {
        self.kind
    }

    /// The origin item this handle names, if it names one.
    #[must_use]
    pub const fn origin_item(&self) -> Option<OriginItem> {
        match self.target {
            Target::Origin(_, item) => Some(item),
            Target::User(_) => None,
        }
    }

    /// The design-local index of a user entity (its timeline entry in a parametric
    /// design).
    #[must_use]
    pub const fn index(&self) -> Option<u64> {
        match self.target {
            Target::User(i) => Some(i),
            Target::Origin(..) => None,
        }
    }

    /// The handle as a timeline-entry handle (user entities only), for browser groups and
    /// timeline queries.
    #[must_use]
    pub fn entry(&self) -> Option<EntryKey> {
        self.index().map(|index| EntryKey {
            design: self.design,
            index,
        })
    }

    /// Whether the handle is a proxy (seen through an occurrence).
    #[must_use]
    pub fn is_proxy(&self) -> bool {
        !self.context.is_empty()
    }

    /// `assemblyContext`: the occurrence path a proxy is seen through.
    #[must_use]
    pub fn assembly_context(&self) -> Option<OccurrencePath> {
        self.is_proxy().then(|| OccurrencePath {
            design: self.design,
            path: self.context.clone(),
        })
    }

    /// `nativeObject`: the native entity of a proxy, `None` for a native handle.
    #[must_use]
    pub fn native_object(&self) -> Option<Self> {
        self.is_proxy().then(|| Self {
            context: Vec::new(),
            ..self.clone()
        })
    }
}

/// A user coordinate system, natively or seen through an occurrence path.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct UcsKey {
    pub(crate) design: u64,
    pub(crate) index: u64,
    pub(crate) context: Vec<u64>,
}

impl UcsKey {
    /// The design-local index (the timeline entry in a parametric design).
    #[must_use]
    pub const fn index(&self) -> u64 {
        self.index
    }

    /// `assemblyContext`.
    #[must_use]
    pub fn assembly_context(&self) -> Option<OccurrencePath> {
        (!self.context.is_empty()).then(|| OccurrencePath {
            design: self.design,
            path: self.context.clone(),
        })
    }

    /// `nativeObject`.
    #[must_use]
    pub fn native_object(&self) -> Option<Self> {
        (!self.context.is_empty()).then(|| Self {
            context: Vec::new(),
            ..self.clone()
        })
    }
}

/// A B-Rep face as the owning layer reports it.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceRef {
    /// The body that holds the face (`None` for a transient body).
    pub body: Option<BodyKey>,
    /// The face's id within its body.
    pub id: u32,
    /// The underlying surface.
    pub surface: SurfaceGeometry,
    /// Whether the face normal runs against the surface's natural normal.
    pub reversed: bool,
    /// A point on the face (`pointOnFace`).
    pub point_on_face: [f64; 3],
    /// The area centroid of the face.
    pub centroid: [f64; 3],
    /// The start and end of a cylindrical or conical face along its surface axis
    /// (axis parameters from the axis origin), when the owning layer reports them.
    pub axial_extent: Option<[f64; 2]>,
    /// The ids of the face's edges.
    pub edge_ids: Vec<u32>,
    /// The edge curves bounding the face, in any order, when the owning layer reports
    /// them (empty otherwise); area properties of a planar face are measured from them.
    pub boundary: Vec<CurveGeometry>,
    /// The occurrence path the face is seen through (empty for a native face).
    pub context: Vec<u64>,
}

/// A B-Rep edge as the owning layer reports it.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeRef {
    /// The body that holds the edge (`None` for a transient body).
    pub body: Option<BodyKey>,
    /// The edge's id within its body.
    pub id: u32,
    /// The edge curve, oriented from the start vertex to the end vertex.
    pub curve: CurveGeometry,
    /// The occurrence path the edge is seen through.
    pub context: Vec<u64>,
}

/// A B-Rep vertex.
#[derive(Clone, Debug, PartialEq)]
pub struct VertexRef {
    /// The body that holds the vertex.
    pub body: Option<BodyKey>,
    /// The vertex's id within its body.
    pub id: u32,
    /// The position.
    pub point: [f64; 3],
    /// The occurrence path the vertex is seen through.
    pub context: Vec<u64>,
}

/// A sketch point, in the space of the sketch's component.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchPointRef {
    /// The sketch.
    pub sketch: EntryKey,
    /// The point's id within the sketch.
    pub id: u32,
    /// The position.
    pub point: [f64; 3],
}

/// A sketch curve (a sketch line is a sketch curve with straight geometry).
#[derive(Clone, Debug, PartialEq)]
pub struct SketchCurveRef {
    /// The sketch.
    pub sketch: EntryKey,
    /// The curve's id within the sketch.
    pub id: u32,
    /// The curve geometry.
    pub curve: CurveGeometry,
}

/// A sketch profile.
#[derive(Clone, Debug, PartialEq)]
pub struct ProfileRef {
    /// The sketch.
    pub sketch: EntryKey,
    /// The profile's index within the sketch.
    pub id: u32,
    /// The plane of the profile.
    pub plane: PlaneFrame,
    /// The area centroid.
    pub centroid: [f64; 3],
    /// A point inside the profile.
    pub point_on_profile: [f64; 3],
    /// The sketch curves bounding the profile.
    pub curves: Vec<SketchCurveRef>,
}

/// A sketch, with the plane it lies in and its profiles.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchRef {
    /// The sketch.
    pub sketch: EntryKey,
    /// The sketch plane.
    pub plane: PlaneFrame,
    /// Its profiles.
    pub profiles: Vec<ProfileRef>,
}

/// One member of a path.
#[derive(Clone, Debug, PartialEq)]
pub enum PathMember {
    /// An edge.
    Edge(EdgeRef),
    /// A sketch curve.
    SketchCurve(SketchCurveRef),
}

impl PathMember {
    /// The member's curve.
    #[must_use]
    pub fn curve(&self) -> &CurveGeometry {
        match self {
            Self::Edge(e) => &e.curve,
            Self::SketchCurve(c) => &c.curve,
        }
    }
}

/// Anything a construction input, a snap point or a UCS geometry can be given (the
/// `core::Base` arguments of the API).
#[derive(Clone, Debug, PartialEq)]
pub enum ConstructionEntity {
    /// A transient plane (`core::Plane`).
    Plane(PlaneFrame),
    /// A transient point (`core::Point3D`).
    Point([f64; 3]),
    /// A transient unbounded line (`core::InfiniteLine3D`).
    Line(AxisLine),
    /// A construction plane, axis or point.
    Construction(ConstructionKey),
    /// A B-Rep face.
    Face(FaceRef),
    /// A B-Rep edge.
    Edge(EdgeRef),
    /// A B-Rep vertex.
    Vertex(VertexRef),
    /// A sketch point.
    SketchPoint(SketchPointRef),
    /// A sketch curve.
    SketchCurve(SketchCurveRef),
    /// A sketch profile.
    Profile(ProfileRef),
    /// A sketch.
    Sketch(SketchRef),
    /// A path of edges or sketch curves.
    Path(Vec<PathMember>),
    /// Any other API object, by its class name (only ever rejected).
    Other(String),
}

impl ConstructionEntity {
    /// The class name the API reports for the entity.
    #[must_use]
    pub fn class_name(&self) -> String {
        match self {
            Self::Plane(_) => "cw::core::Plane".to_owned(),
            Self::Point(_) => "cw::core::Point3D".to_owned(),
            Self::Line(_) => "cw::core::InfiniteLine3D".to_owned(),
            Self::Construction(k) => match k.kind {
                ConstructionKind::Plane => "cw::fusion::ConstructionPlane".to_owned(),
                ConstructionKind::Axis => "cw::fusion::ConstructionAxis".to_owned(),
                ConstructionKind::Point => "cw::fusion::ConstructionPoint".to_owned(),
            },
            Self::Face(_) => "cw::fusion::BRepFace".to_owned(),
            Self::Edge(_) => "cw::fusion::BRepEdge".to_owned(),
            Self::Vertex(_) => "cw::fusion::BRepVertex".to_owned(),
            Self::SketchPoint(_) => "cw::fusion::SketchPoint".to_owned(),
            Self::SketchCurve(c) => match c.curve {
                CurveGeometry::Line { .. } => "cw::fusion::SketchLine".to_owned(),
                CurveGeometry::Arc { .. } => "cw::fusion::SketchArc".to_owned(),
                CurveGeometry::Circle { .. } => "cw::fusion::SketchCircle".to_owned(),
                CurveGeometry::Ellipse { .. } => "cw::fusion::SketchEllipse".to_owned(),
                CurveGeometry::Nurbs { .. } => "cw::fusion::SketchFittedSpline".to_owned(),
            },
            Self::Profile(_) => "cw::fusion::Profile".to_owned(),
            Self::Sketch(_) => "cw::fusion::Sketch".to_owned(),
            Self::Path(_) => "cw::fusion::Path".to_owned(),
            Self::Other(name) => name.clone(),
        }
    }

    /// Whether the entity is a construction entity of this kind.
    #[must_use]
    pub fn is_construction(&self, kind: ConstructionKind) -> bool {
        matches!(self, Self::Construction(k) if k.kind == kind)
    }
}

/// `ConstructionSnapPointTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum SnapPointType {
    /// Any supported host; the point is stored as given.
    Default = 0,
    /// The midpoint of an edge.
    EdgeMid = 1,
    /// The centre of a circular or elliptical edge.
    ArcCenter = 2,
    /// The centre of a face.
    FaceCenter = 3,
    /// The start of an edge.
    EdgeStart = 4,
    /// The end of an edge.
    EdgeEnd = 5,
    /// A point on a cylindrical or conical face.
    TangentOnCylinderOrCone = 6,
    /// A point on a spherical face.
    TangentOnSphere = 7,
    /// A point on a toroidal face.
    TangentOnTorus = 8,
    /// A point on a spline face.
    TangentOnSpline = 9,
}

impl SnapPointType {
    /// The type of an API value.
    #[must_use]
    pub const fn from_api(value: i32) -> Option<Self> {
        Some(match value {
            0 => Self::Default,
            1 => Self::EdgeMid,
            2 => Self::ArcCenter,
            3 => Self::FaceCenter,
            4 => Self::EdgeStart,
            5 => Self::EdgeEnd,
            6 => Self::TangentOnCylinderOrCone,
            7 => Self::TangentOnSphere,
            8 => Self::TangentOnTorus,
            9 => Self::TangentOnSpline,
            _ => return None,
        })
    }

    /// The API value.
    #[must_use]
    pub const fn api_value(self) -> i32 {
        self as i32
    }

    /// Whether the type snaps onto a face surface and needs an explicit point.
    #[must_use]
    pub const fn is_tangent(self) -> bool {
        matches!(
            self,
            Self::TangentOnCylinderOrCone
                | Self::TangentOnSphere
                | Self::TangentOnTorus
                | Self::TangentOnSpline
        )
    }
}

/// `PathDistanceTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum PathDistanceType {
    /// A fraction of the path length in [0, 1].
    Proportional = 0,
    /// A length along the path.
    Physical = 1,
}

impl PathDistanceType {
    /// The type of an API value.
    #[must_use]
    pub const fn from_api(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Proportional),
            1 => Some(Self::Physical),
            _ => None,
        }
    }
}
