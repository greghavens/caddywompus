//! Shared test fixtures: the measured base-flange plate in a timeline, and lookups of its
//! faces and edges by position.

use cw_features::Component;
use cw_features::extrude::{ProfileGeometry, ProfileShape};
use cw_math::{Point3, Vector3};

use crate::body::{BodyKey, EdgeRef, FaceKind, FaceRef, SheetBody, VertexRef};
use crate::flanges::{FlangeFeatureInput, FlangeFeatures};
use crate::timeline::Timeline;

/// A timeline holding the measured plate: the base flange of the rectangle (0,0)-(10,6)
/// in the XY plane, 0.25 cm thick on +Z (the fail-safe rule).
pub(crate) fn plate() -> Timeline {
    plate_of(10.0, 6.0)
}

/// A timeline holding a `width` × `depth` plate from the origin, 0.25 cm thick on +Z.
pub(crate) fn plate_of(width: f64, depth: f64) -> Timeline {
    let mut component = Component::new();
    let rect = component.add_profile(ProfileGeometry {
        normal: Vector3::new(0.0, 0.0, 1.0),
        origin: Point3::ORIGIN,
        shape: ProfileShape::Polygon {
            points: vec![
                Point3::new(0.0, 0.0, 0.0),
                Point3::new(width, 0.0, 0.0),
                Point3::new(width, depth, 0.0),
                Point3::new(0.0, depth, 0.0),
            ],
            closed: true,
        },
    });
    let timeline = Timeline::new();
    let mut flanges = FlangeFeatures::with_timeline(&timeline);
    let input = flanges
        .create_base_flange_input(&component, vec![rect])
        .expect("the rectangle is a closed profile");
    flanges
        .add(FlangeFeatureInput::Base(input))
        .expect("the plate builds");
    timeline
}

/// The measured plate with a default edge flange (distance 2, 90°, StartEdge, outer
/// faces) on its far bottom edge: the flange hangs down from y = 6 to z = −1.75.
pub(crate) fn flanged_plate() -> Timeline {
    let timeline = plate();
    let mut flanges = FlangeFeatures::with_timeline(&timeline);
    let edge = far_bottom_edge(&timeline);
    let input =
        flanges.create_edge_flange_input(vec![edge], Some(cw_features::ValueInput::Real(2.0)));
    flanges
        .add(FlangeFeatureInput::Edge(input))
        .expect("the edge flange builds");
    timeline
}

/// The bounds of the first body: [min x, min y, min z, max x, max y, max z].
pub(crate) fn bounds(timeline: &Timeline) -> [f64; 6] {
    let bb = body(timeline).bounding_box();
    [bb.min.x, bb.min.y, bb.min.z, bb.max.x, bb.max.y, bb.max.z]
}

/// Asserts the first body's bounds within 1e-9.
pub(crate) fn assert_bounds(timeline: &Timeline, expected: [f64; 6]) {
    let got = bounds(timeline);
    for (g, e) in got.iter().zip(expected) {
        assert!(
            (g - e).abs() < 1e-9,
            "bounds {got:?}, expected {expected:?}"
        );
    }
}

/// The only (or first) body of `timeline`.
pub(crate) fn body(timeline: &Timeline) -> SheetBody {
    timeline
        .bodies()
        .into_iter()
        .next()
        .expect("the timeline has a body")
}

/// The edge of the first body joining `a` and `b`.
pub(crate) fn edge(timeline: &Timeline, a: [f64; 3], b: [f64; 3]) -> EdgeRef {
    body(timeline)
        .find_edge(Point3::new(a[0], a[1], a[2]), Point3::new(b[0], b[1], b[2]))
        .unwrap_or_else(|| panic!("no edge from {a:?} to {b:?}"))
}

/// The plate's bottom edge along y = 6 (on the reference side, z = 0).
pub(crate) fn far_bottom_edge(timeline: &Timeline) -> EdgeRef {
    edge(timeline, [0.0, 6.0, 0.0], [10.0, 6.0, 0.0])
}

/// The first planar face of the first body of the given kind with the largest area.
pub(crate) fn largest(timeline: &Timeline, kind: FaceKind) -> FaceRef {
    let body = body(timeline);
    body.faces()
        .into_iter()
        .filter(|&f| body.face_kind(f) == Some(kind))
        .fold(None::<(FaceRef, f64)>, |best, f| {
            let area = body.face_area(f).unwrap_or(0.0);
            match best {
                Some((_, a)) if a >= area - 1e-9 => best,
                _ => Some((f, area)),
            }
        })
        .map(|(f, _)| f)
        .expect("the body has such a face")
}

/// The top face of the plate (z = 0.25).
pub(crate) fn top_face(timeline: &Timeline) -> FaceRef {
    largest(timeline, FaceKind::Opposite)
}

/// The faces of the first body of the given kind.
pub(crate) fn faces_of(timeline: &Timeline, kind: FaceKind) -> Vec<FaceRef> {
    let body = body(timeline);
    body.faces()
        .into_iter()
        .filter(|&f| body.face_kind(f) == Some(kind))
        .collect()
}

/// The vertex of the first body at `p`.
pub(crate) fn vertex(timeline: &Timeline, p: [f64; 3]) -> VertexRef {
    let body = body(timeline);
    body.vertices()
        .into_iter()
        .find(|&v| {
            body.vertex_point(v).is_some_and(|q| {
                (q.x - p[0]).abs() < 1e-9 && (q.y - p[1]).abs() < 1e-9 && (q.z - p[2]).abs() < 1e-9
            })
        })
        .unwrap_or_else(|| panic!("no vertex at {p:?}"))
}

/// The vertex at `p` on whichever body of `timeline` has it.
pub(crate) fn vertex_anywhere(timeline: &Timeline, p: [f64; 3]) -> VertexRef {
    timeline
        .bodies()
        .iter()
        .find_map(|body| {
            body.vertices().into_iter().find(|&v| {
                body.vertex_point(v).is_some_and(|q| {
                    (q.x - p[0]).abs() < 1e-9
                        && (q.y - p[1]).abs() < 1e-9
                        && (q.z - p[2]).abs() < 1e-9
                })
            })
        })
        .unwrap_or_else(|| panic!("no vertex at {p:?}"))
}

/// A body key no design uses: references on it never resolve, which is what the tests of
/// input members that do not reach compute need.
const NO_BODY: BodyKey = BodyKey {
    design: 0,
    index: 0,
};

/// An edge reference that resolves to no body.
pub(crate) fn loose_edge(n: u32) -> EdgeRef {
    EdgeRef {
        body: NO_BODY,
        edge: cw_topology::EdgeId::new(n),
    }
}

/// A face reference that resolves to no body.
pub(crate) fn loose_face(n: u32) -> FaceRef {
    FaceRef {
        body: NO_BODY,
        face: cw_topology::FaceId::new(n),
    }
}

/// A vertex reference that resolves to no body.
pub(crate) fn loose_vertex(n: u32) -> VertexRef {
    VertexRef {
        body: NO_BODY,
        vertex: cw_topology::VertexId::new(n),
    }
}

/// A straight outline edge on the reference side of the first body.
pub(crate) fn straight_outline_edge(timeline: &Timeline) -> EdgeRef {
    let body = body(timeline);
    body.edges()
        .into_iter()
        .find(|&e| {
            body.edge_kind(e) == Some(crate::body::EdgeKind::ReferenceOutline)
                && matches!(body.edge_curve(e), Some(cw_geom::Curve3D::Line(_)))
        })
        .expect("the body has a straight outline edge")
}

/// Adds a base flange of the closed polygon `points` (in a plane with `normal`) to
/// `timeline`, 0.25 cm thick on the normal's side.
pub(crate) fn add_plate(timeline: &Timeline, points: &[[f64; 3]], normal: [f64; 3]) {
    let mut component = Component::new();
    let profile = component.add_profile(ProfileGeometry {
        normal: Vector3::new(normal[0], normal[1], normal[2]),
        origin: Point3::new(points[0][0], points[0][1], points[0][2]),
        shape: ProfileShape::Polygon {
            points: points
                .iter()
                .map(|p| Point3::new(p[0], p[1], p[2]))
                .collect(),
            closed: true,
        },
    });
    let mut flanges = FlangeFeatures::with_timeline(timeline);
    let input = flanges
        .create_base_flange_input(&component, vec![profile])
        .expect("a closed profile");
    flanges
        .add(FlangeFeatureInput::Base(input))
        .expect("the plate builds");
}

/// The edge joining `a` and `b` on whichever body of `timeline` has it.
pub(crate) fn edge_anywhere(timeline: &Timeline, a: [f64; 3], b: [f64; 3]) -> EdgeRef {
    timeline
        .bodies()
        .iter()
        .find_map(|body| {
            body.find_edge(Point3::new(a[0], a[1], a[2]), Point3::new(b[0], b[1], b[2]))
        })
        .unwrap_or_else(|| panic!("no edge from {a:?} to {b:?}"))
}

/// Two plates to join, shifted `dx` along x: the 10 × 6 plate on z = 0 and a 10 × 4 plate
/// standing in the plane y = 7 from z = 1 to 5 (thickness toward +y). Returns the first
/// plate's far bottom edge and the second plate's lower edge.
pub(crate) fn join_pair(timeline: &Timeline, dx: f64) -> (EdgeRef, EdgeRef) {
    add_plate(
        timeline,
        &[
            [dx, 0.0, 0.0],
            [dx + 10.0, 0.0, 0.0],
            [dx + 10.0, 6.0, 0.0],
            [dx, 6.0, 0.0],
        ],
        [0.0, 0.0, 1.0],
    );
    add_plate(
        timeline,
        &[
            [dx, 7.0, 1.0],
            [dx + 10.0, 7.0, 1.0],
            [dx + 10.0, 7.0, 5.0],
            [dx, 7.0, 5.0],
        ],
        [0.0, 1.0, 0.0],
    );
    (
        edge_anywhere(timeline, [dx, 6.0, 0.0], [dx + 10.0, 6.0, 0.0]),
        edge_anywhere(timeline, [dx, 7.0, 1.0], [dx + 10.0, 7.0, 1.0]),
    )
}

/// The value a parameter holds (cm, rad or unitless) as a real, rounded to 12 decimals so
/// a value read back from its millimetre text compares with the real it was made from.
pub(crate) fn held(
    parameter: Option<crate::parameters::SheetMetalParameter>,
) -> Option<cw_features::ValueInput> {
    let value = parameter?.value()?;
    Some(cw_features::ValueInput::Real((value * 1e12).round() / 1e12))
}
