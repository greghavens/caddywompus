//! Evaluation of construction definitions: the geometric rule of every definition, for the
//! parametric recompute and for the one-time evaluation of an entity without history.
//!
//! The inputs are resolved first ([`Geo`]): construction references to their current
//! geometry, B-Rep and sketch references to the geometry they carry, each mapped into the
//! space of the component that owns the new entity. The rules then work on plain
//! geometry. A failure names the message key the reference application reports in the
//! same situation.

use super::definition::{AngleFrame, AxisDef, PlaneDef, PointDef};
use super::entity::PathDistanceType;
use super::geometry::{
    self, AxisLine, CurveGeometry, PlaneFrame, RuleFailure, SurfaceGeometry, SurfaceKind, p3, pa,
    unit, v3, va,
};
use super::messages::{self as m, KeyedMessage};

/// Whether an evaluation is the parametric recompute or the non-parametric request.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Mode {
    /// The recompute of a timeline feature.
    Parametric,
    /// The request of a direct design or a base or form feature.
    Direct,
}

/// A resolved input, in the space of the component that owns the new entity.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Geo {
    /// A plane: a transient plane or a construction plane.
    Plane(PlaneFrame),
    /// An unbounded line: a transient line or a construction axis.
    Axis(AxisLine),
    /// A point: a transient point, a construction point, a vertex or a sketch point.
    Point([f64; 3]),
    /// A face.
    Face {
        /// The surface.
        surface: SurfaceGeometry,
        /// Whether the face normal is reversed.
        reversed: bool,
        /// A point on the face.
        point_on_face: [f64; 3],
        /// The centroid.
        centroid: [f64; 3],
    },
    /// A curve: an edge or a sketch curve.
    Curve(CurveGeometry),
    /// A profile.
    Profile {
        /// The plane.
        plane: PlaneFrame,
        /// A point inside.
        point: [f64; 3],
    },
    /// A sketch.
    Sketch {
        /// The sketch plane.
        plane: PlaneFrame,
        /// The inside points of its profiles.
        profile_points: Vec<[f64; 3]>,
    },
    /// A path.
    Path(Vec<CurveGeometry>),
}

impl Geo {
    /// The plane of a planar input: a plane, a planar face (normal flipped when the face
    /// is reversed), a profile or a sketch.
    pub(crate) fn plane(&self) -> Option<PlaneFrame> {
        match self {
            Self::Plane(p) | Self::Profile { plane: p, .. } | Self::Sketch { plane: p, .. } => {
                Some(*p)
            }
            Self::Face {
                surface, reversed, ..
            } => {
                let p = surface.plane()?;
                Some(if *reversed { flip(&p) } else { p })
            }
            _ => None,
        }
    }

    /// The line of a linear input: an axis, or a straight curve (through its start, along
    /// start → end).
    pub(crate) fn line(&self) -> Option<AxisLine> {
        match self {
            Self::Axis(a) => Some(*a),
            Self::Curve(c) => c.line(),
            _ => None,
        }
    }

    /// The midpoint of a linear input's extent: the segment midpoint of a straight curve,
    /// the point of an unbounded axis.
    pub(crate) fn line_midpoint(&self) -> Option<[f64; 3]> {
        match self {
            Self::Axis(a) => Some(a.origin),
            Self::Curve(CurveGeometry::Line { start, end }) => {
                Some(pa(p3(*start) + (p3(*end) - p3(*start)) * 0.5))
            }
            _ => None,
        }
    }

    /// The position of a point input.
    pub(crate) fn point(&self) -> Option<[f64; 3]> {
        match self {
            Self::Point(p) => Some(*p),
            _ => None,
        }
    }

    /// The nearest face point to `p` and the face normal there.
    pub(crate) fn face_point(&self, p: [f64; 3]) -> Option<([f64; 3], [f64; 3])> {
        match self {
            Self::Face {
                surface, reversed, ..
            } => {
                let (q, n) = surface.closest_point(p)?;
                Some((q, if *reversed { va(-v3(n)) } else { n }))
            }
            Self::Plane(f) => Some((f.project(p), f.normal())),
            _ => None,
        }
    }

    /// The surface kind of a face input.
    pub(crate) fn surface_kind(&self) -> Option<SurfaceKind> {
        match self {
            Self::Face { surface, .. } => Some(surface.kind()),
            _ => None,
        }
    }
}

/// The plane with its normal reversed (V negated).
pub(crate) fn flip(p: &PlaneFrame) -> PlaneFrame {
    PlaneFrame {
        v_direction: va(-p.v()),
        ..*p
    }
}

/// The result of an evaluation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Shape {
    /// A plane.
    Plane(PlaneFrame),
    /// An axis.
    Axis(AxisLine),
    /// A point.
    Point([f64; 3]),
}

/// A failed evaluation: the message key, and whether the failure is an error (otherwise
/// a warning).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Failure {
    /// The message.
    pub message: KeyedMessage,
}

impl From<KeyedMessage> for Failure {
    fn from(message: KeyedMessage) -> Self {
        Self { message }
    }
}

type Outcome = Result<Shape, Failure>;

fn fail<T>(message: KeyedMessage) -> Result<T, Failure> {
    Err(Failure { message })
}

/// Evaluates a plane definition. `values` are the definition's value slots in order, in
/// internal units; `refs` its resolved references in argument order.
pub(crate) fn plane(def: &PlaneDef, refs: &[Geo], values: &[f64], mode: Mode) -> Outcome {
    let get = |i: usize| refs.get(i);
    let val = |i: usize| values.get(i).copied().unwrap_or(0.0);
    let shape = match def {
        PlaneDef::ByPlane(f) => *f,
        PlaneDef::Offset { .. } => {
            let base = get(0).and_then(Geo::plane);
            let Some(base) = base else {
                return fail(m::OFFSET_PLANE_FAILED);
            };
            base.offset(val(0))
        }
        PlaneDef::AtAngle { planar, frame, .. } => {
            let (Some(first), reference) = (get(0), planar.as_ref().and(get(1))) else {
                return fail(m::NON_LINEAR_GEOMETRY);
            };
            let (Some(line), Some(origin)) = (first.line(), first.line_midpoint()) else {
                return fail(m::NON_LINEAR_GEOMETRY);
            };
            angle_plane(&line, origin, reference, frame.as_ref(), val(0))?
        }
        PlaneDef::AtAngleOnCurvedFace { planar, frame, .. } => {
            let Some(Geo::Face {
                surface, centroid, ..
            }) = get(0)
            else {
                return fail(m::NON_LINEAR_GEOMETRY);
            };
            let Some(axis) = surface.axis() else {
                return fail(m::NON_LINEAR_GEOMETRY);
            };
            let reference = planar.as_ref().and(get(1));
            // The recompute centres the plane on the face's extent along the axis; the
            // direct request puts it at the axis's base point.
            let origin = match mode {
                Mode::Parametric => axis.project(*centroid),
                Mode::Direct => axis.origin,
            };
            angle_plane(&axis, origin, reference, frame.as_ref(), val(0))?
        }
        PlaneDef::Tangent { planar, .. } => {
            let reference = planar.as_ref().and(get(1));
            tangent_plane(get(0), reference, val(0))?
        }
        PlaneDef::Midplane { .. } => {
            let (Some(a), Some(b)) = (get(0).and_then(Geo::plane), get(1).and_then(Geo::plane))
            else {
                return fail(m::MID_PLANE_MATCH_FAILED);
            };
            if mode == Mode::Direct && a.is_coplanar_to(&b) {
                return fail(m::MID_PLANE_COPLANAR);
            }
            geometry::mid_plane(&a, &b)
        }
        PlaneDef::TwoEdges { .. } => {
            let (Some(a), Some(b)) = (get(0).and_then(Geo::line), get(1).and_then(Geo::line))
            else {
                return fail(m::TWO_LINES_FAILED);
            };
            match geometry::two_line_plane(&a, &b) {
                Ok(f) => f,
                Err(RuleFailure::CollinearLines) if mode == Mode::Direct => {
                    return fail(m::TWO_LINES_COLLINEAR);
                }
                Err(_) => return fail(m::TWO_LINES_NOT_COPLANAR),
            }
        }
        PlaneDef::ThreePoints { .. } => {
            let pts: Option<Vec<[f64; 3]>> = (0..3).map(|i| get(i).and_then(Geo::point)).collect();
            let Some(pts) = pts else {
                return fail(m::POINT_MISSING);
            };
            match mode {
                Mode::Parametric => geometry::three_point_plane_parametric(pts[0], pts[1], pts[2])
                    .or_else(|_| fail(m::INVALID_PLANE_NORMAL))?,
                Mode::Direct => match geometry::three_point_plane_direct(pts[0], pts[1], pts[2]) {
                    Ok(f) => f,
                    Err(RuleFailure::EqualPoints) => return fail(m::THREE_POINTS_EQUAL),
                    Err(_) => return fail(m::THREE_POINTS_COLLINEAR),
                },
            }
        }
        PlaneDef::TangentAtPoint { .. } => {
            let (Some(face), Some(p)) = (get(0), get(1).and_then(Geo::point)) else {
                return fail(m::LOCATION_AND_VECTOR_FAILED);
            };
            let Some((q, n)) = face.face_point(p) else {
                return fail(m::FACE_POINT_PROJECT);
            };
            let Some(f) = PlaneFrame::from_normal(q, n) else {
                return fail(m::FACE_POINT_NORMAL);
            };
            f
        }
        PlaneDef::Path {
            path,
            distance_type,
            to_object,
            ..
        } => {
            let n = path.len();
            let curves: Vec<CurveGeometry> = refs
                .iter()
                .take(n)
                .filter_map(|g| match g {
                    Geo::Curve(c) => Some(vec![c.clone()]),
                    Geo::Path(cs) => Some(cs.clone()),
                    _ => None,
                })
                .flatten()
                .collect();
            let target = to_object.as_ref().and(refs.get(n)).and_then(Geo::point);
            let offset = values.get(1).copied();
            path_plane(&curves, *distance_type, val(0), target, offset)?
        }
        PlaneDef::OffsetThroughPoint { .. } => {
            let (Some(base), Some(p)) = (get(0).and_then(Geo::plane), get(1).and_then(Geo::point))
            else {
                return fail(m::OFFSET_PLANE_FAILED);
            };
            base.offset(base.signed_distance(p))
        }
        PlaneDef::Perpendicular {
            distance,
            reference,
            use_u,
            ..
        } => {
            let reference = reference.as_ref().and(get(1));
            let d = if distance.is_some() { val(0) } else { 0.0 };
            perpendicular(get(0), reference, d, *use_u)?
        }
    };
    if !shape.is_finite() {
        return fail(m::MATRIX_COMPUTE_FAILED);
    }
    Ok(Shape::Plane(shape))
}

/// The plane through a line at an angle to a reference: the reference plane's normal, the
/// normal of the plane through the line and a reference line or point, or with no
/// reference the default plane of the line, turned about the line direction.
fn angle_plane(
    line: &AxisLine,
    origin: [f64; 3],
    reference: Option<&Geo>,
    frame: Option<&AngleFrame>,
    angle: f64,
) -> Result<PlaneFrame, Failure> {
    let d = line.d();
    let normal = match reference {
        None => match frame {
            Some(f) => carried_normal(f, d),
            None => default_angle_normal(d),
        },
        Some(r) => {
            if let Some(p) = r.plane() {
                p.n()
            } else if let Some(l) = r.line() {
                d.cross(l.d())
            } else if let Some(p) = r.point() {
                d.cross(p3(p) - line.o())
            } else {
                return fail(m::LINE_ANGLE_FAILED);
            }
        }
    };
    geometry::plane_at_angle(line, origin, va(normal), angle)
        .map_or_else(|| fail(m::LINE_ANGLE_FAILED), Ok)
}

/// The zero-angle normal of an angle plane without a reference: world Z when the line is
/// perpendicular to it, otherwise the world axis most perpendicular to the line (ties in
/// the order Y, X, Z) made perpendicular to the line.
pub(crate) fn default_angle_normal(d: cw_math::Vector3) -> cw_math::Vector3 {
    let z = cw_math::Vector3::new(0.0, 0.0, 1.0);
    if geometry::perpendicular(d, z, geometry::VECTOR_TOLERANCE) {
        return z;
    }
    let candidates = [
        cw_math::Vector3::new(0.0, 1.0, 0.0),
        cw_math::Vector3::new(1.0, 0.0, 0.0),
        z,
    ];
    let dir = unit(d).unwrap_or(d);
    let mut best = candidates[0];
    let mut best_dot = f64::INFINITY;
    for c in candidates {
        let dot = c.dot(dir).abs();
        if dot < best_dot - geometry::VECTOR_TOLERANCE {
            best = c;
            best_dot = dot;
        }
    }
    let perp = best - dir * best.dot(dir);
    unit(perp).unwrap_or(best)
}

/// The stored zero-angle normal carried along with the line: turned by the rotation that
/// takes the stored line direction to the current one.
fn carried_normal(f: &AngleFrame, d: cw_math::Vector3) -> cw_math::Vector3 {
    let (Some(from), Some(to)) = (unit(v3(f.direction)), unit(d)) else {
        return default_angle_normal(d);
    };
    let n = v3(f.normal);
    let axis = from.cross(to);
    let Some(k) = unit(axis) else {
        // Parallel or anti-parallel: the normal stays (it is perpendicular to both).
        return n;
    };
    let angle = from.dot(to).clamp(-1.0, 1.0).acos();
    geometry::rotate(n, k, angle)
}

/// The plane tangent to a cylindrical or conical face, turned about the face axis by the
/// angle from the reference (the face's own frame with no reference).
fn tangent_plane(face: Option<&Geo>, reference: Option<&Geo>, angle: f64) -> Result<PlaneFrame, Failure> {
    let Some(Geo::Face {
        surface,
        reversed,
        point_on_face,
        ..
    }) = face
    else {
        return fail(m::TANGENT_PLANE_FAILED);
    };
    let Some(axis) = surface.axis() else {
        return fail(m::TANGENT_PLANE_FAILED);
    };
    let a = axis.d();
    // The azimuth the angle is measured from: the reference normal made perpendicular to
    // the axis, or the face's own point.
    let start = match reference.and_then(Geo::plane) {
        Some(p) => {
            let n = p.n();
            let perp = n - a * n.dot(a);
            unit(perp).map_or_else(|| radial(&axis, *point_on_face), Some)
        }
        None => radial(&axis, *point_on_face),
    };
    let Some(start) = start else {
        return fail(m::TANGENT_PLANE_FAILED);
    };
    let dir = geometry::rotate(start, a, angle);
    let mut r = dir;
    if *reversed {
        r = -r;
    }
    let f = match surface {
        SurfaceGeometry::Cylinder { radius, .. } => {
            let q = axis.o() + dir * *radius;
            geometry::tangent_plane_cylinder(&axis, pa(q), va(r))
        }
        SurfaceGeometry::Cone {
            radius, half_angle, ..
        } => geometry::tangent_plane_cone(&axis, *radius, *half_angle, va(r)),
        _ => None,
    };
    f.map_or_else(|| fail(m::TANGENT_PLANE_FAILED), Ok)
}

/// The unit radial direction from an axis to a point.
fn radial(axis: &AxisLine, p: [f64; 3]) -> Option<cw_math::Vector3> {
    let w = p3(p) - axis.o();
    unit(w - axis.d() * w.dot(axis.d()))
}

/// The plane normal to a path at a distance (or at a projected object shifted by an
/// offset), lined up with the plane the path lies in.
fn path_plane(
    curves: &[CurveGeometry],
    distance_type: PathDistanceType,
    distance: f64,
    target: Option<[f64; 3]>,
    offset: Option<f64>,
) -> Result<PlaneFrame, Failure> {
    let chain = geometry::arrange_chain(curves.to_vec());
    let Some(evaluable) = geometry::chain_curves(&chain) else {
        return fail(m::MATRIX_COMPUTE_FAILED);
    };
    let t = path_fraction(&evaluable, distance_type, distance, target, offset);
    let Some(pos) = geometry::chain_position(&evaluable, t) else {
        return fail(m::MATRIX_COMPUTE_FAILED);
    };
    let orientation = chain_plane_normal(&chain);
    geometry::path_plane(&pos, orientation).map_or_else(|| fail(m::MATRIX_COMPUTE_FAILED), Ok)
}

/// The arc-length fraction a path definition evaluates at.
pub(crate) fn path_fraction(
    chain: &[cw_geom::Curve3D],
    distance_type: PathDistanceType,
    distance: f64,
    target: Option<[f64; 3]>,
    offset: Option<f64>,
) -> f64 {
    let total = geometry::chain_length(chain);
    if let Some(p) = target {
        let base = geometry::chain_fraction_of(chain, p).unwrap_or(0.0);
        let shift = offset.unwrap_or(0.0);
        return if total > 0.0 { base + shift / total } else { 0.0 };
    }
    match distance_type {
        PathDistanceType::Proportional => distance,
        PathDistanceType::Physical => {
            if total > 0.0 {
                distance / total
            } else {
                0.0
            }
        }
    }
}

/// The normal of the plane a chain lies in, when it is planar: the plane of a planar
/// curve, or the plane two non-parallel straight members span.
fn chain_plane_normal(chain: &[CurveGeometry]) -> Option<[f64; 3]> {
    if let Some(p) = chain.iter().find_map(CurveGeometry::plane) {
        return Some(p.normal());
    }
    let dirs: Vec<cw_math::Vector3> = chain
        .iter()
        .filter_map(|c| c.line().map(|l| l.d()))
        .collect();
    for (i, a) in dirs.iter().enumerate() {
        for b in &dirs[i + 1..] {
            if let Some(n) = unit(a.cross(*b)) {
                return Some(va(n));
            }
        }
    }
    None
}

/// The plane perpendicular to a planar entity (or to a curved face at a point), through
/// the reference or the entity's own point, moved along its normal by `distance`.
fn perpendicular(
    planar: Option<&Geo>,
    reference: Option<&Geo>,
    distance: f64,
    use_u: bool,
) -> Result<PlaneFrame, Failure> {
    let Some(planar) = planar else {
        return fail(m::PERPENDICULAR_INSUFFICIENT);
    };
    let own_point = match planar {
        Geo::Face { point_on_face, .. } => Some(*point_on_face),
        Geo::Plane(p) => Some(p.origin),
        Geo::Profile { point, .. } => Some(*point),
        Geo::Sketch { profile_points, .. } => profile_points.first().copied(),
        _ => None,
    };
    let through = match reference {
        Some(r) => r
            .point()
            .or_else(|| r.plane().map(|p| p.origin))
            .or(own_point),
        None => own_point,
    };
    let Some(through) = through else {
        return fail(m::PERPENDICULAR_INSUFFICIENT);
    };
    let base = match planar.plane() {
        Some(p) => p,
        None => {
            // A curved face: the tangent frame at the face point nearest the point.
            let Some((q, n)) = planar.face_point(through) else {
                return fail(m::PERPENDICULAR_NO_PLANE);
            };
            let Some(f) = PlaneFrame::from_normal(q, n) else {
                return fail(m::PERPENDICULAR_NO_PLANE);
            };
            f
        }
    };
    let through = base.project(through);
    geometry::perpendicular_plane(&base, through, distance, use_u)
        .map_or_else(|| fail(m::PERPENDICULAR_NO_PLANE), Ok)
}

/// Evaluates an axis definition.
pub(crate) fn axis(def: &AxisDef, refs: &[Geo], mode: Mode) -> Outcome {
    let get = |i: usize| refs.get(i);
    let line = match def {
        AxisDef::ByLine(l) => *l,
        AxisDef::CircularFace { .. } => {
            let Some(Geo::Face { surface, .. }) = get(0) else {
                return fail(m::AXIS_CYLINDER_FACE);
            };
            match surface.axis() {
                Some(a) => a,
                None => return fail(m::AXIS_CYLINDER_FACE),
            }
        }
        AxisDef::PerpendicularAtPoint { .. } => {
            let (Some(face), Some(p)) = (get(0), get(1).and_then(Geo::point)) else {
                return fail(m::AXIS_LOCATION_FAILED);
            };
            let Some((q, n)) = face.face_point(p) else {
                return fail(m::AXIS_LOCATION_FAILED);
            };
            // The recompute keeps the face point; the direct request keeps the point as
            // given, with the normal at its projection.
            let origin = match mode {
                Mode::Parametric => q,
                Mode::Direct => p,
            };
            match AxisLine::new(origin, n) {
                Some(a) => a,
                None => return fail(m::AXIS_LOCATION_FAILED),
            }
        }
        AxisDef::TwoPlanes { .. } => {
            let (Some(a), Some(b)) = (get(0).and_then(Geo::plane), get(1).and_then(Geo::plane))
            else {
                return fail(m::VECTOR_COMPUTE_FAILED);
            };
            let line = match mode {
                Mode::Parametric => geometry::intersect_planes_line(&b, &a),
                Mode::Direct => geometry::intersect_planes_line(&a, &b),
            };
            match line {
                Some(l) => l,
                None => return fail(m::AXIS_PLANES_PARALLEL),
            }
        }
        AxisDef::TwoPoints { .. } => {
            let (Some(a), Some(b)) = (get(0).and_then(Geo::point), get(1).and_then(Geo::point))
            else {
                return fail(m::VECTOR_COMPUTE_FAILED);
            };
            if p3(a).distance_to(p3(b)) <= geometry::POINT_TOLERANCE {
                return fail(m::VECTOR_COMPUTE_FAILED);
            }
            match AxisLine::new(a, va(p3(b) - p3(a))) {
                Some(l) => l,
                None => return fail(m::VECTOR_COMPUTE_FAILED),
            }
        }
        AxisDef::Edge { .. } => {
            let g = get(0);
            let l = g.and_then(Geo::line).or_else(|| match g {
                Some(Geo::Curve(c)) => c.conic_axis(),
                _ => None,
            });
            match l {
                Some(l) => l,
                None => return fail(m::VECTOR_COMPUTE_FAILED),
            }
        }
        AxisDef::NormalToFaceAtPoint { .. } => {
            let (Some(face), Some(p)) = (get(0), get(1).and_then(Geo::point)) else {
                return fail(m::AXIS_LOCATION_FAILED);
            };
            let Some((_, n)) = face.face_point(p) else {
                return fail(m::AXIS_FACE_POINT_PROJECT);
            };
            match AxisLine::new(p, n) {
                Some(a) => a,
                None => return fail(m::AXIS_FACE_POINT_NORMAL),
            }
        }
    };
    if !(geometry::finite(line.origin) && geometry::finite(line.direction)) {
        return fail(m::VECTOR_COMPUTE_FAILED);
    }
    Ok(Shape::Axis(line))
}

/// Evaluates a point definition.
pub(crate) fn point(def: &PointDef, refs: &[Geo], values: &[f64], mode: Mode) -> Outcome {
    let get = |i: usize| refs.get(i);
    let p = match def {
        PointDef::Point { .. } => match get(0).and_then(Geo::point) {
            Some(p) => p,
            None => return fail(m::POINT_COMPUTE_FAILED),
        },
        PointDef::TwoEdges { .. } => {
            let (Some(a), Some(b)) = (get(0).and_then(Geo::line), get(1).and_then(Geo::line))
            else {
                return fail(match mode {
                    Mode::Parametric => m::TWO_LINES_POINT_FAILED,
                    Mode::Direct => m::POINT_TWO_LINES_FAILED,
                });
            };
            match geometry::intersect_lines(&a, &b) {
                Ok(p) => p,
                Err(_) => {
                    return fail(match mode {
                        Mode::Parametric => m::TWO_LINES_POINT_FAILED,
                        Mode::Direct => m::POINT_TWO_LINES_NONE,
                    });
                }
            }
        }
        PointDef::ThreePlanes { .. } => {
            let planes: Option<Vec<PlaneFrame>> = (0..3).map(|i| get(i).and_then(Geo::plane)).collect();
            let Some(planes) = planes else {
                return fail(m::POINT_THREE_PLANES_FAILED);
            };
            match geometry::intersect_three_planes(&planes[0], &planes[1], &planes[2]) {
                Ok(p) => p,
                Err(_) => {
                    return fail(match mode {
                        Mode::Parametric => m::THREE_PLANES_PARALLEL,
                        Mode::Direct => m::POINT_THREE_PLANES_PARALLEL,
                    });
                }
            }
        }
        PointDef::EdgePlane { .. } => {
            let Some(line) = get(0).and_then(Geo::line) else {
                return fail(match mode {
                    Mode::Parametric => m::LINE_PLANE_INVALID,
                    Mode::Direct => m::POINT_EDGE_NOT_LINEAR,
                });
            };
            let Some(plane) = get(1).and_then(Geo::plane) else {
                return fail(match mode {
                    Mode::Parametric => m::LINE_PLANE_INVALID,
                    Mode::Direct => m::POINT_FACE_NOT_PLANAR,
                });
            };
            match geometry::intersect_line_plane(&line, &plane) {
                Ok(p) => p,
                Err(_) => return fail(m::LINE_PLANE_PARALLEL),
            }
        }
        PointDef::Center { .. } => match get(0) {
            Some(Geo::Face { surface, .. }) => match surface.center() {
                Some(c) => c,
                None => return fail(m::SPHERE_CENTER_FAILED),
            },
            Some(Geo::Curve(c)) => match c.center() {
                Some(c) => c,
                None => return fail(m::POINT_COMPUTE_FAILED),
            },
            _ => return fail(m::POINT_COMPUTE_FAILED),
        },
        PointDef::Path {
            path,
            distance_type,
            ..
        } => {
            let curves: Vec<CurveGeometry> = refs
                .iter()
                .take(path.len())
                .filter_map(|g| match g {
                    Geo::Curve(c) => Some(vec![c.clone()]),
                    Geo::Path(cs) => Some(cs.clone()),
                    _ => None,
                })
                .flatten()
                .collect();
            let chain = geometry::arrange_chain(curves);
            let Some(evaluable) = geometry::chain_curves(&chain) else {
                return fail(m::POINT_COMPUTE_FAILED);
            };
            let t = path_fraction(
                &evaluable,
                *distance_type,
                values.first().copied().unwrap_or(0.0),
                None,
                None,
            );
            match geometry::chain_position(&evaluable, t) {
                Some(pos) => pos.point,
                None => return fail(m::POINT_COMPUTE_FAILED),
            }
        }
    };
    if !geometry::finite(p) {
        return fail(m::POINT_COMPUTE_FAILED);
    }
    Ok(Shape::Point(p))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::construction::definition::{RefSpec, Value};

    fn r() -> RefSpec {
        RefSpec::Point([0.0; 3])
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        (0..3).all(|k| (a[k] - b[k]).abs() < 1e-9)
    }

    #[test]
    fn offset_and_offset_through_point_keep_the_base_axes() {
        let def = PlaneDef::Offset {
            planar: r(),
            offset: Value::Real(3.0),
        };
        let Ok(Shape::Plane(f)) = plane(&def, &[Geo::Plane(PlaneFrame::XY)], &[3.0], Mode::Parametric)
        else {
            panic!("offset");
        };
        assert!(close(f.origin, [0.0, 0.0, 3.0]));
        let def = PlaneDef::OffsetThroughPoint {
            planar: r(),
            point: r(),
        };
        let Ok(Shape::Plane(f)) = plane(
            &def,
            &[Geo::Plane(PlaneFrame::XY), Geo::Point([2.0, 3.0, 4.0])],
            &[],
            Mode::Direct,
        ) else {
            panic!("through point");
        };
        assert!(close(f.origin, [0.0, 0.0, 4.0]));
        assert!(close(f.u_direction, [1.0, 0.0, 0.0]));
    }

    #[test]
    fn two_plane_axes_run_opposite_ways_in_the_two_modes() {
        let def = AxisDef::TwoPlanes { one: r(), two: r() };
        let refs = [Geo::Plane(PlaneFrame::XY), Geo::Plane(PlaneFrame::YZ)];
        let Ok(Shape::Axis(direct)) = axis(&def, &refs, Mode::Direct) else {
            panic!("direct");
        };
        assert!(close(direct.direction, [0.0, 1.0, 0.0]));
        let Ok(Shape::Axis(param)) = axis(&def, &refs, Mode::Parametric) else {
            panic!("parametric");
        };
        assert!(close(param.direction, [0.0, -1.0, 0.0]));
        let parallel = [Geo::Plane(PlaneFrame::XY), Geo::Plane(PlaneFrame::XY.offset(1.0))];
        assert_eq!(
            axis(&def, &parallel, Mode::Direct),
            Err(Failure::from(m::AXIS_PLANES_PARALLEL))
        );
    }

    #[test]
    fn mid_plane_rejects_coplanar_inputs_only_in_the_direct_request() {
        let def = PlaneDef::Midplane { one: r(), two: r() };
        let refs = [Geo::Plane(PlaneFrame::XY), Geo::Plane(PlaneFrame::XY)];
        assert_eq!(
            plane(&def, &refs, &[], Mode::Direct),
            Err(Failure::from(m::MID_PLANE_COPLANAR))
        );
        assert!(plane(&def, &refs, &[], Mode::Parametric).is_ok());
    }

    #[test]
    fn points_meet_and_fail_with_their_keys() {
        let def = PointDef::ThreePlanes {
            one: r(),
            two: r(),
            three: r(),
        };
        let refs = [
            Geo::Plane(PlaneFrame::XY.offset(1.0)),
            Geo::Plane(PlaneFrame::YZ.offset(2.0)),
            Geo::Plane(PlaneFrame::XZ.offset(-3.0)),
        ];
        assert_eq!(
            point(&def, &refs, &[], Mode::Parametric),
            Ok(Shape::Point([2.0, 3.0, 1.0]))
        );
        let parallel = [
            Geo::Plane(PlaneFrame::XY),
            Geo::Plane(PlaneFrame::XY.offset(1.0)),
            Geo::Plane(PlaneFrame::YZ),
        ];
        assert_eq!(
            point(&def, &parallel, &[], Mode::Parametric),
            Err(Failure::from(m::THREE_PLANES_PARALLEL))
        );
        let skew = [
            Geo::Axis(AxisLine::X),
            Geo::Axis(AxisLine::new([0.0, 0.0, 1.0], [0.0, 1.0, 0.0]).unwrap()),
        ];
        let def = PointDef::TwoEdges { one: r(), two: r() };
        assert_eq!(
            point(&def, &skew, &[], Mode::Direct),
            Err(Failure::from(m::POINT_TWO_LINES_NONE))
        );
    }
}
