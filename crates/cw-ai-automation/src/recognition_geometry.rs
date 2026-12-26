//! The geometry layer of the feature validation library (§11.3, §11.4), which the
//! recogniser and the recognised features share: the kernel queries they ask of a
//! body, the vector tests they use and the geometry helpers built on them.
//!
//! Faces, edges and loops are indices into the caller's lists. The kernel queries
//! are a trait so a B-rep can answer them; the helpers are free functions over it.
//! Vector tests follow the default tolerance of the geometry library: points are
//! equal within 1e-10 and vectors within 1e-12, applied to unit vectors where a
//! direction is compared.

/// A point or vector.
pub type V3 = [f64; 3];

/// The default point tolerance.
pub const EQUAL_POINT: f64 = 1e-10;
/// The default vector tolerance.
pub const EQUAL_VECTOR: f64 = 1e-12;
/// The kernel's normal resolution.
pub const RESNOR: f64 = 1e-10;
/// The kernel's absolute resolution.
pub const RESABS: f64 = 1e-6;

/// The parameters of a circular or elliptical edge.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct EllipseParameters {
    /// The centre.
    pub centre: V3,
    /// The normal.
    pub normal: V3,
    /// The major axis; its length is the major radius.
    pub major_axis: V3,
    /// The radius ratio.
    pub ratio: f64,
    /// The start parameter.
    pub start: f64,
    /// The end parameter.
    pub end: f64,
}

/// The parameters of a cylindrical or conical face.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ConeInfo {
    /// The base centre.
    pub base: V3,
    /// The axis.
    pub axis: V3,
    /// The major axis; its length is the base radius.
    pub major_axis: V3,
    /// The sine of the half angle.
    pub sine: f64,
    /// The cosine of the half angle.
    pub cosine: f64,
    /// The radius ratio.
    pub ratio: f64,
    /// Whether the surface is reversed.
    pub reversed: bool,
}

/// The parameters of a toroidal face.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TorusInfo {
    /// The centre.
    pub centre: V3,
    /// The axis.
    pub axis: V3,
    /// The major radius.
    pub major: f64,
    /// The minor radius.
    pub minor: f64,
}

/// The kernel queries of the recogniser.
pub trait Kernel {
    /// The edges of a face, loop by loop.
    fn face_edges(&self, face: usize) -> Vec<usize>;
    /// The loops of a face.
    fn face_loops(&self, face: usize) -> Vec<usize>;
    /// Whether a loop is the outer loop of its face.
    fn loop_is_external(&self, lp: usize) -> bool;
    /// The edges of a loop.
    fn loop_edges(&self, lp: usize) -> Vec<usize>;
    /// The face of a loop.
    fn loop_face(&self, lp: usize) -> usize;
    /// The loop of the edge's first coedge.
    fn edge_coedge_loop(&self, edge: usize) -> Option<usize>;
    /// The loop of the partner of the edge's first coedge.
    fn edge_partner_loop(&self, edge: usize) -> Option<usize>;
    /// The faces at an edge.
    fn edge_faces(&self, edge: usize) -> Vec<usize>;
    /// Whether the face is planar.
    fn is_face_planar(&self, face: usize) -> bool;
    /// Whether the face is a circular cylinder.
    fn is_face_cylindrical(&self, face: usize) -> bool;
    /// Whether the face is an elliptical cylinder.
    fn is_face_elliptical_cylindrical(&self, face: usize) -> bool;
    /// Whether the face lies on a cone surface (cylinders included).
    fn is_face_conical(&self, face: usize) -> bool;
    /// Whether the face is a true circular cone.
    fn is_face_strongly_conical(&self, face: usize) -> bool;
    /// Whether the face is a true elliptical cone.
    fn is_face_strongly_elliptical_conical(&self, face: usize) -> bool;
    /// Whether the face is spherical.
    fn is_face_spherical(&self, face: usize) -> bool;
    /// Whether the face is toroidal.
    fn is_face_toroidal(&self, face: usize) -> bool;
    /// Whether the face is a spline.
    fn is_face_spline(&self, face: usize) -> bool;
    /// Whether the edge is a straight line.
    fn is_edge_linear(&self, edge: usize) -> bool;
    /// Whether the edge is circular.
    fn is_edge_circular(&self, edge: usize) -> bool;
    /// Whether the edge is elliptical.
    fn is_edge_elliptical(&self, edge: usize) -> bool;
    /// Whether the edge is an intersection curve.
    fn is_edge_intcurve(&self, edge: usize) -> bool;
    /// Whether the edge's curve is closed.
    fn is_edge_closed_curve(&self, edge: usize) -> bool;
    /// Whether the edge is concave.
    fn is_edge_concave(&self, edge: usize) -> bool;
    /// Whether the edge is convex.
    fn is_edge_convex(&self, edge: usize) -> bool;
    /// Whether the edge is tangent (smooth).
    fn is_edge_tangent(&self, edge: usize) -> bool;
    /// The start position of the edge.
    fn edge_start(&self, edge: usize) -> V3;
    /// The end position of the edge.
    fn edge_end(&self, edge: usize) -> V3;
    /// The length of the edge.
    fn edge_length(&self, edge: usize) -> f64;
    /// The parametric middle of a curved edge.
    fn edge_middle_position(&self, edge: usize) -> Option<V3>;
    /// The parameters of a circular or elliptical edge.
    fn ellipse_parameters(&self, edge: usize) -> EllipseParameters;
    /// The sweep angle of a circular or elliptical arc.
    fn ellipse_arc_sweep_angle(&self, edge: usize) -> f64;
    /// The area of a face to the relative tolerance.
    fn face_area(&self, face: usize, tolerance: f64) -> f64;
    /// The normal of a face at its reference point.
    fn face_normal(&self, face: usize) -> V3;
    /// The normal of a face at a point.
    fn face_normal_at(&self, face: usize, point: V3) -> V3;
    /// The reference point of a face.
    fn face_point(&self, face: usize) -> V3;
    /// The cone or cylinder parameters of a face.
    fn cone_info(&self, face: usize) -> Option<ConeInfo>;
    /// The torus parameters of a face.
    fn torus_info(&self, face: usize) -> Option<TorusInfo>;
    /// The sphere centre and radius of a face.
    fn sphere_info(&self, face: usize) -> (V3, f64);
    /// The point of an edge that lies furthest along `direction`.
    fn entity_extrema(&self, edge: usize, direction: V3) -> V3;
    /// Whether a position lies on a face.
    fn check_position_on_face(&self, point: V3, face: usize) -> bool;
    /// The vertices of a face, in the kernel's order.
    fn face_vertices(&self, face: usize) -> Vec<usize>;
    /// The vertices of an edge: start then end, one for a closed edge.
    fn edge_vertices(&self, edge: usize) -> Vec<usize>;
    /// The position of a vertex.
    fn vertex_position(&self, vertex: usize) -> V3;
    /// The faces that meet at a vertex.
    fn vertex_faces(&self, vertex: usize) -> Vec<usize>;
    /// The edges that meet at a vertex.
    fn vertex_edges(&self, vertex: usize) -> Vec<usize>;
    /// The distance from a point to the nearest point of an edge.
    fn edge_point_distance(&self, edge: usize, point: V3) -> f64;
    /// The distance from `point` to `face` (`getEntityPointDistance` on a face).
    fn face_point_distance(&self, face: usize, point: V3) -> f64;
    /// The least distance between an edge and a face (`getEntityEntityDistance`).
    fn edge_face_distance(&self, edge: usize, face: usize) -> f64;
    /// The edge of the coedge after the partner of the edge's first coedge.
    fn edge_partner_next_edge(&self, edge: usize) -> Option<usize>;
    /// The edge of the coedge before the partner of the edge's first coedge.
    fn edge_partner_previous_edge(&self, edge: usize) -> Option<usize>;
    /// The kernel's own blend radius of each face it reads as a blend; faces it does
    /// not read as one are absent.
    fn fillet_radius(&self, faces: &[usize]) -> std::collections::HashMap<usize, f64>;
}

/// The angle between two vectors, in `[0, π]`.
#[must_use]
pub fn angle_to(a: V3, b: V3) -> f64 {
    dot(normalize(a), normalize(b)).clamp(-1.0, 1.0).acos()
}

/// `a · b`.
#[must_use]
pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// `a × b`.
#[must_use]
pub fn cross(a: V3, b: V3) -> V3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

/// `a − b`.
#[must_use]
pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// `a + b`.
#[must_use]
pub fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

/// `s · a`.
#[must_use]
pub fn scale(a: V3, s: f64) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}

/// The length of a vector.
#[must_use]
pub fn length(a: V3) -> f64 {
    dot(a, a).sqrt()
}

/// The distance between two points.
#[must_use]
pub fn distance(a: V3, b: V3) -> f64 {
    length(sub(a, b))
}

/// The unit vector; a vector no longer than the vector tolerance is returned as is.
#[must_use]
pub fn normalize(a: V3) -> V3 {
    let l = length(a);
    if l <= EQUAL_VECTOR {
        a
    } else {
        scale(a, 1.0 / l)
    }
}

/// Whether a vector is no longer than the vector tolerance `tol`.
#[must_use]
pub fn is_zero_length(a: V3, tol: f64) -> bool {
    length(a) <= tol
}

/// Whether two directions are parallel or opposite within `tol`.
#[must_use]
pub fn is_parallel_to(a: V3, b: V3, tol: f64) -> bool {
    length(cross(normalize(a), normalize(b))) <= tol
}

/// Whether two directions are perpendicular within `tol`.
#[must_use]
pub fn is_perpendicular_to(a: V3, b: V3, tol: f64) -> bool {
    dot(normalize(a), normalize(b)).abs() <= tol
}

/// Whether two directions point the same way within `tol`.
#[must_use]
pub fn is_codirectional_to(a: V3, b: V3, tol: f64) -> bool {
    length(sub(normalize(a), normalize(b))) <= tol
}

/// Whether two vectors are equal within `tol`.
#[must_use]
pub fn vectors_equal(a: V3, b: V3, tol: f64) -> bool {
    length(sub(a, b)) <= tol
}

/// Whether two points are equal within `tol`.
#[must_use]
pub fn points_equal(a: V3, b: V3, tol: f64) -> bool {
    distance(a, b) <= tol
}

/// Whether a value is zero to the library's zero tolerance.
#[must_use]
pub fn essentially_zero(v: f64) -> bool {
    v.abs() <= 1e-12
}

/// `equivalentDoubleValues`: |a − b| ≤ 1e-6.
#[must_use]
pub fn equivalent_double_values(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6
}

/// `biparallel`: both vectors non-zero and parallel within `tol`.
#[must_use]
pub fn biparallel(a: V3, b: V3, tol: f64) -> bool {
    !essentially_zero(length(a)) && !essentially_zero(length(b)) && is_parallel_to(a, b, tol)
}

/// `antiparallel`: parallel and not codirectional, both within `tol`.
#[must_use]
pub fn antiparallel(a: V3, b: V3, tol: f64) -> bool {
    is_parallel_to(a, b, tol) && !is_codirectional_to(a, b, tol)
}

/// The surface type of a face: 0 plane, 1 cylinder, 2 elliptical cylinder, 3 cone,
/// 4 elliptical cone, 5 torus, 6 sphere, 7 spline, 8 other.
#[must_use]
pub fn surface_type(k: &dyn Kernel, face: usize) -> i32 {
    if k.is_face_planar(face) {
        0
    } else if k.is_face_cylindrical(face) {
        1
    } else if k.is_face_elliptical_cylindrical(face) {
        2
    } else if k.is_face_strongly_conical(face) {
        3
    } else if k.is_face_strongly_elliptical_conical(face) {
        4
    } else if k.is_face_spherical(face) {
        6
    } else if k.is_face_toroidal(face) {
        5
    } else if k.is_face_spline(face) {
        7
    } else {
        8
    }
}

/// The curve type of an edge: 0 closed line, 1 open line, 2 full circle, 3 circular
/// arc, 4 full ellipse, 5 elliptical arc, 6 intersection curve, 7 other.
#[must_use]
pub fn curve_type(k: &dyn Kernel, edge: usize) -> i32 {
    let open = i32::from(!k.is_edge_closed_curve(edge));
    if k.is_edge_linear(edge) {
        open
    } else if k.is_edge_circular(edge) {
        open + 2
    } else if k.is_edge_elliptical(edge) {
        open + 4
    } else if k.is_edge_intcurve(edge) {
        6
    } else {
        7
    }
}

/// `getLineDirection`: start minus end of a straight edge.
#[must_use]
pub fn line_direction(k: &dyn Kernel, edge: usize) -> Option<V3> {
    k.is_edge_linear(edge)
        .then(|| sub(k.edge_start(edge), k.edge_end(edge)))
}

/// `getFaceCenter`: a sphere's or torus's centre; otherwise the mean, over the
/// face's edges, of each circle's or ellipse's centre and each other edge's middle.
#[must_use]
pub fn face_center(k: &dyn Kernel, face: usize) -> V3 {
    if k.is_face_spherical(face) {
        return k.sphere_info(face).0;
    }
    if k.is_face_toroidal(face) {
        return k.torus_info(face).map_or([0.0; 3], |t| t.centre);
    }
    let edges = k.face_edges(face);
    let mut sum = [0.0; 3];
    for e in &edges {
        let p = if k.is_edge_elliptical(*e) || k.is_edge_circular(*e) {
            k.ellipse_parameters(*e).centre
        } else {
            edge_middle_position(k, *e)
        };
        sum = add(sum, p);
    }
    let n = if edges.is_empty() {
        1.0
    } else {
        edges.len() as f64
    };
    scale(sum, 1.0 / n)
}

/// `getEdgeMiddlePosition`: the midpoint of a straight edge, else the kernel's
/// middle position, else the origin.
#[must_use]
pub fn edge_middle_position(k: &dyn Kernel, edge: usize) -> V3 {
    if k.is_edge_linear(edge) {
        let s = k.edge_start(edge);
        let e = k.edge_end(edge);
        return add(s, scale(sub(e, s), 0.5));
    }
    k.edge_middle_position(edge).unwrap_or([0.0; 3])
}

/// `getFaceFaceIntersection`: the first edge of `a` that `b` also has.
#[must_use]
pub fn face_face_intersection(k: &dyn Kernel, a: usize, b: usize) -> Option<usize> {
    let theirs = k.face_edges(b);
    k.face_edges(a).into_iter().find(|e| theirs.contains(e))
}

/// `locateFaceByPos`: the face of `faces` nearest `point` among those the point
/// lies on; the first of equally near faces wins.
#[must_use]
pub fn locate_face_by_pos(k: &dyn Kernel, point: V3, faces: &[usize]) -> Option<usize> {
    let mut best = None;
    let mut best_d = 2_147_483_647.0;
    for &f in faces {
        if k.check_position_on_face(point, f) {
            let d = k.face_point_distance(f, point);
            if d < best_d {
                best = Some(f);
                best_d = d;
            }
        }
    }
    best
}

/// `calculateAggregateLength`: the summed edge lengths.
#[must_use]
pub fn aggregate_length(k: &dyn Kernel, edges: &[usize]) -> f64 {
    edges.iter().map(|e| k.edge_length(*e)).sum()
}

/// `getEntityArea`: the face area to the relative tolerance 0.01.
#[must_use]
pub fn entity_area(k: &dyn Kernel, face: usize) -> f64 {
    k.face_area(face, 0.01)
}

/// `getEdgeAngle`: the signed dihedral value of an edge between a plane and a plane,
/// or a plane and a cylinder or cone whose axis is parallel to the plane's normal;
/// 0 otherwise. Convex edges are positive.
#[must_use]
pub fn edge_angle(k: &dyn Kernel, edge: usize) -> f64 {
    let faces = k.edge_faces(edge);
    if faces.len() != 2 {
        return 0.0;
    }
    let (plane, other) = if k.is_face_planar(faces[0]) {
        (faces[0], faces[1])
    } else if k.is_face_planar(faces[1]) {
        (faces[1], faces[0])
    } else {
        return 0.0;
    };
    let n = k.face_normal(plane);
    let st = surface_type(k, other);
    if st != 0 {
        if !(1..=4).contains(&st) {
            return 0.0;
        }
        let axis = k.cone_info(other).map_or([0.0; 3], |c| c.axis);
        if !is_parallel_to(n, axis, EQUAL_VECTOR) {
            return 0.0;
        }
    }
    let theta = dot(k.face_normal(other), n).acos();
    if k.is_edge_convex(edge) {
        std::f64::consts::PI - theta
    } else {
        theta - std::f64::consts::PI
    }
}

/// `isAllEdgesSameAngle`: every edge of the list joins the planar `face` to a face
/// whose normal makes the same dot product with the face normal (within 1e-6); a
/// cylinder or cone across an edge must have its axis parallel to the normal.
#[must_use]
pub fn is_all_edges_same_angle(k: &dyn Kernel, face: usize, edges: &[usize]) -> bool {
    if !k.is_face_planar(face) || edges.is_empty() {
        return false;
    }
    let n = k.face_normal(face);
    let mut first = 0.0;
    for (i, edge) in edges.iter().enumerate() {
        let faces = k.edge_faces(*edge);
        if faces.len() < 2 {
            return false;
        }
        let other = if faces[0] == face { faces[1] } else { faces[0] };
        let st = surface_type(k, other);
        if st == 1 || st == 3 {
            let axis = k.cone_info(other).map_or([0.0; 3], |c| c.axis);
            if !is_parallel_to(n, axis, EQUAL_VECTOR) {
                return false;
            }
        }
        let d = dot(k.face_normal(other), n);
        if i == 0 {
            first = d;
        } else if (first - d).abs() >= 1e-6 {
            return false;
        }
    }
    true
}

/// `getCircularEdgeDefinition`: centre, normal and radius of a circular edge.
#[must_use]
pub fn circular_edge_definition(k: &dyn Kernel, edge: usize) -> Option<(V3, V3, f64)> {
    if !k.is_edge_circular(edge) {
        return None;
    }
    let p = k.ellipse_parameters(edge);
    Some((p.centre, p.normal, length(p.major_axis)))
}

/// `getEllipticalArcRadius`: the major radius times the ratio of an elliptical or
/// circular edge.
#[must_use]
pub fn elliptical_arc_radius(k: &dyn Kernel, edge: usize) -> Option<f64> {
    if !k.is_edge_elliptical(edge) && !k.is_edge_circular(edge) {
        return None;
    }
    let p = k.ellipse_parameters(edge);
    Some(length(p.major_axis) * p.ratio)
}

/// `isTwoArcsCoCircle`: two circular edges of equal radius (1e-6), centre and normal.
#[must_use]
pub fn two_arcs_co_circle(k: &dyn Kernel, a: usize, b: usize) -> bool {
    if !k.is_edge_circular(a) || !k.is_edge_circular(b) {
        return false;
    }
    let pa = k.ellipse_parameters(a);
    let pb = k.ellipse_parameters(b);
    (length(pb.major_axis) - length(pa.major_axis)).abs() <= 1e-6
        && points_equal(pa.centre, pb.centre, EQUAL_POINT)
        && vectors_equal(pa.normal, pb.normal, EQUAL_VECTOR)
}

/// `isTwoEdgesCoLine`: two straight edges on one line.
#[must_use]
pub fn two_edges_co_line(k: &dyn Kernel, a: usize, b: usize) -> bool {
    if !k.is_edge_linear(a) || !k.is_edge_linear(b) {
        return false;
    }
    let da = sub(k.edge_start(a), k.edge_end(a));
    let db = sub(k.edge_start(b), k.edge_end(b));
    if is_zero_length(da, EQUAL_VECTOR) || is_zero_length(db, EQUAL_VECTOR) {
        return false;
    }
    if !is_codirectional_to(da, db, 1e-6) {
        return false;
    }
    let link = sub(k.edge_start(a), k.edge_end(b));
    is_zero_length(link, EQUAL_VECTOR) || is_codirectional_to(da, link, 1e-6)
}

/// A line of the recogniser: a point and a unit direction.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// A point on the line.
    pub point: V3,
    /// The direction.
    pub direction: V3,
}

/// `twoPlaneIntersection`: the line where two planar faces meet; none when their
/// normals are parallel or equal.
#[must_use]
pub fn two_plane_intersection(k: &dyn Kernel, a: usize, b: usize) -> Option<Line> {
    let n1 = k.face_normal(a);
    let n2 = k.face_normal(b);
    if is_parallel_to(n1, n2, EQUAL_VECTOR) || vectors_equal(n1, n2, EQUAL_VECTOR) {
        return None;
    }
    let d1 = k
        .face_edges(a)
        .first()
        .map_or(0.0, |e| dot(n1, k.edge_start(*e)));
    let d2 = k
        .face_edges(b)
        .first()
        .map_or(0.0, |e| dot(n2, k.edge_start(*e)));
    let direction = normalize(cross(n1, n2));
    let n12 = dot(n2, n1);
    let n22 = dot(n2, n2);
    let det = n12 * n12 - dot(n1, n1) * n22;
    let c1 = (n12 * d2 - n22 * d1) / det;
    let c2 = (n12 * d1 - n22 * d2) / det;
    Some(Line {
        point: add(scale(n2, c2), scale(n1, c1)),
        direction,
    })
}

/// A plane of the recogniser: a normal and a point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Plane {
    /// The normal.
    pub normal: V3,
    /// A point on the plane.
    pub point: V3,
}

/// `createFRPlane`: the plane of a planar face.
#[must_use]
pub fn plane_of(k: &dyn Kernel, face: usize) -> Option<Plane> {
    k.is_face_planar(face).then(|| Plane {
        normal: k.face_normal(face),
        point: k.face_point(face),
    })
}

/// `getLinePlaneDistance`: the distance from a line parallel to a plane to the plane;
/// 0 when the line is not parallel or a part is missing.
#[must_use]
pub fn line_plane_distance(line: Option<Line>, plane: Option<Plane>) -> f64 {
    let (Some(line), Some(plane)) = (line, plane) else {
        return 0.0;
    };
    if dot(plane.normal, line.direction).abs() > 1e-6 {
        return 0.0;
    }
    dot(sub(line.point, plane.point), plane.normal).abs()
}

/// `getTwoLinesDistance`: the distance between two lines.
#[must_use]
pub fn two_lines_distance(p1: V3, d1: V3, p2: V3, d2: V3) -> f64 {
    let w = sub(p1, p2);
    if is_parallel_to(d1, d2, EQUAL_VECTOR) {
        if dot(w, d2).abs() > 1e-6 {
            length(cross(w, d1)) / length(d1)
        } else {
            length(w)
        }
    } else {
        let c = cross(d1, d2);
        (dot(c, w) / length(c)).abs()
    }
}

/// `getProjectPointOnLine`: the projection of `point` onto the line through `origin`
/// along the unit `direction`.
#[must_use]
pub fn project_point_on_line(point: V3, origin: V3, direction: V3) -> V3 {
    if points_equal(point, origin, EQUAL_POINT) {
        return origin;
    }
    let w = sub(point, origin);
    let len = length(w);
    let u = normalize(w);
    let d = dot(direction, u);
    if d.abs() <= 1e-6 && d <= 1e-6 {
        return origin;
    }
    let t = if d <= 1e-6 {
        -(d.abs() * len)
    } else {
        d.abs() * len
    };
    add(origin, scale(direction, t))
}

/// `createFRLine`: the line of an edge, through its start along the unit direction
/// from start to end.
#[must_use]
pub fn line_of_edge(k: &dyn Kernel, edge: usize) -> Line {
    let s = k.edge_start(edge);
    Line {
        point: s,
        direction: normalize(sub(k.edge_end(edge), s)),
    }
}

/// `isPointOnFRPlane`: whether a point lies on a plane, within 1e-6 of it; false
/// without a plane.
#[must_use]
pub fn is_point_on_plane(point: V3, plane: Option<Plane>) -> bool {
    let Some(plane) = plane else {
        return false;
    };
    points_equal(point, plane.point, EQUAL_POINT)
        || dot(sub(point, plane.point), plane.normal).abs() <= 1e-6
}

/// `isTwoFRLineCoaxis`: whether two lines are one line; false when one is missing.
#[must_use]
pub fn two_lines_coaxis(a: Option<Line>, b: Option<Line>) -> bool {
    let (Some(a), Some(b)) = (a, b) else {
        return false;
    };
    if points_equal(a.point, b.point, EQUAL_POINT) {
        is_parallel_to(a.direction, b.direction, EQUAL_VECTOR)
    } else {
        is_parallel_to(a.direction, b.direction, EQUAL_VECTOR)
            && is_parallel_to(sub(a.point, b.point), a.direction, EQUAL_VECTOR)
    }
}

/// `isPointOnFRLine`: whether a point lies on a line; false without a line.
#[must_use]
pub fn is_point_on_line(point: V3, line: Option<Line>) -> bool {
    let Some(line) = line else {
        return false;
    };
    if points_equal(line.point, point, EQUAL_POINT) {
        return true;
    }
    let towards = Line {
        point,
        direction: normalize(sub(line.point, point)),
    };
    two_lines_coaxis(Some(towards), Some(line))
}

/// `isLineOnPlane`: whether a line lies in a plane; false when one is missing.
#[must_use]
pub fn is_line_on_plane(line: Option<Line>, plane: Option<Plane>) -> bool {
    let (Some(line), Some(plane)) = (line, plane) else {
        return false;
    };
    if !is_perpendicular_to(line.direction, plane.normal, EQUAL_VECTOR) {
        return false;
    }
    points_equal(line.point, plane.point, EQUAL_POINT)
        || is_perpendicular_to(sub(line.point, plane.point), plane.normal, EQUAL_VECTOR)
}

/// `getLinePlaneIntersection`: the point the geometry library reports where a line
/// meets a plane, `p + t·d` with `t = ((p − q)·n) / (d·n)`; none when the line is
/// within 1e-6 of parallel or a part is missing.
#[must_use]
pub fn line_plane_intersection(line: Option<Line>, plane: Option<Plane>) -> Option<V3> {
    let (line, plane) = (line?, plane?);
    let dn = dot(line.direction, plane.normal);
    if dn.abs() <= 1e-6 {
        return None;
    }
    let t = dot(sub(line.point, plane.point), plane.normal) / dn;
    Some(add(scale(line.direction, t), line.point))
}

/// `twoFRLineIntersection`: where two lines meet, read off the first line; none when
/// either is missing, when they are parallel or equal, or when their directions cross
/// to a vector no longer than 1e-6 in every component.
#[must_use]
pub fn two_fr_line_intersection(a: Option<Line>, b: Option<Line>) -> Option<V3> {
    let (a, b) = (a?, b?);
    let (d1, d2) = (a.direction, b.direction);
    if is_parallel_to(d1, d2, EQUAL_VECTOR) || vectors_equal(d1, d2, EQUAL_VECTOR) {
        return None;
    }
    let c = cross(d1, d2);
    let w = cross(sub(b.point, a.point), d2);
    let t = (0..3)
        .find(|i| (0.0 - c[*i]).abs() > 1e-6)
        .map(|i| w[i] / c[i])?;
    Some(add(a.point, scale(d1, t)))
}

/// `twoFRPlaneIntersection`: the line where two planes meet; none when either is
/// missing. Parallel planes are not turned away: the point is then not finite.
#[must_use]
pub fn two_fr_plane_intersection(a: Option<Plane>, b: Option<Plane>) -> Option<Line> {
    let (a, b) = (a?, b?);
    let (n1, n2) = (a.normal, b.normal);
    let d1 = dot(a.point, n1);
    let d2 = dot(b.point, n2);
    let direction = normalize(cross(n1, n2));
    let n12 = dot(n2, n1);
    let n22 = dot(n2, n2);
    let det = n12 * n12 - dot(n1, n1) * n22;
    let c1 = (d2 * n12 - d1 * n22) / det;
    let c2 = (d1 * n12 - d2 * n22) / det;
    Some(Line {
        point: add(scale(n1, c1), scale(n2, c2)),
        direction,
    })
}

/// `twoLineIntersection`: where the lines of two edges meet.
#[must_use]
pub fn two_line_intersection(k: &dyn Kernel, a: usize, b: usize) -> Option<V3> {
    two_fr_line_intersection(Some(line_of_edge(k, a)), Some(line_of_edge(k, b)))
}

/// `getNextFace`: the face across `edge` from `face`; the edge's first face when that
/// is not `face`, else its second, else none.
#[must_use]
pub fn next_face(k: &dyn Kernel, edge: usize, face: usize) -> Option<usize> {
    let faces = k.edge_faces(edge);
    match faces.first() {
        None => None,
        Some(f) if *f != face => Some(*f),
        Some(_) => faces.get(1).copied(),
    }
}

/// `getEllipticalArcCenter`: the centre of an elliptical or circular edge.
#[must_use]
pub fn elliptical_arc_center(k: &dyn Kernel, edge: usize) -> Option<V3> {
    (k.is_edge_elliptical(edge) || k.is_edge_circular(edge))
        .then(|| k.ellipse_parameters(edge).centre)
}

/// `getEdgeLoopCenter` over edges: the mean of the edges' middle positions; none for
/// no edges.
#[must_use]
pub fn edges_center(k: &dyn Kernel, edges: &[usize]) -> Option<V3> {
    if edges.is_empty() {
        return None;
    }
    let sum = edges
        .iter()
        .fold([0.0; 3], |acc, e| add(acc, edge_middle_position(k, *e)));
    Some(scale(sum, 1.0 / edges.len() as f64))
}

/// `getEdgeLoopCenter` of a loop: the centre of a single circular or elliptical
/// edge, the average of a single other edge's start and middle position, else the
/// mean of the edges' middle positions; none for an empty loop.
#[must_use]
pub fn loop_center(k: &dyn Kernel, lp: usize) -> Option<V3> {
    let edges = k.loop_edges(lp);
    match edges.as_slice() {
        [] => None,
        [e] => {
            if k.is_edge_circular(*e) || k.is_edge_elliptical(*e) {
                Some(k.ellipse_parameters(*e).centre)
            } else {
                let s = k.edge_start(*e);
                let m = edge_middle_position(k, *e);
                Some(scale(add(s, m), 0.5))
            }
        }
        _ => edges_center(k, &edges),
    }
}

/// `|v|` comparison helper: `a ≤ b` or within 1e-6.
fn le_tol(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-6 || a <= b
}

/// `isTwoFacesIntersect`: whether the surfaces of two faces meet, by surface type;
/// pairs it has no rule for count as meeting.
#[must_use]
pub fn two_faces_intersect(k: &dyn Kernel, a: usize, b: usize) -> bool {
    let (mut f1, mut f2) = (a, b);
    loop {
        let t1 = surface_type(k, f1);
        if t1 == 0 {
            return plane_meets(k, f1, f2);
        }
        if t1 == 1 {
            let t2 = surface_type(k, f2);
            if t2 == 0 {
                std::mem::swap(&mut f1, &mut f2);
                continue;
            }
            let c1 = k.cone_info(f1).unwrap_or_default();
            let r1 = length(c1.major_axis);
            if t2 == 6 {
                let (centre, r2) = k.sphere_info(f2);
                let foot = project_point_on_line(centre, c1.base, c1.axis);
                let d = length(sub(foot, centre));
                if le_tol(r2, r1) {
                    return (d - (r2 + r1)).abs() <= 1e-6;
                }
                return !(le_tol(r2 + r1, d) || le_tol(d, (r2 - r1).abs()));
            }
            if t2 != 1 {
                return true;
            }
            let c2 = k.cone_info(f2).unwrap_or_default();
            let r2 = length(c2.major_axis);
            let d = two_lines_distance(c1.base, c1.axis, c2.base, c2.axis);
            if !is_parallel_to(c1.axis, c2.axis, EQUAL_VECTOR) {
                return !le_tol(r2 + r1, d);
            }
            return !(le_tol(r2 + r1, d) || le_tol(d, (r2 - r1).abs()));
        }
        if t1 == 3 {
            if surface_type(k, f2) != 0 {
                return true;
            }
            std::mem::swap(&mut f1, &mut f2);
            continue;
        }
        if t1 == 5 {
            let t2 = surface_type(k, f2);
            if t2 == 0 || t2 == 6 {
                std::mem::swap(&mut f1, &mut f2);
                continue;
            }
            if t2 != 5 {
                return true;
            }
            let t1i = k.torus_info(f1).unwrap_or_default();
            let t2i = k.torus_info(f2).unwrap_or_default();
            if !is_parallel_to(t1i.axis, t2i.axis, EQUAL_VECTOR) {
                return true;
            }
            let w = sub(t1i.centre, t2i.centre);
            let off = if dot(t2i.axis, w).abs() > 1e-6 {
                length(cross(w, t1i.axis)) / length(t1i.axis)
            } else {
                length(w)
            };
            if off.abs() <= 1e-6 {
                return true;
            }
            let cd = distance(t1i.centre, t2i.centre);
            let dm = t1i.major - t2i.major;
            let d = (cd * cd + dm * dm).sqrt();
            let sum = t2i.minor + t1i.minor;
            if le_tol(sum, d) {
                return false;
            }
            let diff = (t1i.minor - t2i.minor).abs();
            return !((diff - d).abs() <= 1e-6 || d <= diff);
        }
        if t1 == 6 {
            let t2 = surface_type(k, f2);
            if t2 < 2 {
                std::mem::swap(&mut f1, &mut f2);
                continue;
            }
            let (c1, r1) = k.sphere_info(f1);
            if t2 == 5 {
                let t = k.torus_info(f2).unwrap_or_default();
                let cd = distance(c1, t.centre);
                let ang = dot(sub(t.centre, c1), t.axis).acos();
                let s = (std::f64::consts::PI - ang).abs().sin() * (cd + cd) * t.major;
                let base = cd * cd + t.major * t.major;
                let near = (base - s).sqrt();
                let far = (base + s).sqrt();
                let sum = t.minor + r1;
                let diff = r1 - t.minor;
                if (near - sum).abs() > 1e-6
                    && near < sum
                    && (diff.abs() - near).abs() > 1e-6
                    && diff.abs() < near
                {
                    return true;
                }
                if le_tol(sum, far) {
                    return false;
                }
                let diff = (r1 - t.minor).abs();
                return !((diff - far).abs() <= 1e-6 || far <= diff);
            }
            if t2 != 6 {
                return true;
            }
            let (c2, r2) = k.sphere_info(f2);
            let d = distance(c1, c2);
            if le_tol(r2 + r1, d) {
                return false;
            }
            let diff = (r2 - r1).abs();
            return !((diff - d).abs() <= 1e-6 || d <= diff);
        }
        return true;
    }
}

/// The plane case of `isTwoFacesIntersect`.
fn plane_meets(k: &dyn Kernel, plane: usize, other: usize) -> bool {
    let n = k.face_normal(plane);
    let p = k.face_point(plane);
    match surface_type(k, other) {
        0 => !is_parallel_to(n, k.face_normal(other), EQUAL_VECTOR),
        1 => {
            let Some(c) = k.cone_info(other) else {
                return false;
            };
            if !is_perpendicular_to(n, c.axis, EQUAL_VECTOR) {
                return true;
            }
            let r = length(c.major_axis);
            let d = dot(sub(c.base, p), n).abs();
            le_tol(d, r)
        }
        3 => {
            let Some(c) = k.cone_info(other) else {
                return false;
            };
            let apex_distance = length(c.major_axis) / (c.sine / c.cosine);
            let shift = scale(c.axis, apex_distance);
            let apex = if c.sine >= 0.0 {
                add(c.base, shift)
            } else {
                sub(c.base, shift)
            };
            let axis_dot = dot(n, c.axis);
            if axis_dot.abs() <= 1e-6 {
                return false;
            }
            let foot = add(c.base, scale(c.axis, dot(sub(c.base, p), n) / axis_dot));
            let apex_foot = distance(apex, foot);
            let base_foot = distance(c.base, foot);
            if (base_foot - (apex_distance + apex_foot)).abs() > 1e-6 {
                return true;
            }
            let half = c.sine.asin();
            let tilt = (std::f64::consts::FRAC_PI_2
                - (std::f64::consts::PI - axis_dot.acos()).abs())
            .abs();
            le_tol(tilt, half)
        }
        5 => {
            let t = k.torus_info(other).unwrap_or_default();
            let d = dot(sub(t.centre, p), n).abs();
            let reach =
                (std::f64::consts::PI - dot(t.axis, n).acos()).abs().sin() * t.major + t.minor;
            le_tol(d, reach)
        }
        6 => {
            let (_, r) = k.sphere_info(other);
            r.abs() <= 1e-6 || r <= 0.0
        }
        _ => true,
    }
}

/// `getConeBasePointAndAxis`: the base point and axis of a cylinder or cone.
#[must_use]
pub fn cone_base_point_and_axis(k: &dyn Kernel, face: usize) -> Option<(V3, V3)> {
    k.cone_info(face).map(|c| (c.base, c.axis))
}

/// `getCylinderRadius`: the base radius of a cylinder or cone.
#[must_use]
pub fn cylinder_radius(k: &dyn Kernel, face: usize) -> Option<f64> {
    k.cone_info(face).map(|c| length(c.major_axis))
}

/// `getConeHalfAngle`: the half angle of a cone, from the sine of its half angle.
#[must_use]
pub fn cone_half_angle(k: &dyn Kernel, face: usize) -> Option<f64> {
    k.cone_info(face).map(|c| c.sine.asin())
}

/// `getExtremePointsProjectToAxis`: the lowest and highest points of the faces' edges
/// along the axis through `origin` along `axis`, projected onto it.
#[must_use]
pub fn extreme_points_project_to_axis(
    k: &dyn Kernel,
    faces: &[usize],
    origin: V3,
    axis: V3,
) -> (V3, V3) {
    let mut low = [0.0; 3];
    let mut high = [0.0; 3];
    let mut first = true;
    for f in faces {
        for e in k.face_edges(*f) {
            let top = k.entity_extrema(e, axis);
            let bottom = k.entity_extrema(e, scale(axis, -1.0));
            let top = project_point_on_line(top, origin, axis);
            let bottom = project_point_on_line(bottom, origin, axis);
            if first {
                low = bottom;
                high = top;
                first = false;
            } else {
                if dot(sub(low, bottom), axis) > 1e-6 {
                    low = bottom;
                }
                if dot(sub(high, top), axis) < -1e-6 {
                    high = top;
                }
            }
        }
    }
    (low, high)
}

/// `isTwoConesCoAxis`: whether two cylinders or cones share their axis line.
#[must_use]
pub fn is_two_cones_co_axis(k: &dyn Kernel, a: usize, b: usize) -> bool {
    let (pa, da) = cone_base_point_and_axis(k, a).unwrap_or_default();
    let (pb, db) = cone_base_point_and_axis(k, b).unwrap_or_default();
    if points_equal(pa, pb, EQUAL_POINT) {
        is_parallel_to(da, db, EQUAL_VECTOR)
    } else {
        is_parallel_to(da, db, EQUAL_VECTOR) && is_parallel_to(sub(pa, pb), db, EQUAL_VECTOR)
    }
}

/// `isExteriorConeFace`: whether a cylinder or cone face's normal points away from
/// its axis base.
#[must_use]
pub fn is_exterior_cone_face(k: &dyn Kernel, face: usize) -> bool {
    let Some(c) = k.cone_info(face) else {
        return false;
    };
    let p = k.face_point(face);
    dot(sub(p, c.base), k.face_normal_at(face, p)) > 0.0
}

/// `isExteriorCylinderFace`: as for a cone.
#[must_use]
pub fn is_exterior_cylinder_face(k: &dyn Kernel, face: usize) -> bool {
    is_exterior_cone_face(k, face)
}

/// `isExteriorSphereFace`: whether a sphere face's normal points away from its
/// centre.
#[must_use]
pub fn is_exterior_sphere_face(k: &dyn Kernel, face: usize) -> bool {
    if !k.is_face_spherical(face) {
        return false;
    }
    let (centre, _) = k.sphere_info(face);
    let p = k.face_point(face);
    dot(sub(p, centre), k.face_normal_at(face, p)) > 0.0
}

/// `isExteriorTorusFace`: whether a torus face bulges outward, judged at its
/// reference point (or, where the normal there vanishes, at a point on its outer or
/// inner equator).
#[must_use]
pub fn is_exterior_torus_face(k: &dyn Kernel, face: usize) -> bool {
    let Some(t) = k.torus_info(face) else {
        return false;
    };
    let mut p = k.face_point(face);
    let mut n = k.face_normal_at(face, p);
    if length(n) < 1e-6 {
        let reference = if is_parallel_to([0.0, 0.0, 1.0], t.axis, EQUAL_VECTOR) {
            [0.0, 1.0, 0.0]
        } else {
            [0.0, 0.0, 1.0]
        };
        let d = cross(t.axis, reference);
        let ring = add(t.centre, scale(d, t.major));
        p = add(ring, scale(d, t.minor));
        if !k.check_position_on_face(p, face) {
            p = sub(ring, scale(d, t.minor));
        }
        n = k.face_normal_at(face, p);
    }
    let v = sub(p, t.centre);
    let along = dot(v, n);
    let dist = length(v);
    if t.minor >= 0.0 && t.major >= 0.0 && t.minor.abs() <= t.major.abs() {
        let reach = (t.major * t.major - t.minor * t.minor).sqrt();
        if reach - dist >= 1e-6 {
            return along > 0.0;
        }
    }
    along < 0.0
}

/// `isExteriorFace`: the exterior test of the face's surface type; false for other
/// surfaces.
#[must_use]
pub fn is_exterior_face(k: &dyn Kernel, face: usize) -> bool {
    match surface_type(k, face) {
        1 | 3 => is_exterior_cone_face(k, face),
        5 => is_exterior_torus_face(k, face),
        6 => is_exterior_sphere_face(k, face),
        _ => false,
    }
}

/// A rigid or mirroring transform: `p ↦ m·p + t`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    /// The linear part, row by row.
    pub m: [[f64; 3]; 3],
    /// The translation.
    pub t: V3,
}

impl Affine {
    /// The identity.
    #[must_use]
    pub fn identity() -> Self {
        Self {
            m: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            t: [0.0; 3],
        }
    }

    /// The rotation by `angle` (radians, right-handed) about the line through
    /// `centre` along `axis`.
    #[must_use]
    pub fn rotation(angle: f64, axis: V3, centre: V3) -> Self {
        let [x, y, z] = normalize(axis);
        let (s, c) = angle.sin_cos();
        let v = 1.0 - c;
        let m = [
            [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
            [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
            [z * x * v - y * s, z * y * v + x * s, c + z * z * v],
        ];
        let r = Self { m, t: [0.0; 3] };
        Self {
            m,
            t: sub(centre, r.vector(centre)),
        }
    }

    /// The mirror in the plane through `point` with `normal`.
    #[must_use]
    pub fn mirroring(point: V3, normal: V3) -> Self {
        let n = normalize(normal);
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, e) in row.iter_mut().enumerate() {
                *e = f64::from(u8::from(i == j)) - 2.0 * n[i] * n[j];
            }
        }
        Self {
            m,
            t: scale(n, 2.0 * dot(point, n)),
        }
    }

    /// The transform of a direction.
    #[must_use]
    pub fn vector(&self, v: V3) -> V3 {
        [dot(self.m[0], v), dot(self.m[1], v), dot(self.m[2], v)]
    }

    /// The transform of a point.
    #[must_use]
    pub fn point(&self, p: V3) -> V3 {
        add(self.vector(p), self.t)
    }

    /// The inverse; the linear part of every transform made here is orthogonal.
    #[must_use]
    pub fn inverse(&self) -> Self {
        let mut m = [[0.0; 3]; 3];
        for (i, row) in m.iter_mut().enumerate() {
            for (j, e) in row.iter_mut().enumerate() {
                *e = self.m[j][i];
            }
        }
        let r = Self { m, t: [0.0; 3] };
        Self {
            m,
            t: scale(r.vector(self.t), -1.0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vector_tests_use_unit_directions() {
        assert!(is_parallel_to(
            [2.0, 0.0, 0.0],
            [-5.0, 0.0, 0.0],
            EQUAL_VECTOR
        ));
        assert!(is_perpendicular_to(
            [0.0, 3.0, 0.0],
            [4.0, 0.0, 0.0],
            EQUAL_VECTOR
        ));
        assert!(is_codirectional_to([1.0, 1.0, 0.0], [3.0, 3.0, 0.0], 1e-6));
        assert!(!is_codirectional_to(
            [1.0, 1.0, 0.0],
            [-3.0, -3.0, 0.0],
            1e-6
        ));
        assert!(!biparallel([0.0; 3], [1.0, 0.0, 0.0], 1e-6));
    }

    #[test]
    fn two_lines_distance_covers_parallel_and_skew_lines() {
        let d = two_lines_distance(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 2.0, 0.0],
            [1.0, 0.0, 0.0],
        );
        assert!((d - 2.0).abs() < 1e-12);
        let d = two_lines_distance(
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 3.0],
            [0.0, 1.0, 0.0],
        );
        assert!((d - 3.0).abs() < 1e-12);
    }

    #[test]
    fn two_lines_meet_where_the_first_line_crosses_the_second_and_two_planes_meet_in_a_line() {
        let a = Line {
            point: [0.0, 0.0, 0.0],
            direction: [1.0, 0.0, 0.0],
        };
        let b = Line {
            point: [2.0, -3.0, 0.0],
            direction: [0.0, 1.0, 0.0],
        };
        let p = two_fr_line_intersection(Some(a), Some(b)).expect("meet");
        assert!(points_equal(p, [2.0, 0.0, 0.0], 1e-12));
        assert!(two_fr_line_intersection(Some(a), Some(a)).is_none());
        let floor = Plane {
            normal: [0.0, 0.0, 1.0],
            point: [0.0, 0.0, 1.0],
        };
        let wall = Plane {
            normal: [1.0, 0.0, 0.0],
            point: [4.0, 0.0, 0.0],
        };
        let l = two_fr_plane_intersection(Some(floor), Some(wall)).expect("line");
        assert!(points_equal(l.point, [4.0, 0.0, 1.0], 1e-12));
        assert!(vectors_equal(l.direction, [0.0, 1.0, 0.0], 1e-12));
    }

    #[test]
    fn line_plane_distance_needs_a_parallel_line() {
        let plane = Some(Plane {
            normal: [0.0, 0.0, 1.0],
            point: [0.0, 0.0, 1.0],
        });
        let line = Some(Line {
            point: [5.0, 5.0, 4.0],
            direction: [1.0, 0.0, 0.0],
        });
        assert!((line_plane_distance(line, plane) - 3.0).abs() < 1e-12);
        let tilted = Some(Line {
            point: [5.0, 5.0, 4.0],
            direction: normalize([1.0, 0.0, 1.0]),
        });
        assert_eq!(line_plane_distance(tilted, plane), 0.0);
    }
}
