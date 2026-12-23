//! The revolve feature of the validation library (§11.3) and the revolve helpers the
//! recogniser builds on: the axis a face turns about, the angle a set of faces
//! sweeps, and the tests that decide whether a face belongs to a revolve.
//!
//! An axis is a [`Line`]; a missing axis is `None`, which every test treats as a
//! failure. Angles are in radians.

use std::f64::consts::{PI, TAU};

use crate::fr_feature::{FrFeature, types};
use crate::recognition_geometry::{
    EQUAL_POINT, EQUAL_VECTOR, Kernel, Line, V3, angle_to, biparallel, circular_edge_definition,
    cone_base_point_and_axis, cross, curve_type, cylinder_radius, dot, elliptical_arc_center,
    is_exterior_face, is_line_on_plane, is_perpendicular_to, is_point_on_line, is_point_on_plane,
    length, line_direction, line_of_edge, line_plane_intersection, loop_center, next_face,
    normalize, plane_of, points_equal, sub, surface_type, two_lines_coaxis, vectors_equal,
};

/// Revolve operations.
pub mod operations {
    /// Join.
    pub const JOIN: i32 = 0;
    /// Cut.
    pub const CUT: i32 = 1;
}

/// The role a revolve's turned faces take.
pub mod roles {
    /// A side plane of a revolve by angle.
    pub const SIDE: i32 = 201;
    /// The second side-plane role.
    pub const SIDE_2: i32 = 202;
    /// A turned face of a join.
    pub const TURNED: i32 = 203;
    /// A turned face of a cut.
    pub const TURNED_2: i32 = 204;
}

/// A recognised revolve.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureRevolve {
    /// The feature base.
    pub base: FrFeature,
    /// The axis.
    pub axis: Option<Line>,
    /// The operation.
    pub operation: i32,
    /// The sweep angle.
    pub sweep_angle: f64,
    /// Whether the revolve turns a full revolution.
    pub full_revolution: bool,
    /// Whether the revolve lies on a curved face.
    pub on_curved_face: bool,
}

impl Default for FeatureRevolve {
    fn default() -> Self {
        Self::new()
    }
}

impl FeatureRevolve {
    /// A full join revolve with no axis and the next feature id.
    #[must_use]
    pub fn new() -> Self {
        Self {
            base: FrFeature::new(types::REVOLVE),
            axis: None,
            operation: operations::JOIN,
            sweep_angle: 0.0,
            full_revolution: true,
            on_curved_face: false,
        }
    }

    /// `setAxisLine`: the axis through `point` along `direction`.
    pub fn set_axis(&mut self, point: V3, direction: V3) {
        self.axis = Some(Line { point, direction });
    }

    /// `parameterize`: the revolve has nothing more to measure.
    #[must_use]
    pub fn parameterize(&self) -> bool {
        true
    }

    /// `validateFeature`: the turned faces (roles 203 and 204) share one axis and
    /// sweep an angle, and the side planes (roles 201 and 202) are planes.
    #[must_use]
    pub fn validate(&self, k: &dyn Kernel) -> bool {
        let mut turned = Vec::new();
        let mut sides = Vec::new();
        let mut axis_face = None;
        for (face, role) in &self.base.face_roles {
            if (roles::TURNED..=roles::TURNED_2).contains(role) {
                turned.push(*face);
            } else if (roles::SIDE..=roles::SIDE_2).contains(role) {
                sides.push(*face);
            }
            if axis_face.is_none() {
                let t = surface_type(k, *face);
                if t != 0 && t != 6 {
                    axis_face = Some(*face);
                }
            }
        }
        let Some(first) = turned.first() else {
            return false;
        };
        let Some(axis) = create_axis_line(k, axis_face.unwrap_or(*first)) else {
            return false;
        };
        let mut sweep = 0.0;
        let mut edge = None;
        if !sweep_angle_from_faces(k, &turned, Some(axis), &mut sweep, &mut edge) {
            return false;
        }
        for face in &turned {
            let ok = match surface_type(k, *face) {
                0 => is_cap_plane(k, *face, Some(axis)),
                6 => {
                    if !k.is_face_spherical(*face) {
                        return false;
                    }
                    is_point_on_line(k.sphere_info(*face).0, Some(axis))
                }
                _ => {
                    let Some(own) = create_axis_line(k, *face) else {
                        return false;
                    };
                    two_lines_coaxis(Some(axis), Some(own))
                }
            };
            if !ok {
                return false;
            }
        }
        sides.iter().all(|f| surface_type(k, *f) == 0)
    }
}

/// `createAxisLine`: the axis of a cap plane, cylinder, cone, torus or sphere.
#[must_use]
pub fn create_axis_line(k: &dyn Kernel, face: usize) -> Option<Line> {
    match surface_type(k, face) {
        0 => create_axis_line_for_cap_plane(k, face),
        1 | 3 => create_axis_line_for_cone(k, face),
        5 => create_axis_line_for_torus(k, face),
        6 => create_axis_line_for_sphere(k, face),
        _ => None,
    }
}

/// The edges of `face` whose curve type passes `keep`, in the face's order.
fn edges_of_type(k: &dyn Kernel, face: usize, keep: impl Fn(i32) -> bool) -> Vec<usize> {
    k.face_edges(face)
        .into_iter()
        .filter(|e| keep(curve_type(k, *e)))
        .collect()
}

/// `createAxisLineForCapPlane`: for a plane bounded by at most two straight edges
/// and otherwise only circles and arcs, the line through the first circle's centre
/// along the plane normal.
#[must_use]
pub fn create_axis_line_for_cap_plane(k: &dyn Kernel, face: usize) -> Option<Line> {
    let circles = edges_of_type(k, face, |t| t == 2);
    let arcs = edges_of_type(k, face, |t| t == 3);
    let lines = edges_of_type(k, face, |t| t < 2);
    if lines.len() >= 3 {
        return None;
    }
    let edges = k.face_edges(face);
    if circles.len() + arcs.len() + lines.len() != edges.len() {
        return None;
    }
    let normal = k.face_normal(face);
    let centre = edges
        .iter()
        .find(|e| k.is_edge_circular(**e))
        .and_then(|e| circular_edge_definition(k, *e))
        .map_or([0.0; 3], |(c, _, _)| c);
    Some(Line {
        point: centre,
        direction: normal,
    })
}

/// `createAxisLineForCone`: the base point and axis of a cylinder or cone.
#[must_use]
pub fn create_axis_line_for_cone(k: &dyn Kernel, face: usize) -> Option<Line> {
    let (point, direction) = cone_base_point_and_axis(k, face).unwrap_or(([0.0; 3], [0.0; 3]));
    Some(Line { point, direction })
}

/// `createAxisLineForTorus`: the centre and axis of a torus.
#[must_use]
pub fn create_axis_line_for_torus(k: &dyn Kernel, face: usize) -> Option<Line> {
    k.torus_info(face).map(|t| Line {
        point: t.centre,
        direction: t.axis,
    })
}

/// `createAxisLineForSphere`: the line through a sphere's centre along the direction
/// its bounding arcs or circles give, Z by default.
///
/// With arcs, the first whose neighbour plane passes through the centre decides: a
/// great-circle arc takes the direction of a straight edge of that plane through
/// the centre, a smaller one the plane normal. Without such an arc the largest arc
/// gives the direction from the centre to its centre, or its normal when the two
/// centres coincide; the largest arc counts only when it is not the first. Without
/// arcs the largest full circle decides the same way.
#[must_use]
pub fn create_axis_line_for_sphere(k: &dyn Kernel, face: usize) -> Option<Line> {
    if !k.is_face_spherical(face) {
        return None;
    }
    let (centre, radius) = k.sphere_info(face);
    let mut direction: V3 = [0.0, 0.0, 1.0];
    let arcs = edges_of_type(k, face, |t| t == 3);
    if arcs.is_empty() {
        let circles = edges_of_type(k, face, |t| t == 2);
        if !circles.is_empty() {
            let mut best = 0;
            let mut best_radius = 0.0;
            for (i, e) in circles.iter().enumerate() {
                let (_, _, r) = circular_edge_definition(k, *e)?;
                if r > best_radius {
                    best = i;
                    best_radius = r;
                }
            }
            let (c, n, _) = circular_edge_definition(k, circles[best])?;
            direction = if points_equal(c, centre, EQUAL_POINT) {
                n
            } else {
                sub(c, centre)
            };
            direction = normalize(direction);
        }
    } else {
        let mut best = 0;
        let mut best_radius = 0.0;
        let mut decided = false;
        for (i, e) in arcs.iter().enumerate() {
            let next = next_face(k, *e, face);
            let (_, _, r) = circular_edge_definition(k, *e).unwrap_or(([0.0; 3], [0.0; 3], 0.0));
            let plane = next.and_then(|f| plane_of(k, f));
            if is_point_on_plane(centre, plane) {
                if let Some(next) = next {
                    if radius.abs() - r <= 1e-6 {
                        for line in k.face_edges(next) {
                            if curve_type(k, line) == 1 {
                                let l = line_of_edge(k, line);
                                if is_point_on_line(centre, Some(l)) {
                                    direction = l.direction;
                                    break;
                                }
                            }
                        }
                    } else {
                        direction = k.face_normal(next);
                    }
                    decided = true;
                }
                break;
            }
            if r > best_radius {
                best = i;
                best_radius = r;
            }
        }
        if !decided && best != 0 {
            let (c, n, _) = circular_edge_definition(k, arcs[best])?;
            direction = if points_equal(centre, c, EQUAL_POINT) {
                n
            } else {
                sub(c, centre)
            };
            direction = normalize(direction);
        }
    }
    (length(direction) >= 1e-6).then_some(Line {
        point: centre,
        direction,
    })
}

/// `getArcCenter`: the centre of a circular edge.
#[must_use]
pub fn arc_center(k: &dyn Kernel, edge: usize) -> Option<V3> {
    circular_edge_definition(k, edge).map(|(c, _, _)| c)
}

/// `getArcRadius`: the radius of a circular edge.
#[must_use]
pub fn arc_radius(k: &dyn Kernel, edge: usize) -> Option<f64> {
    circular_edge_definition(k, edge).map(|(_, _, r)| r)
}

/// `getArcEdgesFromFace`: the circular arcs of a face.
#[must_use]
pub fn arc_edges_from_face(k: &dyn Kernel, face: usize) -> Vec<usize> {
    edges_of_type(k, face, |t| t == 3)
}

/// `getCircleEdgesFromFace`: the full circles of a face.
#[must_use]
pub fn circle_edges_from_face(k: &dyn Kernel, face: usize) -> Vec<usize> {
    edges_of_type(k, face, |t| t == 2)
}

/// `getLineEdgesFromFace`: the straight edges of a face.
#[must_use]
pub fn line_edges_from_face(k: &dyn Kernel, face: usize) -> Vec<usize> {
    edges_of_type(k, face, |t| t < 2)
}

/// `getUnknownEdgesFromFace`: the edges of a face whose curve has no type.
#[must_use]
pub fn unknown_edges_from_face(k: &dyn Kernel, face: usize) -> Vec<usize> {
    edges_of_type(k, face, |t| t == 7)
}

/// `getIntersection`: the shared end of two edges, tried from the first edge's start.
#[must_use]
pub fn intersection(k: &dyn Kernel, a: usize, b: usize) -> Option<V3> {
    let (s1, e1) = (k.edge_start(a), k.edge_end(a));
    let (s2, e2) = (k.edge_start(b), k.edge_end(b));
    if points_equal(s1, s2, EQUAL_POINT) || points_equal(s1, e2, EQUAL_POINT) {
        return Some(s1);
    }
    if points_equal(e1, s2, EQUAL_POINT) || points_equal(e1, e2, EQUAL_POINT) {
        return Some(e1);
    }
    None
}

/// `isRevolveEdge`: a circle or arc centred on the axis, square to it.
#[must_use]
pub fn is_revolve_edge(k: &dyn Kernel, edge: usize, axis: Option<Line>) -> bool {
    let Some(axis) = axis else {
        return false;
    };
    if !(2..4).contains(&curve_type(k, edge)) {
        return false;
    }
    circular_edge_definition(k, edge).is_some_and(|(c, n, _)| {
        is_point_on_line(c, Some(axis)) && biparallel(n, axis.direction, 1e-6)
    })
}

/// `getRevolveEdgesFromFace`: the revolve edges of a face about the axis.
#[must_use]
pub fn revolve_edges_from_face(k: &dyn Kernel, face: usize, axis: Option<Line>) -> Vec<usize> {
    k.face_edges(face)
        .into_iter()
        .filter(|e| is_revolve_edge(k, *e, axis))
        .collect()
}

/// The largest sweep of the arcs among `edges` and the arc that has it; a full circle
/// stops the search with a full turn and that circle.
fn largest_arc_sweep(k: &dyn Kernel, edges: &[usize]) -> (f64, Option<usize>) {
    let mut sweep = 0.0;
    let mut best = None;
    for e in edges {
        if curve_type(k, *e) != 3 {
            return (TAU, Some(*e));
        }
        let a = k.ellipse_arc_sweep_angle(*e);
        if a > sweep {
            sweep = a;
            best = Some(*e);
        }
    }
    (sweep, best)
}

/// `getSweepAngleFromCircularEdges`: the largest sweep among the edges, a full turn
/// at the first that is not an arc; false for no edges.
pub fn sweep_angle_from_circular_edges(
    k: &dyn Kernel,
    edges: &[usize],
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    if edges.is_empty() {
        return false;
    }
    let (s, e) = largest_arc_sweep(k, edges);
    *sweep = s;
    *edge = e;
    true
}

/// `getSweepAngleFromPlane`: the sweep of a plane's revolve edges; false without any.
pub fn sweep_angle_from_plane(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    let edges = revolve_edges_from_face(k, face, axis);
    if edges.is_empty() {
        return false;
    }
    let (s, e) = largest_arc_sweep(k, &edges);
    *sweep = s;
    *edge = e;
    true
}

/// `getSweepAngleFromConeFace`: the sweep of a cone's revolve edges, 0 without any.
pub fn sweep_angle_from_cone_face(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    if axis.is_none() {
        return false;
    }
    let edges = revolve_edges_from_face(k, face, axis);
    let (s, e) = largest_arc_sweep(k, &edges);
    *sweep = s;
    if e.is_some() {
        *edge = e;
    }
    true
}

/// `getSweepAngleFromCylinderFace`: the sweep of a cylinder's revolve edges, made a
/// full turn where the face's shape shows it is one.
///
/// An inner face turns a full revolution when its sweep is over π or none. An outer
/// face sweeping between π and a full turn is checked against the plane across its
/// largest arc when that plane is square to the axis: two straight edges of the
/// plane meeting the arc and ending at its centre keep the sweep; otherwise the
/// plane's area beyond the sector `r²·sweep/2` by more than 1e-6 makes it a full turn.
pub fn sweep_angle_from_cylinder_face(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    let Some(line) = axis else {
        return false;
    };
    let edges = revolve_edges_from_face(k, face, axis);
    let (mut s, best) = largest_arc_sweep(k, &edges);
    if !is_exterior_face(k, face) {
        if s - PI > 1e-6 || s <= 1e-6 {
            s = TAU;
        }
        *sweep = s;
        if best.is_some() {
            *edge = best;
        }
        return true;
    }
    let keep = |sweep: &mut f64, edge: &mut Option<usize>, s: f64| {
        *sweep = s;
        if best.is_some() {
            *edge = best;
        }
        true
    };
    if !(s - PI > 1e-6 && s - TAU < -1e-6) {
        return keep(sweep, edge, s);
    }
    let Some(arc) = best else {
        return keep(sweep, edge, s);
    };
    let Some(next) = next_face(k, arc, face) else {
        return keep(sweep, edge, s);
    };
    if surface_type(k, next) != 0 || !biparallel(k.face_normal(next), line.direction, 1e-6) {
        return keep(sweep, edge, s);
    }
    if let Some(centre) = elliptical_arc_center(k, arc) {
        let mut count = 0;
        for e in k.face_edges(next) {
            if curve_type(k, e) > 1 {
                continue;
            }
            let Some(shared) = intersection(k, arc, e) else {
                continue;
            };
            let mut other = k.edge_start(e);
            if points_equal(shared, other, EQUAL_POINT) {
                other = k.edge_end(e);
            }
            if points_equal(other, centre, EQUAL_POINT) {
                count += 1;
            }
        }
        if count == 2 {
            *sweep = s;
            *edge = best;
            return true;
        }
    }
    let area = k.face_area(next, 0.01);
    let r = cylinder_radius(k, face).unwrap_or(0.0);
    if area - r * r * s * 0.5 > 1e-6 {
        *sweep = TAU;
        *edge = best;
        return true;
    }
    keep(sweep, edge, s)
}

/// The angle two loop centres span about `centre`, measured towards the face point
/// `on`: the angle between the two directions, or a full turn less it when the face
/// lies the other way.
fn loops_sweep(centre: V3, on: V3, first: V3, second: V3) -> f64 {
    let towards = sub(centre, on);
    let a = sub(centre, first);
    let b = sub(centre, second);
    let angle = angle_to(a, b);
    if dot(cross(a, b), cross(a, towards)) < 0.0 {
        TAU - angle
    } else {
        angle
    }
}

/// The sweep of a turned face with no revolve edges, from its loops: a full turn with
/// fewer than two, the span of the two loop centres with two, none otherwise.
fn sweep_from_loops(k: &dyn Kernel, face: usize, centre: V3) -> Option<f64> {
    let loops = k.face_loops(face);
    match loops.len() {
        0 | 1 => Some(TAU),
        2 => {
            let first = loop_center(k, loops[0])?;
            let second = loop_center(k, loops[1])?;
            Some(loops_sweep(centre, k.face_point(face), first, second))
        }
        _ => None,
    }
}

/// `getSweepAngleFromSphereFace`: a full turn when no edge has a curve type; else the
/// sweep of the revolve edges; without them, for a sphere on the axis, the sweep its
/// loops span.
pub fn sweep_angle_from_sphere_face(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    if axis.is_none() {
        return false;
    }
    let all = k.face_edges(face);
    if all.iter().filter(|e| curve_type(k, **e) == 7).count() == all.len() {
        *sweep = TAU;
        return true;
    }
    let edges = revolve_edges_from_face(k, face, axis);
    if edges.is_empty() {
        if !two_lines_coaxis(create_axis_line(k, face), axis) {
            return false;
        }
        let (centre, _) = k.sphere_info(face);
        return sweep_from_loops(k, face, centre).is_some_and(|s| {
            *sweep = s;
            true
        });
    }
    let (s, e) = largest_arc_sweep(k, &edges);
    *sweep = s;
    if e.is_some() {
        *edge = e;
    }
    true
}

/// `getSweepAngleFromTorusFace`: a full turn with no edge when no edge has a curve
/// type; else the sweep of the revolve edges; without them, for a torus whose own
/// axis equals the axis, the sweep its loops span.
pub fn sweep_angle_from_torus_face(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    let Some(line) = axis else {
        return false;
    };
    let all = k.face_edges(face);
    if all.iter().filter(|e| curve_type(k, **e) == 7).count() == all.len() {
        *sweep = TAU;
        *edge = None;
        return true;
    }
    let edges = revolve_edges_from_face(k, face, axis);
    if edges.is_empty() {
        let Some(own) = create_axis_line(k, face) else {
            return false;
        };
        if !points_equal(own.point, line.point, EQUAL_POINT)
            || !vectors_equal(own.direction, line.direction, EQUAL_VECTOR)
        {
            return false;
        }
        let centre = k.torus_info(face).map_or([0.0; 3], |t| t.centre);
        return sweep_from_loops(k, face, centre).is_some_and(|s| {
            *sweep = s;
            true
        });
    }
    let (s, e) = largest_arc_sweep(k, &edges);
    *edge = e;
    *sweep = s;
    true
}

/// The sweep of one face by its surface type; false for a surface with no sweep rule.
fn sweep_of_face(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    match surface_type(k, face) {
        0 => sweep_angle_from_plane(k, face, axis, sweep, edge),
        1 => sweep_angle_from_cylinder_face(k, face, axis, sweep, edge),
        3 => sweep_angle_from_cone_face(k, face, axis, sweep, edge),
        5 => sweep_angle_from_torus_face(k, face, axis, sweep, edge),
        6 => sweep_angle_from_sphere_face(k, face, axis, sweep, edge),
        _ => false,
    }
}

/// `getSweepAngleFromRevolveFace`: the sweep of one turned face.
pub fn sweep_angle_from_revolve_face(
    k: &dyn Kernel,
    face: usize,
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    axis.is_some() && sweep_of_face(k, face, axis, sweep, edge)
}

/// `getSweepAngleFromFaces`: the largest sweep of the faces and the arc that gives it.
///
/// The value passed in is a hint: when it lies strictly between 1e-6 and a full turn
/// less 1e-6 and the faces sweep a full turn, the hint is kept. False when the faces
/// sweep less than 1e-6. The last face's sweep carries into a face whose rule leaves
/// it unchanged.
pub fn sweep_angle_from_faces(
    k: &dyn Kernel,
    faces: &[usize],
    axis: Option<Line>,
    sweep: &mut f64,
    edge: &mut Option<usize>,
) -> bool {
    if axis.is_none() {
        return false;
    }
    let mut hint = *sweep;
    if hint < 0.0 || hint - TAU > 1e-6 {
        hint = 0.0;
    }
    let mut best = 0.0;
    let mut best_edge = None;
    let mut each = 0.0;
    let mut each_edge = None;
    for face in faces {
        if sweep_of_face(k, *face, axis, &mut each, &mut each_edge) && each > best {
            best = each;
            if each_edge.is_some() {
                best_edge = each_edge;
            }
        }
    }
    if best < 1e-6 {
        return false;
    }
    if best - TAU > -1e-6 && hint > 1e-6 && hint - TAU < -1e-6 {
        best = hint;
    }
    if best_edge.is_some() {
        *edge = best_edge;
    }
    *sweep = best;
    true
}

/// `isArcWithRadiusEdge`: whether two straight edges of `face` run from the arc's
/// ends to its centre.
#[must_use]
pub fn is_arc_with_radius_edge(k: &dyn Kernel, arc: usize, face: usize) -> bool {
    let Some(centre) = elliptical_arc_center(k, arc) else {
        return false;
    };
    let mut count = 0;
    for e in k.face_edges(face) {
        if curve_type(k, e) >= 2 {
            continue;
        }
        let Some(shared) = intersection(k, arc, e) else {
            continue;
        };
        let mut other = k.edge_start(e);
        if points_equal(shared, other, EQUAL_POINT) {
            other = k.edge_end(e);
        }
        if points_equal(other, centre, EQUAL_POINT) {
            count += 1;
        }
    }
    count == 2
}

/// `isCapPlane`: a plane square to the axis.
#[must_use]
pub fn is_cap_plane(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    let Some(axis) = axis else {
        return false;
    };
    surface_type(k, face) == 0 && biparallel(k.face_normal(face), axis.direction, 1e-6)
}

/// The number of external loops of a face.
fn external_loops(k: &dyn Kernel, face: usize) -> u64 {
    k.face_loops(face)
        .into_iter()
        .filter(|l| k.loop_is_external(*l))
        .count() as u64
}

/// The test both completeness checks share once a face sweeps a full turn: fewer
/// than three external loops beyond the untyped edges, or an inner face.
fn full_turn_shape(k: &dyn Kernel, face: usize, loops: u64) -> bool {
    let unknown = unknown_edges_from_face(k, face).len() as u64;
    loops.wrapping_sub(unknown) < 3 || !is_exterior_face(k, face)
}

/// `isCompleteRevolveFace`: whether a face turns a full revolution about the axis.
#[must_use]
pub fn is_complete_revolve_face(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    let loops = external_loops(k, face);
    match surface_type(k, face) {
        1 | 3 if loops == 2 => return true,
        5 if loops < 2 => return true,
        6 if loops == 0 => return true,
        _ => {}
    }
    if axis.is_none() {
        return false;
    }
    let mut sweep = 0.0;
    let mut edge = None;
    if !sweep_of_face(k, face, axis, &mut sweep, &mut edge) || TAU - sweep > 1e-6 {
        return false;
    }
    full_turn_shape(k, face, loops)
}

/// `isEdgeOnRevolveFace`: a straight edge square to or along the axis, or an edge
/// between two faces whose other face turns about the axis.
#[must_use]
pub fn is_edge_on_revolve_face(
    k: &dyn Kernel,
    edge: usize,
    face: usize,
    axis: Option<Line>,
) -> bool {
    let Some(line) = axis else {
        return false;
    };
    if curve_type(k, edge) == 1 {
        let d = line_direction(k, edge).unwrap_or([0.0; 3]);
        if is_perpendicular_to(d, line.direction, EQUAL_VECTOR) {
            return true;
        }
        if two_lines_coaxis(Some(line_of_edge(k, edge)), axis) {
            return true;
        }
    }
    if k.edge_faces(edge).len() != 2 {
        return false;
    }
    next_face(k, edge, face)
        .and_then(|f| create_axis_line(k, f))
        .is_some_and(|own| two_lines_coaxis(Some(own), axis))
}

/// `isIntersectedFace`: an outer curved face with a concave edge on an inner loop.
#[must_use]
pub fn is_intersected_face(k: &dyn Kernel, face: usize) -> bool {
    if surface_type(k, face) == 0 || !is_exterior_face(k, face) {
        return false;
    }
    k.face_loops(face)
        .into_iter()
        .filter(|l| !k.loop_is_external(*l))
        .any(|l| k.loop_edges(l).into_iter().any(|e| k.is_edge_concave(e)))
}

/// Whether every vertex of `plane` lies on a revolve edge, the axis or a face turning
/// about it, and every typed edge lies on a revolve face.
fn plane_turns_about(k: &dyn Kernel, plane: usize, axis: Option<Line>) -> bool {
    let vertices_ok = k.face_vertices(plane).into_iter().all(|v| {
        is_vertex_on_revolve_edge(k, v, axis)
            || is_point_on_line(k.vertex_position(v), axis)
            || is_vertex_on_revolve_face(k, v, axis)
    });
    vertices_ok
        && k.face_edges(plane)
            .into_iter()
            .all(|e| curve_type(k, e) == 7 || is_edge_on_revolve_face(k, e, plane, axis))
}

/// `isOKToDeleteFace`: whether a cylinder or cone can leave the body as part of a
/// revolve. Other surfaces always can.
///
/// The two planes across the straight edges that meet the face's largest arc decide:
/// either one lying on the axis with all its vertices and edges on the revolve, or
/// the normals turning less than π across the face.
#[must_use]
pub fn is_ok_to_delete_face(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    if axis.is_none() {
        return false;
    }
    let t = surface_type(k, face);
    if t != 1 && t != 3 {
        return true;
    }
    let mut sweep = 0.0;
    let mut best = None;
    if !sweep_of_face(k, face, axis, &mut sweep, &mut best) {
        return true;
    }
    let Some(arc) = best else {
        return true;
    };
    let (s1, e1) = (k.edge_start(arc), k.edge_end(arc));
    let mut first: Option<usize> = None;
    let mut second: Option<usize> = None;
    for e in k.face_edges(face) {
        if curve_type(k, e) > 1 {
            continue;
        }
        let (s2, e2) = (k.edge_start(e), k.edge_end(e));
        let meets = points_equal(s2, s1, EQUAL_POINT)
            || points_equal(s2, e1, EQUAL_POINT)
            || points_equal(e2, s1, EQUAL_POINT)
            || points_equal(e2, e1, EQUAL_POINT);
        if !meets {
            continue;
        }
        let n = next_face(k, e, face);
        if first.is_some() {
            second = n;
            break;
        }
        first = n;
    }
    let (Some(a), Some(b)) = (first, second) else {
        return true;
    };
    if a == b || surface_type(k, a) != 0 || surface_type(k, b) != 0 {
        return true;
    }
    for plane in [a, b] {
        if is_line_on_plane(axis, plane_of(k, plane)) && plane_turns_about(k, plane, axis) {
            return true;
        }
    }
    let n0 = k.face_normal_at(face, k.face_point(face));
    let na = k.face_normal_at(a, k.face_point(a));
    let nb = k.face_normal_at(b, k.face_point(b));
    angle_to(na, n0) + angle_to(n0, nb) - PI < -1e-6
}

/// `isValidAngleRevolveFace`: a face that can leave the body, has no inner concave
/// edge and sweeps less than a full turn, or whose deciding edge is a full circle or
/// a closed arc.
#[must_use]
pub fn is_valid_angle_revolve_face(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    let t = surface_type(k, face);
    if t == 7 || t == 8 || !is_ok_to_delete_face(k, face, axis) || is_intersected_face(k, face) {
        return false;
    }
    if axis.is_none() {
        return false;
    }
    let mut sweep = 0.0;
    let mut edge = None;
    if !sweep_of_face(k, face, axis, &mut sweep, &mut edge) {
        return false;
    }
    (TAU - sweep).abs() > 1e-6
        || edge.is_some_and(|e| {
            curve_type(k, e) != 3 || (TAU - k.ellipse_arc_sweep_angle(e)).abs() <= 1e-6
        })
}

/// `isValidCapFace`: a plane square to the axis whose edges are all revolve edges or
/// straight edges through the point where the axis meets the plane.
#[must_use]
pub fn is_valid_cap_face(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    let Some(line) = axis else {
        return false;
    };
    if surface_type(k, face) != 0 || !biparallel(k.face_normal(face), line.direction, 1e-6) {
        return false;
    }
    k.face_edges(face).into_iter().all(|e| {
        if is_revolve_edge(k, e, axis) {
            return true;
        }
        if !k.is_edge_linear(e) {
            return false;
        }
        let Some(plane) = plane_of(k, face) else {
            return true;
        };
        let p = line_plane_intersection(axis, Some(plane)).unwrap_or([0.0; 3]);
        is_point_on_line(p, Some(line_of_edge(k, e)))
    })
}

/// `isValidFullRevolveFace`: a face that can leave the body, turns a full revolution
/// about the axis and has no inner concave edge. A plane must be square to the axis;
/// a cylinder must not be wider than a cylinder across one of its inner loops.
#[must_use]
pub fn is_valid_full_revolve_face(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    if !is_ok_to_delete_face(k, face, axis) {
        return false;
    }
    match surface_type(k, face) {
        0 => {
            let Some(line) = axis else {
                return false;
            };
            if !biparallel(k.face_normal(face), line.direction, 1e-6) {
                return false;
            }
        }
        1 => {
            let r = cylinder_radius(k, face).unwrap_or(0.0);
            for lp in k.face_loops(face) {
                if k.loop_is_external(lp) {
                    continue;
                }
                let Some(first) = k.loop_edges(lp).first().copied() else {
                    continue;
                };
                let Some(next) = next_face(k, first, face) else {
                    continue;
                };
                if surface_type(k, next) == 1 && r > cylinder_radius(k, next).unwrap_or(0.0) {
                    return false;
                }
            }
        }
        _ => {}
    }
    let loops = external_loops(k, face);
    let complete = match surface_type(k, face) {
        1 | 3 => loops == 2,
        5 => loops < 2,
        6 => loops == 0,
        _ => false,
    };
    if !complete {
        if axis.is_none() {
            return false;
        }
        let mut sweep = 0.0;
        let mut edge = None;
        if !sweep_of_face(k, face, axis, &mut sweep, &mut edge) || TAU - sweep > 1e-6 {
            return false;
        }
        if !full_turn_shape(k, face, loops) {
            return false;
        }
    }
    !is_intersected_face(k, face)
}

/// `isValidSidePlane`: a plane holding the axis whose vertices and edges all lie on
/// the revolve.
#[must_use]
pub fn is_valid_side_plane(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    axis.is_some()
        && surface_type(k, face) == 0
        && is_line_on_plane(axis, plane_of(k, face))
        && plane_turns_about(k, face, axis)
}

/// `isVertexOnRevolveEdge`: a vertex on a circle or arc about the axis.
#[must_use]
pub fn is_vertex_on_revolve_edge(k: &dyn Kernel, vertex: usize, axis: Option<Line>) -> bool {
    axis.is_some()
        && k.vertex_edges(vertex)
            .into_iter()
            .any(|e| is_revolve_edge(k, e, axis))
}

/// `isVertexOnRevolveFace`: a vertex on a face whose own axis is the axis.
#[must_use]
pub fn is_vertex_on_revolve_face(k: &dyn Kernel, vertex: usize, axis: Option<Line>) -> bool {
    if axis.is_none() {
        return false;
    }
    k.vertex_faces(vertex).into_iter().any(|f| {
        let own = match surface_type(k, f) {
            0 => create_axis_line_for_cap_plane(k, f),
            1 | 3 => create_axis_line_for_cone(k, f),
            5 => create_axis_line_for_torus(k, f),
            6 => create_axis_line_for_sphere(k, f),
            _ => return false,
        };
        own.is_some() && two_lines_coaxis(own, axis)
    })
}
