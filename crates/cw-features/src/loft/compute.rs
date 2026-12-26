//! Free loft sections resolved in component coordinates.
use super::{
    Component, FeatureError, FeatureId, LoftEndCondition, LoftSectionEntity as Entity, LoftState,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::brep_build::BodyBuilder;
use crate::extrude::ProfileShape;
use crate::polyhedral::{face_loops, newell};
use crate::sections;
use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_geom::{Cone, Surface};
use cw_math::{Point3, Vector3};

const INVALID: FeatureError =
    FeatureError::InternalValidation("the loft sections cannot be joined");

enum Section {
    Ring(Vec<Point3>),
    Circle(Point3, Vector3, f64),
    Point(Point3),
}

fn resolve(c: &Component, e: &Entity) -> Option<Section> {
    match e {
        Entity::Profile(id) => {
            let g = c.profile(*id)?;
            match &g.shape {
                ProfileShape::Circle { center, radius } => Some(Section::Circle(
                    *center,
                    g.normal.try_normalized()?,
                    *radius,
                )),
                ProfileShape::Polygon {
                    points,
                    closed: true,
                } if points.len() >= 3 => Some(Section::Ring(points.clone())),
                _ => None,
            }
        }
        Entity::BRepFace(id) => {
            let (_, body) = c.face_owner(*id)?;
            let mut loops = face_loops(body.topology(), *id)?;
            if loops.len() == 1 && loops[0].len() >= 3 {
                Some(Section::Ring(loops.pop()?))
            } else {
                None
            }
        }
        Entity::SketchPoint(id) => c.sketch_point_position(*id).map(Section::Point),
        Entity::ConstructionPoint(id) => c.construction_point_position(*id).map(Section::Point),
        _ => None,
    }
}

fn round(a: Point3, r: f64, b: Point3, s: f64, solid: bool) -> Result<BRepBody, FeatureError> {
    if solid {
        return TemporaryBRepManager::get()
            .create_cylinder_or_cone(a, r, b, s)
            .map_err(|_| INVALID);
    }
    let axis = (b - a).try_normalized().ok_or(INVALID)?;
    if (r - s).abs() < 1e-10 {
        return sections::circular((a, axis), (b, axis), None, vec![r], false, false);
    }
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(false, false)?;
    let start = builder.circle(a, axis, r)?.0;
    let end = if s == 0. {
        let apex = builder.vertex(b);
        builder.degenerate_edge(apex)?
    } else {
        builder.circle(b, axis, s)?.0
    };
    let cone =
        Cone::create(a, axis, r, ((s - r) / (b - a).length()).atan()).map_err(|_| INVALID)?;
    builder.face(
        shell,
        Surface::Cone(cone),
        &[vec![(start, true)], vec![(end, false)]],
    )?;
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

/// Preserve cyclic order and choose the least displacement of corresponding corners.
fn align(rings: &mut [Vec<Point3>]) -> Result<(), FeatureError> {
    let direction = rings.last().ok_or(INVALID)?[0] - rings[0][0];
    for i in 0..rings.len() {
        if newell(&rings[i]).dot(direction) < 0. {
            rings[i].reverse();
        }
        if i != 0 {
            let score = |index: usize| {
                rings[i - 1]
                    .iter()
                    .zip(rings[i].iter().cycle().skip(index))
                    .map(|(p, q)| {
                        let d = *p - *q;
                        d.dot(d)
                    })
                    .sum::<f64>()
            };
            let best = (0..rings[i].len())
                .min_by(|a, b| score(*a).total_cmp(&score(*b)))
                .ok_or(INVALID)?;
            rings[i].rotate_left(best);
        }
    }
    Ok(())
}

pub(super) fn plan(
    comp: &Component,
    inputs: &InputSnapshot,
    state: &LoftState,
) -> Result<Option<BodyOutcome>, FeatureError> {
    if state.is_closed
        || !state.rails.is_empty()
        || state.sections.iter().any(|s| {
            !matches!(
                s.end_condition,
                LoftEndCondition::Free | LoftEndCondition::PointSharp
            )
        })
    {
        return Ok(None);
    }
    let Some(sections) = state
        .sections
        .iter()
        .map(|s| resolve(comp, &s.entity))
        .collect::<Option<Vec<_>>>()
    else {
        return Ok(None);
    };
    let solid = state.is_solid;
    let axial = |a: Point3, b: Point3, n: Vector3| {
        (b - a).length() > 1e-7 && (b - a).cross(n).length() < 1e-7
    };
    let body = match sections.as_slice() {
        [Section::Circle(a, n, r), Section::Circle(b, m, s)]
            if axial(*a, *b, *n) && axial(*a, *b, *m) =>
        {
            round(*a, *r, *b, *s, solid)?
        }
        [Section::Circle(a, n, r), Section::Point(b)]
        | [Section::Point(b), Section::Circle(a, n, r)]
            if axial(*a, *b, *n) =>
        {
            round(*a, *r, *b, 0., solid)?
        }
        [Section::Circle(center, n, r), Section::Ring(ring)]
        | [Section::Ring(ring), Section::Circle(center, n, r)]
            if ring.len() >= 4
                && newell(ring).normalized().cross(*n).length() < 1e-8
                && (ring[0] - *center).dot(*n).abs() > 1e-8 =>
        {
            transition(
                *center,
                *n,
                *r,
                ring,
                matches!(sections[0], Section::Circle(..)),
                solid,
            )?
        }
        [Section::Ring(a), Section::Ring(b)] if a.len() == b.len() => {
            let mut rings = [a.clone(), b.clone()];
            align(&mut rings)?;
            if (0..a.len()).any(|i| {
                let j = (i + 1) % a.len();
                let [x, y] = &rings;
                (x[j] - x[i]).cross(y[i] - x[i]).dot(y[j] - x[i]).abs() > 1e-9
            }) {
                patches(&rings, solid)?
            } else {
                sections::polygon(&rings, true, solid)?
            }
        }
        [Section::Ring(a), Section::Ring(m), Section::Ring(b)]
            if a.len() == b.len() && a.len() == m.len() =>
        {
            let mut rings = [a.clone(), m.clone(), b.clone()];
            align(&mut rings)?;
            patches(&rings, solid)?
        }
        [
            Section::Circle(a, n, r),
            Section::Circle(m, k, t),
            Section::Circle(b, l, s),
        ] if axial(*a, *b, *n)
            && axial(*a, *m, *k)
            && axial(*a, *b, *l)
            && (*m - *a).cross(*b - *a).length() < 1e-7 =>
        {
            circular_patch([*a, *m, *b], [*r, *t, *s], solid)?
        }
        _ => return Ok(None),
    };
    sections::outcome(inputs, &body, state.operation, &state.participant_bodies).map(Some)
}

pub(super) fn faces(comp: &mut Component, id: FeatureId, state: &LoftState) {
    let cap = |section: Option<&super::LoftSectionState>| {
        state.is_solid
            && section.is_some_and(|s| {
                !matches!(
                    s.entity,
                    Entity::ConstructionPoint(_) | Entity::SketchPoint(_)
                )
            })
    };
    comp.record_section_faces(
        id,
        state.operation,
        cap(state.sections.first()),
        cap(state.sections.last()),
    );
}

// A quadratic Bezier passes through its middle section at t=1/2.
fn control(a: Point3, m: Point3, b: Point3) -> Point3 {
    m + ((m - a) + (m - b)) * 0.5
}

const LINE: [f64; 4] = [0., 0., 1., 1.];
const QUADRATIC: [f64; 6] = [0., 0., 0., 1., 1., 1.];

fn rail(builder: &mut BodyBuilder, points: &[Point3]) -> Result<cw_topology::EdgeId, FeatureError> {
    use cw_geom::Curve3D;
    match points {
        [a, b] => builder.line(*a, *b),
        [a, _, b] => {
            let curve = cw_nurbs::NurbsCurve3::create_non_rational(points, 2, &QUADRATIC, false)
                .map_err(|_| INVALID)?;
            let start = builder.vertex(*a);
            let end = builder.vertex(*b);
            builder.edge(Curve3D::Nurbs(curve), start, end)
        }
        _ => Err(INVALID),
    }
}

/// One tensor product patch per side, with the same rail edge on both
/// adjoining faces. Two rings give ruled surfaces even for skew edges.
fn patches(rings: &[Vec<Point3>], solid: bool) -> Result<BRepBody, FeatureError> {
    use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties as Props};
    let a = &rings[0];
    let b = rings.last().ok_or(INVALID)?;
    let n = a.len();
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(solid, false)?;
    let knots = if rings.len() == 3 {
        &QUADRATIC[..]
    } else {
        &LINE[..]
    };
    let mut rails = Vec::new();
    let mut controls = Vec::new();
    for i in 0..n {
        let mut points = vec![a[i]];
        if rings.len() == 3 {
            points.push(control(a[i], rings[1][i], b[i]));
        }
        points.push(b[i]);
        rails.push(rail(&mut builder, &points)?);
        controls.push(points);
    }
    let mut first = Vec::new();
    let mut last = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let points: Vec<_> = controls[i].iter().chain(&controls[j]).copied().collect();
        let patch = NurbsSurface::create(
            1,
            rings.len() - 1,
            2,
            rings.len(),
            &points,
            &LINE,
            knots,
            &[],
            Props::OPEN,
            Props::OPEN,
        )
        .map_err(|_| INVALID)?;
        let lo = builder.line(a[i], a[j])?;
        let hi = builder.line(b[i], b[j])?;
        builder.face(
            shell,
            Surface::Nurbs(patch),
            &[vec![
                (lo, true),
                (rails[j], true),
                (hi, false),
                (rails[i], false),
            ]],
        )?;
        first.push((lo, false));
        last.push((hi, true));
    }
    if solid {
        first.reverse();
        for (ring, normal, edges) in [(a, -newell(a), first), (b, newell(b), last)] {
            let plane =
                cw_geom::Plane::create(ring[0], normal.normalized()).map_err(|_| INVALID)?;
            builder.face(shell, Surface::Plane(plane), &[edges])?;
        }
    }
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

fn circular_patch(
    centers: [Point3; 3],
    radii: [f64; 3],
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    let [a, _, b] = centers;
    let axis = (b - a).try_normalized().ok_or(INVALID)?;
    let out = axis.arbitrary_perpendicular().normalized();
    let [p, m, q] = std::array::from_fn(|i| centers[i] + out * radii[i]);
    let points = [p, control(p, m, q), q];
    let surface = crate::revolve::quadratic_revolution(a, axis, points)?;
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(solid, false)?;
    let seam = rail(&mut builder, &points)?;
    let lo = builder.circle_through(a, axis, p)?;
    let hi = builder.circle_through(b, axis, q)?;
    builder.face(
        shell,
        surface,
        &[vec![(lo, true), (seam, true), (hi, false), (seam, false)]],
    )?;
    if solid {
        for (point, normal, edge, forward) in [(a, -axis, lo, false), (b, axis, hi, true)] {
            let plane = cw_geom::Plane::create(point, normal).map_err(|_| INVALID)?;
            builder.face(shell, Surface::Plane(plane), &[vec![(edge, forward)]])?;
        }
    }
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

/// Match equal fractions of the circle's arc length and each polygon edge.
/// The boundary edges remain exact arcs. The surface uses a polynomial
/// representation of uniform angular motion so both rulings advance at
/// constant speed. For a quarter turn the degree 12 midpoint Taylor remainder is
/// below 8e-12 times the radius.
fn transition(
    center: Point3,
    normal: Vector3,
    radius: f64,
    polygon: &[Point3],
    circle_first: bool,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties as Props};
    const DEGREE: usize = 12;
    let mut points = polygon.to_vec();
    let n = points.len();
    let mut axis = normal;
    if (points[0] - center).dot(axis) < 0. {
        axis = -axis;
    }
    if newell(&points).dot(axis) < 0. {
        points.reverse();
    }
    let angle = std::f64::consts::TAU / n as f64;
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(solid, false)?;
    let mut circle = Vec::new();
    let mut seams = Vec::new();
    let first = points[0] - center;
    let radial = (first - axis * first.dot(axis))
        .try_normalized()
        .ok_or(INVALID)?
        * radius;
    for (i, p) in points.iter().enumerate() {
        let (s, c) = (angle * i as f64).sin_cos();
        let q = center + radial * c + axis.cross(radial) * s;
        circle.push(q);
        seams.push(builder.line(q, *p)?);
    }
    let mut base = Vec::new();
    let mut top = Vec::new();
    let mut knots = vec![0.; DEGREE + 1];
    knots.extend([1.; DEGREE + 1]);
    for i in 0..n {
        let j = (i + 1) % n;
        let lo = builder.arc(center, axis, circle[i], circle[j])?;
        let hi = builder.line(points[i], points[j])?;
        base.push((lo, false));
        top.push((hi, true));
        let mut controls = Vec::new();
        // Evaluate the centered Taylor series in Bernstein form by
        // Horner recursion. Multiplication by (2t-1) elevates the degree
        // by one with opposite signs for the left and right coefficients.
        let mid = ((circle[i] - center) + (circle[j] - center)).normalized() * radius;
        let mut arc = [mid; DEGREE + 1];
        for m in (1..=DEGREE).rev() {
            let degree = DEGREE + 1 - m;
            for k in (0..=degree).rev() {
                let t = k as f64 / degree as f64;
                let left = arc[k.saturating_sub(1)] * t;
                let right = arc[k] * (1. - t);
                arc[k] = mid + axis.cross(left - right) * (angle * 0.5 / m as f64);
            }
        }
        arc[0] = circle[i] - center;
        arc[DEGREE] = circle[j] - center;
        for (k, v) in arc.into_iter().enumerate() {
            controls.push(center + v);
            controls.push(points[i] + (points[j] - points[i]) * (k as f64 / DEGREE as f64));
        }
        let patch = NurbsSurface::create(
            DEGREE,
            1,
            DEGREE + 1,
            2,
            &controls,
            &knots,
            &LINE,
            &[],
            Props::OPEN,
            Props::OPEN,
        )
        .map_err(|_| INVALID)?;
        builder.face(
            shell,
            Surface::Nurbs(patch),
            &[vec![
                (lo, true),
                (seams[j], true),
                (hi, false),
                (seams[i], false),
            ]],
        )?;
    }
    if solid {
        base.reverse();
        let mut caps = [(center, -axis, base), (points[0], axis, top)];
        if !circle_first {
            caps.reverse();
        }
        for (p, normal, edges) in caps {
            builder.face(
                shell,
                Surface::Plane(cw_geom::Plane::create(p, normal).map_err(|_| INVALID)?),
                &[edges],
            )?;
        }
    }
    Ok(BRepBody::from_built_topology(builder.finish()?))
}
