//! Free loft sections resolved in component coordinates.
use super::{
    Component, FeatureError, FeatureId, LoftEndCondition, LoftSectionEntity as Entity, LoftState,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::brep_build::BodyBuilder;
use crate::extrude::ProfileShape;
use crate::polyhedral::{face_loops, newell};
use crate::sections;
use cw_brep::BRepBody;
use cw_geom::Surface;
use cw_math::{Point3, Vector3};

const INVALID: FeatureError =
    FeatureError::InternalValidation("the loft sections cannot be joined");

enum Section {
    Ring(Vec<Point3>),
    Open(Vec<Point3>),
    Circle(Point3, Vector3, f64),
    Point(Point3),
}

fn path_section(c: &Component, path: &super::Path) -> Option<Section> {
    use crate::path_eval::PathEval;
    use cw_geom::Curve3D;
    use cw_math::eval::CurveEvaluator;
    let path = PathEval::new(c, path)?;
    if let [segment] = path.segments.as_slice()
        && let Curve3D::Circle(circle) = &segment.curve
        && (segment.length - std::f64::consts::TAU * circle.radius()).abs() < 1e-8
    {
        return Some(Section::Circle(
            circle.center(),
            circle.normal(),
            circle.radius(),
        ));
    }
    let mut points: Vec<Point3> = Vec::new();
    for seg in path.segments {
        if !matches!(seg.curve, Curve3D::Line(_)) {
            return None;
        }
        let (a, b) = if seg.reversed {
            (seg.t1, seg.t0)
        } else {
            (seg.t0, seg.t1)
        };
        let start = seg.curve.evaluate(a, 0).ok()?.point;
        if let Some(last) = points.last() {
            if (start - *last).length() > 1e-7 {
                return None;
            }
        } else {
            points.push(start);
        }
        points.push(seg.curve.evaluate(b, 0).ok()?.point);
    }
    if (*points.last()? - points[0]).length() > 1e-7 {
        return Some(Section::Open(points));
    }
    points.pop();
    let normal = newell(&points).try_normalized()?;
    points
        .iter()
        .all(|p| (*p - points[0]).dot(normal).abs() < 1e-7)
        .then_some(Section::Ring(points))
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
        Entity::Path(p) => path_section(c, p),
        Entity::SketchCurve(id) => path_section(
            c,
            &super::Path::from_entities(vec![super::PathEntity::SketchCurve(*id)]),
        ),
        Entity::BRepEdge(id) => path_section(
            c,
            &super::Path::from_entities(vec![super::PathEntity::BRepEdge(*id)]),
        ),
        Entity::ProfileCollection(ids) if ids.len() == 1 => resolve(c, &Entity::Profile(ids[0])),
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

/// A straight guide through two section vertices chooses the cyclic
/// correspondence. Additional guides must preserve that same ordering.
fn guide_shift(
    c: &Component,
    rails: &[super::LoftRailState],
    a: &[Point3],
    b: &[Point3],
) -> Option<usize> {
    use super::{LoftRailEntity as Rail, Path, PathEntity};
    let mut shift = None;
    for rail in rails {
        if rail.is_center_line || rail.edge_condition != super::LoftRailEdgeConditions::G0 {
            return None;
        }
        let path = match &rail.entity {
            Rail::SketchCurve(id) => Path::from_entities(vec![PathEntity::SketchCurve(*id)]),
            Rail::BRepEdge(id) => Path::from_entities(vec![PathEntity::BRepEdge(*id)]),
            Rail::Path(p) => p.clone(),
            Rail::Profile(_) => return None,
        };
        let Section::Open(points) = path_section(c, &path)? else {
            return None;
        };
        let start = points[0];
        let axis = (*points.last()? - start).try_normalized()?;
        let t = |p: Point3| (p - start).dot(axis);
        if points
            .windows(2)
            .any(|pair| t(pair[1]) <= t(pair[0]) || (pair[1] - start).cross(axis).length() > 1e-7)
        {
            return None;
        }
        let index = |ring: &[Point3]| {
            ring.iter().position(|&p| {
                (p - start).cross(axis).length() < 1e-7
                    && t(p) >= -1e-7
                    && t(p) <= t(points[points.len() - 1]) + 1e-7
            })
        };
        let offset = (index(b)? + a.len() - index(a)?) % a.len();
        if shift.replace(offset).is_some_and(|v| v != offset) {
            return None;
        }
    }
    Some(shift.unwrap_or(0))
}

/// Triangular sides share one apex, without a collapsed end loop.
fn pointed(ring: &[Point3], tip: Point3, solid: bool) -> Result<BRepBody, FeatureError> {
    use crate::polyhedral::{PlanarFace, ShellSpec, build_topology};
    let mut base = ring.to_vec();
    let normal = newell(&base).try_normalized().ok_or(INVALID)?;
    let height = (tip - base[0]).dot(normal);
    if height.abs() < 1e-7 {
        return Err(INVALID);
    }
    if height < 0. {
        base.reverse();
    }
    let mut faces = Vec::new();
    for i in 0..base.len() {
        let triangle = vec![base[i], base[(i + 1) % base.len()], tip];
        let normal = newell(&triangle).try_normalized().ok_or(INVALID)?;
        faces.push(PlanarFace::polygon(normal, vec![triangle]));
    }
    if solid {
        base.reverse();
        faces.push(PlanarFace::polygon(newell(&base).normalized(), vec![base]));
    }
    let topo = build_topology(&[ShellSpec {
        faces,
        closed: solid,
        void: false,
    }])?;
    Ok(BRepBody::from_built_topology(topo))
}

pub(super) fn plan(
    comp: &Component,
    inputs: &InputSnapshot,
    state: &LoftState,
) -> Result<Option<BodyOutcome>, FeatureError> {
    if state.is_closed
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
    if !state.rails.is_empty()
        && !matches!(sections.as_slice(), [Section::Ring(_), Section::Ring(_)])
    {
        return Ok(None);
    }
    let solid = state.is_solid;
    let axial = |a: Point3, b: Point3, n: Vector3| {
        (b - a).length() > 1e-7 && (b - a).cross(n).length() < 1e-7
    };
    let body = match sections.as_slice() {
        [Section::Ring(ring), Section::Point(tip)] | [Section::Point(tip), Section::Ring(ring)] => {
            pointed(ring, *tip, solid)?
        }
        [Section::Circle(a, n, r), Section::Circle(b, m, s)]
            if axial(*a, *b, *n) && axial(*a, *b, *m) =>
        {
            sections::round(*a, *r, *b, *s, solid)?
        }
        [Section::Circle(a, n, r), Section::Circle(b, m, s)]
            if n.cross(*m).length() < 1e-8 && (*b - *a).dot(*n).abs() > 1e-7 =>
        {
            circular_patch(*n, (*a, *r), None, (*b, *s), solid)?
        }
        [Section::Circle(a, n, r), Section::Point(b)]
        | [Section::Point(b), Section::Circle(a, n, r)]
            if axial(*a, *b, *n) =>
        {
            sections::round(*a, *r, *b, 0., solid)?
        }
        [Section::Circle(a, n, r), Section::Point(b)]
        | [Section::Point(b), Section::Circle(a, n, r)]
            if (*b - *a).dot(*n).abs() > 1e-7 =>
        {
            circular_patch(*n, (*a, *r), None, (*b, 0.), solid)?
        }
        [Section::Circle(center, n, r), Section::Ring(ring)]
        | [Section::Ring(ring), Section::Circle(center, n, r)]
            if ring.len() >= 3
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
        [Section::Open(a), Section::Open(b)] if !solid && a.len() == b.len() => {
            let mut b = b.clone();
            let n = a.len() - 1;
            let cost = |i: usize| (a[0] - b[i]).length() + (a[n] - b[n - i]).length();
            if cost(n) < cost(0) {
                b.reverse();
            }
            sections::polygon(&[a.clone(), b], false, false)?
        }
        [Section::Ring(a), Section::Ring(b)] if a.len() == b.len() => {
            let mut rings = [a.clone(), b.clone()];
            align(&mut rings)?;
            let Some(shift) = guide_shift(comp, &state.rails, &rings[0], &rings[1]) else {
                return Ok(None);
            };
            rings[1].rotate_left(shift);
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
        ] if n.cross(*k).length() < 1e-8
            && n.cross(*l).length() < 1e-8
            && (*m - *a).dot(*n) * (*b - *m).dot(*n) > 1e-14 =>
        {
            // The quadratic height must travel in one direction. A reversal
            // folds the skin back over a cap. The radius must also stay
            // positive, including between the supplied sections.
            let mid = control(*a, *m, *b);
            let radial_control = 2. * t - 0.5 * (r + s);
            if (mid - *a).dot(*n) * (*b - mid).dot(*n) < 0. || radial_control <= -(r * s).sqrt() {
                return Ok(None);
            }
            circular_patch(*n, (*a, *r), Some((*m, *t)), (*b, *s), solid)?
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

fn patches(rings: &[Vec<Point3>], solid: bool) -> Result<BRepBody, FeatureError> {
    let a = &rings[0];
    let b = rings.last().ok_or(INVALID)?;
    let n = a.len();
    let knots = if rings.len() == 3 {
        &QUADRATIC[..]
    } else {
        &LINE[..]
    };
    let mut controls = Vec::new();
    for i in 0..n {
        let mut points = vec![a[i]];
        if rings.len() == 3 {
            points.push(control(a[i], rings[1][i], b[i]));
        }
        points.push(b[i]);
        controls.push(points);
    }
    sections::skin(&controls, rings.len() - 1, knots, solid)
}

fn circular_patch(
    normal: Vector3,
    (a, r): (Point3, f64),
    middle: Option<(Point3, f64)>,
    (b, s): (Point3, f64),
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    let axis = if (b - a).dot(normal) < 0. {
        -normal
    } else {
        normal
    };
    let out = axis.arbitrary_perpendicular().normalized();
    let (p, q) = (a + out * r, b + out * s);
    let mut centers = vec![a];
    let mut points = vec![p];
    let knots = if let Some((m, t)) = middle {
        centers.push(control(a, m, b));
        points.push(control(p, m + out * t, q));
        &QUADRATIC[..]
    } else {
        &LINE[..]
    };
    centers.push(b);
    points.push(q);
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(solid, false)?;
    if s == 0. {
        // Each half has one contractible boundary, including the apex.
        let rim = [p, a - out * r];
        let sides = [builder.line(rim[0], b)?, builder.line(rim[1], b)?];
        let mut base = Vec::new();
        for i in 0..2 {
            let j = 1 - i;
            let arc = builder.arc(a, axis, rim[i], rim[j])?;
            base.push((arc, false));
            let surface = crate::revolve::round_loft_surface(
                &centers,
                axis,
                &[rim[i], b],
                knots,
                std::f64::consts::PI,
            )?;
            builder.face(
                shell,
                surface,
                &[vec![(arc, true), (sides[j], true), (sides[i], false)]],
            )?;
        }
        if solid {
            let plane = cw_geom::Plane::create(a, -axis).map_err(|_| INVALID)?;
            base.reverse();
            builder.face(shell, Surface::Plane(plane), &[base])?;
        }
    } else {
        let surface = crate::revolve::round_loft_surface(
            &centers,
            axis,
            &points,
            knots,
            std::f64::consts::TAU,
        )?;
        let lo = builder.circle_through(a, axis, p)?;
        let seam = sections::rail(&mut builder, &points, points.len() - 1, knots)?;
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
    }
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

/// Match equal fractions of the circle's arc length and each polygon edge.
/// The boundary edges remain exact arcs. The surface uses a polynomial
/// representation of uniform angular motion so both rulings advance at
/// constant speed. For a third of a turn the degree 12 midpoint Taylor remainder is
/// below 3e-10 times the radius.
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
        let mid = ((circle[i] - center) + (circle[j] - center)).normalized() * radius;
        let mut arc = sections::angular_controls(mid, axis, angle);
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
