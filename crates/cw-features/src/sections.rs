//! Planar strips between corresponding profile vertices, shared by sweeps and lofts.
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::copy_ops::Work;
use crate::error::FeatureError;
use crate::extrude::FeatureOperations;
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology, newell};
use cw_brep::BRepBody;
use cw_math::{Point3, Vector3};
use cw_topology::BodyId;

const INVALID: FeatureError =
    FeatureError::InternalValidation("the section planes cannot be joined");

/// Each ring has the same winding, with its normal pointing along the path.
/// A strip with consecutive coplanar quads forms a single face.
pub(crate) fn polygon(
    rings: &[Vec<Point3>],
    closed: bool,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    polygon_with_holes(rings, &[], closed, solid)
}

/// At each bend the two adjacent straight sections meet on the plane
/// bisecting their tangents. Projecting along the incoming tangent keeps
/// their widths unchanged on both sides.
pub(crate) fn stations(
    path: &crate::path_eval::PathEval,
    from: f64,
    to: f64,
    first: Vec<Point3>,
) -> Result<Vec<Vec<Point3>>, FeatureError> {
    let mut rings = vec![first];
    let mut s = 0.;
    for segment in &path.segments {
        s += segment.length;
        if s <= from {
            continue;
        }
        let (corner, incoming) = path.at(s.min(to)).ok_or(INVALID)?;
        let normal = if s >= to {
            incoming
        } else {
            let (_, outgoing) = path.at(s + 1e-8).ok_or(INVALID)?;
            incoming + outgoing
        };
        let d = incoming.dot(normal);
        if d <= 1e-10 {
            return Err(INVALID);
        }
        let ring = rings
            .last()
            .ok_or(INVALID)?
            .iter()
            .map(|p| *p + incoming * ((corner - *p).dot(normal) / d))
            .collect();
        rings.push(ring);
        if s >= to {
            break;
        }
    }
    Ok(rings)
}

fn strips(
    rings: &[Vec<Point3>],
    closed: bool,
    faces: &mut Vec<PlanarFace>,
) -> Result<(), FeatureError> {
    let first = rings.first().ok_or(INVALID)?;

    if rings.len() < 2
        || first.len() < if closed { 3 } else { 2 }
        || rings.iter().any(|s| s.len() != first.len())
    {
        return Err(INVALID);
    }

    for i in 0..first.len() - usize::from(!closed) {
        let j = (i + 1) % first.len();
        let mut start = 0;
        let mut previous = Vector3::ZERO;
        for (k, pair) in rings.windows(2).enumerate() {
            let quad = [pair[0][i], pair[0][j], pair[1][j], pair[1][i]];
            let n = newell(&quad).try_normalized().ok_or(INVALID)?;
            if (quad[2] - quad[0]).dot(n).abs() > 1e-7 {
                return Err(INVALID);
            }
            let finish = |from: usize, to: usize, normal| {
                let slice = &rings[from..=to];
                let points = slice
                    .iter()
                    .map(|r| r[j])
                    .chain(slice.iter().rev().map(|r| r[i]))
                    .collect();
                PlanarFace::polygon(normal, vec![points])
            };
            if k > 0 && (n - previous).length() > 1e-8 {
                faces.push(finish(start, k, previous));
                start = k;
            }
            if k + 2 == rings.len() {
                faces.push(finish(start, k + 1, n));
            }
            previous = n;
        }
    }
    Ok(())
}

pub(crate) fn polygon_with_holes(
    rings: &[Vec<Point3>],
    holes: &[Vec<Vec<Point3>>],
    closed: bool,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    let mut faces = Vec::new();
    strips(rings, closed, &mut faces)?;
    for hole in holes {
        strips(hole, true, &mut faces)?;
    }
    if solid && closed {
        for start in [true, false] {
            let cap = |strip: &[Vec<Point3>]| {
                if start {
                    strip[0].iter().rev().copied().collect()
                } else {
                    strip[strip.len() - 1].clone()
                }
            };
            let ring = cap(rings);
            let normal = newell(&ring).try_normalized().ok_or(INVALID)?;
            let mut loops = vec![ring];
            loops.extend(holes.iter().map(|hole| cap(hole)));
            faces.push(PlanarFace::polygon(normal, loops));
        }
    }
    let topo = build_topology(&[ShellSpec {
        faces,
        closed: closed && solid,
        void: false,
    }])?;
    Ok(BRepBody::from_built_topology(topo))
}

pub(crate) fn outcome(
    inputs: &InputSnapshot,
    body: &BRepBody,
    operation: FeatureOperations,
    participants: &[BodyId],
) -> Result<BodyOutcome, FeatureError> {
    let mut work = Work::new(inputs);
    work.apply(body, operation, participants)?;
    let mut outcome = work.outcome(&[]);
    outcome.new_component = operation == FeatureOperations::NewComponentFeatureOperation;
    Ok(outcome)
}

/// Circular section, with an optional inner radius, on a line or circular bend.
pub(crate) fn circular(
    (a, u): (Point3, Vector3),
    (b, v): (Point3, Vector3),
    bend: Option<(Point3, f64)>,
    radii: &[f64],
    full: bool,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    round_spans(
        &[RoundSpan {
            start: (a, u),
            end: (b, v),
            bend,
        }],
        radii,
        full,
        solid,
    )
}

struct RoundSpan {
    start: (Point3, Vector3),
    end: (Point3, Vector3),
    bend: Option<(Point3, f64)>,
}

/// Clip each segment in its own arc length. A smooth junction has a
/// single circular rim shared by the two adjacent analytic surfaces.
pub(crate) fn circular_chain(
    path: &crate::path_eval::PathEval,
    from: f64,
    to: f64,
    radii: &[f64],
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    use cw_geom::Curve3D;
    let mut spans: Vec<RoundSpan> = Vec::new();
    let mut offset = 0.;
    // For a closed two-sided extent the first half runs from the
    // negative distance to the seam and the second beyond it.
    for segment in path.segments.iter().chain(&path.segments) {
        if offset >= to {
            break;
        }
        let low = (from - offset).max(0.);
        let high = (to - offset).min(segment.length);
        offset += segment.length;
        if high - low <= 1e-10 {
            continue;
        }
        let bend = match &segment.curve {
            Curve3D::Line(_) => None,
            Curve3D::Arc(c) => Some((c.center(), c.radius())),
            Curve3D::Circle(c) => Some((c.center(), c.radius())),
            _ => return Err(INVALID),
        };
        let start = segment.at(low).ok_or(INVALID)?;
        let end = segment.at(high).ok_or(INVALID)?;
        if let Some(prev) = spans.last()
            && ((start.0 - prev.end.0).length() > 1e-6 || (start.1 - prev.end.1).length() > 1e-7)
        {
            return Err(INVALID);
        }
        // Consecutive trims of the same carrier form one face. This
        // also turns an arc chain covering a full turn into a closed torus.
        if let Some(last) = spans.last_mut() {
            let same = match (last.bend, bend) {
                (None, None) => true,
                (Some((a, r)), Some((b, s))) => {
                    (a - b).length() < 1e-8
                        && (r - s).abs() < 1e-8
                        && ((last.start.0 - a).normalized().cross(last.start.1)
                            - (start.0 - b).normalized().cross(start.1))
                        .length()
                            < 1e-7
                }
                _ => false,
            };
            if same {
                last.end = end;
                continue;
            }
        }
        spans.push(RoundSpan { start, end, bend });
    }
    let first = spans.first().ok_or(INVALID)?.start;
    let last = spans.last().ok_or(INVALID)?.end;
    let closed = (last.0 - first.0).length() < 1e-8;
    if closed && (last.1 - first.1).length() > 1e-7 {
        return Err(INVALID);
    }
    round_spans(&spans, radii, closed, solid)
}

fn round_spans(
    spans: &[RoundSpan],
    radii: &[f64],
    full: bool,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    use crate::brep_build::BodyBuilder;
    use cw_geom::{Cylinder, Plane, Surface, Torus};
    use cw_math::eval::SurfaceEvaluator;
    let (a, u) = spans.first().ok_or(INVALID)?.start;
    let (b, v) = spans.last().ok_or(INVALID)?.end;
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(full || solid, false)?;
    let mut first = Vec::new();
    let mut last = Vec::new();
    for (i, r) in radii.iter().copied().enumerate() {
        let inner = i != 0;
        let shell = if inner && full {
            builder.shell(true, true)?
        } else {
            shell
        };
        let mut first_edge = None;
        let mut previous = None;
        for (
            j,
            &RoundSpan {
                start: (a, u),
                end: (b, v),
                bend,
            },
        ) in spans.iter().enumerate()
        {
            let (surface, out, end_out) = if let Some((center, major)) = bend {
                if major <= r {
                    return Err(INVALID);
                }
                let out = (a - center).normalized();
                // Place the meridian seam in the unused part of the bend.
                // A rim on that seam has two valid angular parameter values.
                let end_out = (b - center).normalized();
                let axis = out.cross(u);
                // The longitude seam is opposite the reference vector.
                // The bisector of a half turn is the incoming tangent.
                let mid = if axis.dot(out.cross(end_out)) >= 0. {
                    out + end_out
                } else {
                    -(out + end_out)
                };
                let reference = mid.try_normalized().unwrap_or(u);
                let torus = Torus::with_reference(center, axis, major, r, reference, false)
                    .map_err(|_| INVALID)?;
                (Surface::Torus(torus), out, end_out)
            } else {
                let out = u.arbitrary_perpendicular().normalized();
                (
                    Surface::Cylinder(Cylinder::create(a, u, r).map_err(|_| INVALID)?),
                    out,
                    out,
                )
            };
            let point = a + out * r;
            let normal = surface
                .parameter_at_point(point)
                .and_then(|uv| surface.normal_at_parameter(uv))
                .map_err(|_| INVALID)?;
            let face = if full && spans.len() == 1 {
                builder.closed_face(shell, surface)?
            } else {
                let e0 = if let Some(edge) = previous {
                    edge
                } else {
                    let edge = builder.circle_through(a, u, point)?;
                    first_edge = Some(edge);
                    first.push(vec![(edge, inner)]);
                    edge
                };
                let e1 = if full && j + 1 == spans.len() {
                    first_edge.ok_or(INVALID)?
                } else {
                    builder.circle_through(b, v, b + end_out * r)?
                };
                if j + 1 == spans.len() {
                    last.push(vec![(e1, !inner)]);
                }
                previous = Some(e1);
                builder.face(shell, surface, &[vec![(e0, !inner)], vec![(e1, inner)]])?
            };
            if (normal.dot(out) < 0.) != inner {
                builder.reverse_face(face)?;
            }
        }
    }
    if !full && solid {
        for (p, n, loops) in [(a, -u, first), (b, v, last)] {
            builder.face(
                shell,
                Surface::Plane(Plane::create(p, n).map_err(|_| INVALID)?),
                &loops,
            )?;
        }
    }
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

pub(crate) fn round(
    a: Point3,
    r: f64,
    b: Point3,
    s: f64,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    use crate::brep_build::BodyBuilder;
    use cw_geom::{Cone, Surface};
    if solid {
        return cw_brep::TemporaryBRepManager::get()
            .create_cylinder_or_cone(a, r, b, s)
            .map_err(|_| INVALID);
    }
    let axis = (b - a).try_normalized().ok_or(INVALID)?;
    if (r - s).abs() < 1e-10 {
        return circular((a, axis), (b, axis), None, &[r], false, false);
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

/// Skin parallel circles with matching spline controls for the centre and rim.
pub(crate) fn round_skin(
    centers: &[Point3],
    axis: Vector3,
    points: &[Point3],
    knots: &[f64],
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    use crate::brep_build::BodyBuilder;
    use cw_geom::Surface;
    let (a, b) = (
        *centers.first().ok_or(INVALID)?,
        *centers.last().ok_or(INVALID)?,
    );
    let (p, q) = (
        *points.first().ok_or(INVALID)?,
        *points.last().ok_or(INVALID)?,
    );
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(solid, false)?;
    if (q - b).length() == 0. {
        // Each half has one contractible boundary, including the apex.
        let rim = [p, a - (p - a)];
        let sides = [builder.line(rim[0], b)?, builder.line(rim[1], b)?];
        let mut base = Vec::new();
        for i in 0..2 {
            let j = 1 - i;
            let arc = builder.arc(a, axis, rim[i], rim[j])?;
            base.push((arc, false));
            let surface = crate::revolve::round_loft_surface(
                centers,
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
            centers,
            axis,
            points,
            knots,
            std::f64::consts::TAU,
        )?;
        let lo = builder.circle_through(a, axis, p)?;
        let seam = rail(&mut builder, points, knots.len() - points.len() - 1, knots)?;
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

pub(crate) fn rail(
    builder: &mut crate::brep_build::BodyBuilder,
    points: &[Point3],
    degree: usize,
    knots: &[f64],
) -> Result<cw_topology::EdgeId, FeatureError> {
    let a = *points.first().ok_or(INVALID)?;
    let b = *points.last().ok_or(INVALID)?;
    if points.len() == 2 {
        return builder.line(a, b);
    }
    let curve = cw_nurbs::NurbsCurve3::create_non_rational(points, degree, knots, false)
        .map_err(|_| INVALID)?;
    let start = builder.vertex(a);
    let end = builder.vertex(b);
    builder.edge(cw_geom::Curve3D::Nurbs(curve), start, end)
}

/// Join corresponding corners with shared spline rails and ruled sides.
pub(crate) fn skin(
    controls: &[Vec<Point3>],
    degree: usize,
    knots: &[f64],
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    use cw_geom::Surface;
    use cw_nurbs::{NurbsSurface, NurbsSurfaceProperties as Props};
    const LINE: [f64; 4] = [0., 0., 1., 1.];
    let mut builder = crate::brep_build::BodyBuilder::new()?;
    let shell = builder.shell(solid, false)?;
    let n = controls.len();
    let mut rails = Vec::new();
    let mut a = Vec::new();
    let mut b = Vec::new();
    for points in controls {
        rails.push(rail(&mut builder, points, degree, knots)?);
        a.push(points[0]);
        b.push(points[points.len() - 1]);
    }
    let mut first = Vec::new();
    let mut last = Vec::new();
    for i in 0..n {
        let j = (i + 1) % n;
        let points: Vec<_> = controls[i].iter().chain(&controls[j]).copied().collect();
        let patch = NurbsSurface::create(
            1,
            degree,
            2,
            controls[0].len(),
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
        for (ring, normal, edges) in [(&a, -newell(&a), first), (&b, newell(&b), last)] {
            let plane =
                cw_geom::Plane::create(ring[0], normal.normalized()).map_err(|_| INVALID)?;
            builder.face(shell, Surface::Plane(plane), &[edges])?;
        }
    }
    Ok(BRepBody::from_built_topology(builder.finish()?))
}

pub(crate) fn angular_controls(mid: Vector3, axis: Vector3, angle: f64) -> [Vector3; 13] {
    const DEGREE: usize = 12;
    // Evaluate the centered Taylor series in Bernstein form by
    // Horner recursion. Multiplication by (2t-1) elevates the degree
    // by one with opposite signs for the left and right coefficients.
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
    arc
}
