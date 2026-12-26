//! `split_compute.rs`: the split-body compute (M-Z §10.2).
//!
//! Each split body is cut by the tool into the part behind the tool and the
//! part in front of it:
//!
//! - a construction plane, a planar face or a planar sheet: behind is the
//!   side the plane's (the face's outward) normal points away from;
//! - a solid body: behind is inside the tool (against its outward normals);
//! - a cylindrical face or sheet: the infinite cylinder, behind is the side
//!   its face normals point away from;
//! - a sketch line: the plane through the line along the sketch normal,
//!   with normal `line direction × sketch normal`.
//!
//! A face or sheet that is not extended must cross the whole body: the cut
//! the infinite surface makes has to lie within the face, or the tool cannot
//! split the body. A tool that leaves the body whole on one side fails (no
//! intersection, code 3).
//!
//! The pieces behind the tool come first: the first keeps the split body's
//! identity, every further piece (behind, then in front) becomes a new body.
//! The tools stay as they are.

use cw_brep::{BRepBody, BooleanType, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_geom::{Curve3D, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{BodyId, FaceId};

use crate::body_ops::{BodyOutcome, InputSnapshot, boolean, extent, lumps};
use crate::component::Component;
use crate::error::FeatureError;
use crate::face_split;
use crate::split::{SplitTool, SplitToolSource};

/// What the tool cuts the body with.
#[derive(Clone, Debug)]
pub(crate) enum Cutter {
    /// The half-space behind the plane through `origin` with unit `normal`;
    /// `bound` is the outer loop of the face the plane came from when it was
    /// not extended (the cut must lie within it).
    HalfSpace {
        origin: Point3,
        normal: Vector3,
        bound: Option<Vec<Point3>>,
    },
    /// The inside of a solid (behind it when `inside_is_back`).
    Solid {
        body: Box<BRepBody>,
        inside_is_back: bool,
    },
}

fn no_split() -> FeatureError {
    FeatureError::RequestFailed("the splitting tool does not intersect the body")
}

fn unusable() -> FeatureError {
    FeatureError::InvalidArgument("the splitting tool cannot be used")
}

/// A unit vector perpendicular to `n`.
fn perpendicular(n: Vector3) -> Vector3 {
    let a = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    n.cross(a).normalized()
}

/// The solid half-space behind the plane, large enough to hold a body of
/// extent `(lo, hi)`.
fn half_space_box(
    origin: Point3,
    normal: Vector3,
    lo: Point3,
    hi: Point3,
) -> Result<BRepBody, FeatureError> {
    let size = 4.0 * (hi - lo).length().max(1.0) + (origin - lo).length() + (origin - hi).length();
    let center_mid = Point3::new(
        0.5 * (lo.x + hi.x),
        0.5 * (lo.y + hi.y),
        0.5 * (lo.z + hi.z),
    );
    // The body's centre projected onto the plane, then half a box behind it.
    let foot = center_mid - normal * (center_mid - origin).dot(normal);
    let center = foot - normal * (0.5 * size);
    let u = perpendicular(normal);
    let v = normal.cross(u);
    let obb = OrientedBoundingBox3D::create(center, u, v, size, size, size)
        .map_err(|_| FeatureError::InternalValidation("the half-space box cannot be built"))?;
    // The box's height runs along u × v = normal.
    TemporaryBRepManager::get()
        .create_box(&obb)
        .map_err(|_| FeatureError::InternalValidation("the half-space box cannot be built"))
}

/// An infinite cylinder, cut to cover a body of extent `(lo, hi)`.
fn long_cylinder(
    origin: Point3,
    axis: Vector3,
    radius: f64,
    lo: Point3,
    hi: Point3,
) -> Result<BRepBody, FeatureError> {
    let reach = (hi - lo).length() + (origin - lo).length().max((origin - hi).length()) + 1.0;
    let a = origin - axis * reach;
    let b = origin + axis * reach;
    TemporaryBRepManager::get()
        .create_cylinder_or_cone(a, radius, b, radius)
        .map_err(|_| FeatureError::InternalValidation("the tool cylinder cannot be built"))
}

/// The outward normal of a planar face (the plane normal, flipped for a
/// reversed face).
pub(crate) fn face_plane(body: &BRepBody, face: FaceId) -> Option<(Point3, Vector3)> {
    let f = body.face(face)?;
    let Surface::Plane(p) = &f.surface else {
        return None;
    };
    let n = p.normal().normalized();
    let n = if f.reversed { -n } else { n };
    Some((p.origin(), n))
}

/// The cutter of one face of `body`.
fn face_cutter(
    body: &BRepBody,
    face: FaceId,
    extended: bool,
    extent: (Point3, Point3),
) -> Result<Cutter, FeatureError> {
    let f = body.face(face).ok_or_else(unusable)?;
    match &f.surface {
        Surface::Plane(_) => {
            let (origin, normal) = face_plane(body, face).ok_or_else(unusable)?;
            let bound = if extended {
                None
            } else {
                Some(crate::body_ops::face_outer_polyline(body, face).ok_or_else(unusable)?)
            };
            Ok(Cutter::HalfSpace {
                origin,
                normal,
                bound,
            })
        }
        Surface::Cylinder(c) => {
            if !extended && !cylinder_face_is_whole(body, face) {
                return Err(no_split());
            }
            let axis = c.axis().normalized();
            Ok(Cutter::Solid {
                body: Box::new(long_cylinder(
                    c.origin(),
                    axis,
                    c.radius(),
                    extent.0,
                    extent.1,
                )?),
                inside_is_back: !f.reversed,
            })
        }
        _ => Err(FeatureError::InternalValidation(
            "a splitting surface of this kind is not settled here",
        )),
    }
}

/// Whether a cylindrical face goes all the way round (its loops are the two
/// end circles), which a non-extended tool needs to separate a body inside
/// its length.
fn cylinder_face_is_whole(body: &BRepBody, face: FaceId) -> bool {
    let Some(slot) = body.face_slot(face) else {
        return false;
    };
    let topo = body.topology();
    topo.face_loops(slot).iter().all(|l| {
        let coedges = topo.loop_coedges(*l);
        coedges.len() == 1
            && topo
                .coedge(coedges[0])
                .and_then(|c| topo.edge(c.edge))
                .is_some_and(|e| e.start == e.end)
    })
}

/// The cutters of a tool entity.
fn tool_cutter(
    comp: &Component,
    inputs: &InputSnapshot,
    tool: &SplitTool,
    extended: bool,
    extent: (Point3, Point3),
) -> Result<Option<Cutter>, FeatureError> {
    match tool {
        SplitTool::ConstructionPlane(plane) => {
            let Some(p) = comp.plane_geometry(*plane) else {
                return Ok(None);
            };
            Ok(Some(Cutter::HalfSpace {
                origin: p.origin(),
                normal: p.normal().normalized(),
                bound: None,
            }))
        }
        SplitTool::BRepBody(id) => {
            let Some(body) = inputs.body(*id) else {
                return Ok(None);
            };
            if crate::body_ops::is_solid_body(body) {
                return Ok(Some(Cutter::Solid {
                    body: Box::new(body.clone()),
                    inside_is_back: true,
                }));
            }
            // A sheet: one face of the sheet carries the surface.
            let faces = body.faces();
            let Some(&first) = faces.first() else {
                return Err(unusable());
            };
            if faces.len() > 1 {
                return Err(FeatureError::InternalValidation(
                    "a splitting sheet of several faces is not settled here",
                ));
            }
            face_cutter(body, first, extended, extent).map(Some)
        }
        SplitTool::BRepFace(face) => {
            let Some((_, body)) = comp.face_owner(*face) else {
                return Ok(None);
            };
            face_cutter(body, *face, extended, extent).map(Some)
        }
        SplitTool::SketchCurve(curve) => {
            let Some(geometry) = comp.sketch_curve_geometry(*curve) else {
                return Ok(None);
            };
            let Some(sketch_normal) = comp.sketch_curve_normal(*curve) else {
                return Ok(None);
            };
            match geometry {
                cw_geom::Curve3D::Line(line) => {
                    let a = line.start_point();
                    let d = (line.end_point() - a).normalized();
                    let normal = d.cross(sketch_normal).normalized();
                    Ok(Some(Cutter::HalfSpace {
                        origin: a,
                        normal,
                        bound: None,
                    }))
                }
                cw_geom::Curve3D::InfiniteLine(line) => {
                    let normal = line
                        .direction()
                        .normalized()
                        .cross(sketch_normal)
                        .normalized();
                    Ok(Some(Cutter::HalfSpace {
                        origin: line.origin(),
                        normal,
                        bound: None,
                    }))
                }
                cw_geom::Curve3D::Circle(c) => Ok(Some(Cutter::Solid {
                    body: Box::new(long_cylinder(
                        c.center(),
                        c.normal().normalized(),
                        c.radius(),
                        extent.0,
                        extent.1,
                    )?),
                    inside_is_back: true,
                })),
                _ => Err(FeatureError::InternalValidation(
                    "a splitting curve of this kind is not settled here",
                )),
            }
        }
        SplitTool::Profile(_) | SplitTool::ConstructionAxis(_) => Err(unusable()),
    }
}

/// Whether point `p` (on the plane of `polygon`) lies inside the polygon.
fn inside_polygon(p: Point3, polygon: &[Point3], normal: Vector3) -> bool {
    let u = perpendicular(normal);
    let v = normal.cross(u);
    let to2 = |q: Point3| ((q - p).dot(u), (q - p).dot(v));
    let mut inside = false;
    let n = polygon.len();
    for i in 0..n {
        let (x1, y1) = to2(polygon[i]);
        let (x2, y2) = to2(polygon[(i + 1) % n]);
        // A point on the boundary counts as inside.
        let cross = x1 * y2 - x2 * y1;
        if cross.abs() <= 1e-9 && x1 * x2 + y1 * y2 <= 1e-9 {
            return true;
        }
        if (y1 > 0.0) != (y2 > 0.0) {
            let x = x1 + (0.0 - y1) * (x2 - x1) / (y2 - y1);
            if x > 0.0 {
                inside = !inside;
            }
        }
    }
    inside
}

/// The vertices of the faces of `piece` that lie on the plane.
fn cut_vertices(piece: &BRepBody, origin: Point3, normal: Vector3) -> Vec<Point3> {
    let topo = piece.topology();
    let mut out = Vec::new();
    for f in piece.faces() {
        let Some((o, n)) = face_plane(piece, f) else {
            continue;
        };
        if n.cross(normal).length() > 1e-9 || (o - origin).dot(normal).abs() > 1e-9 {
            continue;
        }
        let Some(slot) = piece.face_slot(f) else {
            continue;
        };
        if let Some(loops) = crate::polyhedral::face_loops(topo, slot) {
            out.extend(loops.into_iter().flatten());
        }
    }
    out
}

/// Splits one body by one cutter: the pieces behind, then in front.
fn split_one(
    body: &BRepBody,
    cutter: &Cutter,
) -> Result<(Vec<BRepBody>, Vec<BRepBody>), FeatureError> {
    let (lo, hi) = extent(body);
    let (back, front) = match cutter {
        Cutter::HalfSpace {
            origin,
            normal,
            bound,
        } => {
            let half = half_space_box(*origin, *normal, lo, hi)?;
            let back = boolean(body, &half, BooleanType::Intersection)?;
            let front = boolean(body, &half, BooleanType::Difference)?;
            if let (Some(bound), Some(b)) = (bound, &back)
                && !cut_vertices(b, *origin, *normal)
                    .into_iter()
                    .all(|p| inside_polygon(p, bound, *normal))
            {
                return Err(no_split());
            }
            (back, front)
        }
        Cutter::Solid {
            body: tool,
            inside_is_back,
        } => {
            let inside = boolean(body, tool, BooleanType::Intersection)?;
            let outside = boolean(body, tool, BooleanType::Difference)?;
            if *inside_is_back {
                (inside, outside)
            } else {
                (outside, inside)
            }
        }
    };
    match (back, front) {
        (Some(b), Some(f)) => Ok((lumps(&b), lumps(&f))),
        _ => Err(no_split()),
    }
}

/// The split-body compute: `None` when a body or the tool has no registered
/// geometry (the handle-only model).
///
/// # Errors
/// Code 3 when the tool does not split a body or cannot be used; code 2
/// for a tool shape the kernel does not handle.
pub(crate) fn plan_split_body(
    comp: &Component,
    inputs: &InputSnapshot,
    bodies: &[BodyId],
    tool: &SplitToolSource,
    extended: bool,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let tool = match tool {
        SplitToolSource::Entity(t) => t,
        SplitToolSource::Collection(_) => return Err(unusable()),
    };
    let mut outcome = BodyOutcome::default();
    let mut fresh = Vec::new();
    for id in bodies {
        let Some(body) = inputs.body(*id) else {
            return Ok(None);
        };
        let Some(cutter) = tool_cutter(comp, inputs, tool, extended, extent(body))? else {
            return Ok(None);
        };
        let (back, front) = split_one(body, &cutter)?;
        for (i, piece) in back.into_iter().chain(front).enumerate() {
            if i == 0 {
                outcome.bodies.push((Some(*id), piece));
            } else {
                fresh.push(piece);
            }
        }
    }
    outcome.bodies.extend(fresh.into_iter().map(|b| (None, b)));
    Ok(Some(outcome))
}

// ---------------------------------------------------------------------------
// Split face
// ---------------------------------------------------------------------------

/// Whether `p`, seen from the axis of a circle through `center` with unit
/// `axis` and reference `reference`, lies within the arc from angle 0 to
/// `sweep` (counter-clockwise about the axis).
fn within_sweep(p: Point3, center: Point3, axis: Vector3, reference: Vector3, sweep: f64) -> bool {
    let w = p - center;
    let w = w - axis * w.dot(axis);
    if w.length() <= 1e-12 {
        return false;
    }
    let angle = crate::brep_build::ccw_angle(axis, reference, w);
    angle <= sweep + 1e-9 || angle >= std::f64::consts::TAU - 1e-9
}

/// The cut a straight tool curve from `a` to `b` makes when swept along
/// `along`: the plane through it, bounded (unless `extended`) by the strip
/// the segment sweeps.
fn swept_line<'a>(
    a: Point3,
    b: Point3,
    along: Vector3,
    extended: bool,
) -> Result<face_split::Cut<'a>, FeatureError> {
    let d = b - a;
    let normal = d.cross(along).try_normalized().ok_or_else(unusable)?;
    let plane = cw_geom::Plane::create(a, normal).map_err(|_| unusable())?;
    let bound: Option<Box<dyn Fn(Point3) -> bool + 'a>> = if extended {
        None
    } else {
        // The position across the strip: p − a = s·d + w·along.
        let (dd, da, aa) = (d.dot(d), d.dot(along), along.dot(along));
        let det = dd * aa - da * da;
        Some(Box::new(move |p: Point3| {
            let r = p - a;
            let (rd, ra) = (r.dot(d), r.dot(along));
            let s = (rd * aa - ra * da) / det;
            (-1e-9..=1.0 + 1e-9).contains(&s)
        }))
    };
    Ok(face_split::Cut {
        surface: Surface::Plane(plane),
        bound,
    })
}

/// The cut a circular tool curve makes when swept along its own axis: the
/// cylinder through it, bounded to the arc's sweep for an arc (unless
/// `extended`).
fn swept_circle<'a>(
    curve: &Curve3D,
    along: Vector3,
    extended: bool,
) -> Result<face_split::Cut<'a>, FeatureError> {
    let (center, axis, radius, arc) = match curve {
        Curve3D::Circle(c) => (c.center(), c.normal().normalized(), c.radius(), None),
        Curve3D::Arc(a) => (
            a.center(),
            a.normal().normalized(),
            a.radius(),
            Some((a.reference_vector(), a.sweep())),
        ),
        _ => return Err(unusable()),
    };
    if axis.cross(along.normalized()).length() > 1e-9 {
        return Err(FeatureError::InternalValidation(
            "a circle swept off its axis is not computed",
        ));
    }
    let cylinder = cw_geom::Cylinder::create(center, axis, radius).map_err(|_| unusable())?;
    let bound: Option<Box<dyn Fn(Point3) -> bool + 'a>> = match (arc, extended) {
        (Some((reference, sweep)), false) => Some(Box::new(move |p: Point3| {
            within_sweep(p, center, axis, reference, sweep)
        })),
        _ => None,
    };
    Ok(face_split::Cut {
        surface: Surface::Cylinder(cylinder),
        bound,
    })
}

/// The cut a tool curve makes when swept along `along`.
fn swept_curve<'a>(
    curve: &Curve3D,
    along: Vector3,
    extended: bool,
) -> Result<face_split::Cut<'a>, FeatureError> {
    match curve {
        Curve3D::Line(line) => swept_line(line.start_point(), line.end_point(), along, extended),
        Curve3D::InfiniteLine(line) => {
            swept_line(line.origin(), line.origin() + line.direction(), along, true)
        }
        Curve3D::Circle(_) | Curve3D::Arc(_) => swept_circle(curve, along, extended),
        _ => Err(FeatureError::InternalValidation(
            "a splitting curve of this kind is not computed",
        )),
    }
}

/// The geometry of a sketch curve and its sketch's normal.
fn sketch_curve(
    comp: &Component,
    curve: crate::loft::SketchCurveId,
) -> Option<(Curve3D, Option<Vector3>)> {
    let geometry = comp
        .sketch_curve_geometry(curve)
        .cloned()
        .or_else(|| crate::paths::registered_curve(&crate::loft::PathEntity::SketchCurve(curve)))?;
    Some((geometry, comp.sketch_curve_normal(curve)))
}

/// The bounded curves of the edges of a face (a face tool's contribution to
/// a projecting split).
fn face_edge_curves(body: &BRepBody, face: FaceId) -> Vec<Curve3D> {
    let Some(slot) = body.face_slot(face) else {
        return Vec::new();
    };
    let topo = body.topology();
    let mut out = Vec::new();
    for l in topo.face_loops(slot) {
        for c in topo.loop_coedges(*l) {
            let Some(edge) = topo.coedge(*c).and_then(|c| topo.edge(c.edge)) else {
                continue;
            };
            let Some(curve) = edge.curve.as_ref() else {
                continue;
            };
            let (Some(a), Some(b)) = (topo.vertex(edge.start), topo.vertex(edge.end)) else {
                continue;
            };
            let bounded = match curve {
                Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
                    crate::brep_build::line_curve(a.point, b.point).ok()
                }
                Curve3D::Circle(c) if edge.start == edge.end => Some(Curve3D::Circle(*c)),
                Curve3D::Circle(c) => {
                    let mid = edge
                        .parameter_range()
                        .and_then(|r| curve.evaluate(0.5 * (r.start + r.end), 0).ok())
                        .map(|d| d.point);
                    mid.and_then(|m| {
                        [c.normal(), -c.normal()].into_iter().find_map(|axis| {
                            let arc =
                                crate::brep_build::arc_curve(c.center(), axis, a.point, b.point)
                                    .ok()?;
                            let t = arc.parameter_at_point(m).ok()?;
                            let r = arc.parameter_range();
                            (t >= r.start - 1e-9 && t <= r.end + 1e-9).then_some(arc)
                        })
                    })
                }
                other => Some(other.clone()),
            };
            if let Some(b) = bounded {
                out.push(b);
            }
        }
    }
    out
}

/// The direction of a split face's direction entity.
fn direction_of(comp: &Component, direction: &crate::split::SplitFaceDirection) -> Option<Vector3> {
    use crate::split::SplitFaceDirection as D;
    match direction {
        D::BRepFace(f) => {
            let (_, body) = comp.face_owner(*f)?;
            face_plane(body, *f).map(|(_, n)| n)
        }
        D::BRepEdge(e) => {
            let (_, body) = comp.edge_owner(*e)?;
            let edge = body.edge(*e)?;
            let (a, b) = (
                body.topology().vertex(edge.start)?.point,
                body.topology().vertex(edge.end)?.point,
            );
            (b - a).try_normalized()
        }
        D::SketchLine(c) => match sketch_curve(comp, *c)?.0 {
            Curve3D::Line(l) => (l.end_point() - l.start_point()).try_normalized(),
            Curve3D::InfiniteLine(l) => l.direction().try_normalized(),
            _ => None,
        },
        D::ConstructionAxis(a) => comp.axis_geometry(*a)?.direction().try_normalized(),
        D::ConstructionPlane(p) => comp.plane_geometry(*p)?.normal().try_normalized(),
    }
}

/// The cuts of one tool entity for the face `target` of `owner`; `None`
/// when the tool's geometry is not registered (the handle-only model).
#[allow(clippy::too_many_arguments)]
fn face_cuts<'a>(
    comp: &'a Component,
    inputs: &'a InputSnapshot,
    tool: &SplitTool,
    extended: bool,
    split_type: crate::split::SplitFaceSplitTypes,
    direction: Option<Vector3>,
    owner: &BRepBody,
    target: FaceId,
) -> Result<Option<Vec<face_split::Cut<'a>>>, FeatureError> {
    use crate::split::SplitFaceSplitTypes as T;
    let tool_body = |id: BodyId| inputs.body(id);
    if split_type != T::SurfaceIntersectionSplitType {
        // The tool curves are swept onto the face: along the direction, or
        // along the face's own normal (a planar face) for the closest point.
        let along = match split_type {
            T::AlongVectorSplitType => direction.ok_or_else(unusable)?,
            _ => match face_plane(owner, target) {
                Some((_, n)) => n,
                None => {
                    return Err(FeatureError::InternalValidation(
                        "a closest-point split of a curved face is not computed",
                    ));
                }
            },
        };
        let curves: Vec<Curve3D> = match tool {
            SplitTool::SketchCurve(c) => match sketch_curve(comp, *c) {
                Some((g, _)) => vec![g],
                None => return Ok(None),
            },
            SplitTool::BRepFace(f) => match comp.face_owner(*f) {
                Some((_, b)) => face_edge_curves(b, *f),
                None => return Ok(None),
            },
            SplitTool::BRepBody(id) => match tool_body(*id) {
                Some(b) => b
                    .faces()
                    .into_iter()
                    .flat_map(|f| face_edge_curves(b, f))
                    .collect(),
                None => return Ok(None),
            },
            SplitTool::ConstructionPlane(_) => {
                return Err(FeatureError::InternalValidation(
                    "a construction plane does not project",
                ));
            }
            SplitTool::Profile(_) | SplitTool::ConstructionAxis(_) => return Err(unusable()),
        };
        return curves
            .iter()
            .map(|c| swept_curve(c, along, extended))
            .collect::<Result<Vec<_>, _>>()
            .map(Some);
    }
    match tool {
        SplitTool::ConstructionPlane(plane) => Ok(comp.plane_geometry(*plane).map(|p| {
            vec![face_split::Cut {
                surface: Surface::Plane(*p),
                bound: None,
            }]
        })),
        SplitTool::BRepFace(f) => {
            let Some((_, body)) = comp.face_owner(*f) else {
                return Ok(None);
            };
            let surface = body.face(*f).ok_or_else(unusable)?.surface.clone();
            let face = *f;
            let bound: Option<Box<dyn Fn(Point3) -> bool + 'a>> = if extended {
                None
            } else {
                Some(Box::new(move |p| face_split::within_face(body, face, p)))
            };
            Ok(Some(vec![face_split::Cut { surface, bound }]))
        }
        SplitTool::BRepBody(id) => {
            let Some(body) = tool_body(*id) else {
                return Ok(None);
            };
            // A solid cuts along its faces; a sheet along its faces, which
            // an extended tool carries on beyond.
            let solid = crate::body_ops::is_solid_body(body);
            let mut cuts = Vec::new();
            for f in body.faces() {
                let surface = body.face(f).ok_or_else(unusable)?.surface.clone();
                let bound: Option<Box<dyn Fn(Point3) -> bool + 'a>> = if extended && !solid {
                    None
                } else {
                    Some(Box::new(move |p| face_split::within_face(body, f, p)))
                };
                cuts.push(face_split::Cut { surface, bound });
            }
            Ok(Some(cuts))
        }
        SplitTool::SketchCurve(c) => {
            let Some((geometry, Some(along))) = sketch_curve(comp, *c) else {
                return Ok(None);
            };
            Ok(Some(vec![swept_curve(&geometry, along, extended)?]))
        }
        SplitTool::Profile(_) | SplitTool::ConstructionAxis(_) => Err(unusable()),
    }
}

/// The split face compute: every face is cut by every tool entity in turn
/// (the pieces made by one cut are cut by the next); the piece of a face
/// behind each cut keeps the face. Each body whose faces were split is the
/// result. `None` when no face resolves.
///
/// # Errors
/// Code 3 when no face is divided; code 2 for a tool or face the compute
/// cannot cut.
pub(crate) fn plan_split_face(
    comp: &Component,
    inputs: &InputSnapshot,
    faces: &[FaceId],
    tool: &SplitToolSource,
    extended: bool,
    split_type: crate::split::SplitFaceSplitTypes,
    direction: Option<&crate::split::SplitFaceDirection>,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let groups = crate::surface_ops::faces_by_owner(inputs, faces);
    if groups.is_empty() {
        return Ok(None);
    }
    let tools: Vec<SplitTool> = match tool {
        SplitToolSource::Entity(t) => vec![*t],
        SplitToolSource::Collection(items) => items.clone(),
    };
    let along = match direction {
        Some(d) => match direction_of(comp, d) {
            Some(v) => Some(v),
            None => return Ok(None),
        },
        None => None,
    };
    let mut outcome = BodyOutcome::default();
    let mut divided = false;
    for (owner, list) in groups {
        let Some(original) = inputs.body(owner) else {
            continue;
        };
        let mut body = original.clone();
        for face in list {
            let mut pieces = vec![face];
            for t in &tools {
                let Some(cuts) =
                    face_cuts(comp, inputs, t, extended, split_type, along, original, face)?
                else {
                    return Ok(None);
                };
                for cut in &cuts {
                    let mut k = 0;
                    while k < pieces.len() {
                        if let Some((split, made)) = face_split::split_face(&body, pieces[k], cut)?
                        {
                            body = split;
                            pieces.extend(made);
                            divided = true;
                        }
                        k += 1;
                    }
                }
            }
        }
        outcome.bodies.push((Some(owner), body));
    }
    if !divided {
        return Err(no_split());
    }
    Ok(Some(outcome))
}
#[cfg(test)]
mod tests {
    use super::*;

    fn std_box() -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 1.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            4.0,
            4.0,
            2.0,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    fn cylinder(cx: f64, z0: f64, z1: f64) -> BRepBody {
        TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::new(cx, 0.0, z0), 1.0, Point3::new(cx, 0.0, z1), 1.0)
            .unwrap()
    }

    fn volume(b: &BRepBody) -> f64 {
        crate::body_ops::measure(b).unwrap().volume
    }

    /// The reference: the bottom disk of a radius-1 cylinder standing on
    /// z = 1 at x = 5, extended, splits the box into two volume-16 bodies,
    /// the upper one first (the disk faces down).
    #[test]
    fn an_extended_disk_face_splits_upper_piece_first() {
        let body = std_box();
        let tool = cylinder(5.0, 1.0, 2.0);
        let bottom = tool
            .faces()
            .into_iter()
            .find(|f| face_plane(&tool, *f).is_some_and(|(_, n)| n.z < -0.5))
            .unwrap();
        let cutter = face_cutter(&tool, bottom, true, extent(&body)).unwrap();
        let (back, front) = split_one(&body, &cutter).unwrap();
        assert_eq!((back.len(), front.len()), (1, 1));
        assert!((volume(&back[0]) - 16.0).abs() < 1e-9);
        assert!(extent(&back[0]).0.z > 0.5, "the upper half comes first");
        assert!((volume(&front[0]) - 16.0).abs() < 1e-9);
        // Not extended, the disk does not reach across the box: no split.
        let cutter = face_cutter(&tool, bottom, false, extent(&body)).unwrap();
        assert!(split_one(&body, &cutter).is_err());
    }

    /// An extended cylindrical face splits like the solid it bounds.
    #[test]
    fn an_extended_cylinder_face_splits_like_its_solid() {
        let body = std_box();
        let tool = cylinder(0.0, 0.0, 3.0);
        let side = tool
            .faces()
            .into_iter()
            .find(|f| matches!(tool.face(*f).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        let cutter = face_cutter(&tool, side, true, extent(&body)).unwrap();
        let (back, front) = split_one(&body, &cutter).unwrap();
        let pi = std::f64::consts::PI;
        assert!((volume(&back[0]) - 2.0 * pi).abs() < 1e-9);
        assert!((volume(&front[0]) - (32.0 - 2.0 * pi)).abs() < 1e-9);
    }
}
