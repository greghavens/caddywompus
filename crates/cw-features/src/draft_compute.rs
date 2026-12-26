//! `draft_compute.rs`: fixed-plane and planar edge parting drafts.
//!
//! The pull plane gives the neutral plane and the pull direction `P` (the
//! plane's normal, or the outward normal of a planar pull face; a flipped
//! draft negates it). Every drafted face turns about the line where it
//! meets the neutral plane, so that a point of the face at height `h` along
//! `P` moves `-s·h·tan(a)` along the face's outward normal: a one-sided
//! draft (`s = 1`) leans every face the same way on both sides of the
//! plane, a two-sided or symmetric draft first splits the faces the neutral
//! plane crosses and leans each piece away from the plane (`s = 1` above
//! it with the along angle, `s = -1` below it with the against angle). A
//! plane face becomes the plane through its hinge line at the new angle; a
//! cylinder whose axis runs along `P` becomes the cone that keeps its
//! radius at the neutral plane. The relative angle mode adds the angle to
//! the angle the face already makes with the pull direction; the absolute
//! mode makes it the face's angle. A zero angle leaves its faces as they
//! are, and a non-planar pull face leaves the body unchanged.

use crate::draft::{DraftPartingCurve, MovingPartingLineDirections as Direction};
use cw_brep::BRepBody;
use cw_geom::Surface;
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId};

use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::component::Component;
use crate::draft::{DraftPlane, DraftRequestSides, FixedPlaneAngleModes};
use crate::error::FeatureError;
use crate::face_split::{Cut, split_face};

/// Below this a direction has no length.
const EPS: f64 = 1e-12;

/// What the draft compute reads.
#[derive(Clone, Debug)]
pub(crate) struct DraftRun {
    pub faces: Vec<FaceId>,
    pub plane: Option<DraftPlane>,
    pub chain: bool,
    pub flipped: bool,
    pub sides: DraftRequestSides,
    pub along: f64,
    pub against: f64,
    pub mode: FixedPlaneAngleModes,
    pub parting: Option<Parting>,
}

#[derive(Clone, Debug)]
pub(crate) struct Parting {
    pub chained: bool,
    pub curves: Vec<DraftPartingCurve>,
    pub moving: Option<Direction>,
    pub fixed: Vec<EdgeId>,
}

/// The neutral plane: a point of it and the unit pull direction.
#[derive(Clone, Copy, Debug)]
struct Neutral {
    point: Point3,
    pull: Vector3,
}

impl Neutral {
    fn height(&self, p: Point3) -> f64 {
        (p - self.point).dot(self.pull)
    }
}

fn failed(what: &'static str) -> FeatureError {
    FeatureError::InternalValidation(what)
}

/// The outward normal of a face at the surface point nearest `p`.
fn outward(body: &BRepBody, face: FaceId, p: Point3) -> Option<Vector3> {
    let surface = &body.face(face)?.surface;
    let n = surface.normal_at_point(p).ok()?.try_normalized()?;
    Some(if body.is_param_reversed(face) { -n } else { n })
}

/// The neutral plane the pull plane gives. `Ok(None)` for a pull face that
/// is not planar (the draft leaves the body unchanged).
fn neutral_plane(
    comp: &Component,
    inputs: &InputSnapshot,
    plane: DraftPlane,
    flipped: bool,
) -> Result<Option<Neutral>, FeatureError> {
    let (point, normal) = match plane {
        DraftPlane::ConstructionPlane(id) => {
            let p = comp
                .plane_geometry(id)
                .ok_or(failed("the pull plane does not resolve"))?;
            (p.origin(), p.unit_normal())
        }
        DraftPlane::BRepFace(face) => {
            let Some(body) = inputs
                .bodies()
                .iter()
                .find_map(|(_, b)| b.face(face).is_some().then_some(b))
            else {
                return Err(failed("the pull face does not resolve"));
            };
            let surface = &body
                .face(face)
                .ok_or(failed("the pull face does not resolve"))?
                .surface;
            let Surface::Plane(p) = surface else {
                return Ok(None);
            };
            let n = p.unit_normal();
            (
                p.origin(),
                if body.is_param_reversed(face) { -n } else { n },
            )
        }
    };
    let pull = normal
        .try_normalized()
        .ok_or(failed("the pull plane has no normal"))?;
    Ok(Some(Neutral {
        point,
        pull: if flipped { -pull } else { pull },
    }))
}

/// The surface face `face` takes when drafted by `angle` on side `s`.
/// `Ok(None)` when the face keeps its surface.
fn drafted_surface(
    body: &BRepBody,
    face: FaceId,
    neutral: Neutral,
    s: f64,
    angle: f64,
    mode: FixedPlaneAngleModes,
) -> Result<Option<Surface>, FeatureError> {
    if angle == 0.0 {
        return Ok(None);
    }
    let surface = &body
        .face(face)
        .ok_or(failed("a drafted face does not resolve"))?
        .surface;
    let probe =
        crate::tweak::face_probe(body, face).ok_or(failed("a drafted face cannot be read"))?;
    let n = outward(body, face, probe).ok_or(failed("a drafted face cannot be read"))?;
    let pull = neutral.pull;
    match surface {
        Surface::Plane(plane) => {
            let across = n - pull * n.dot(pull);
            let across = across.try_normalized().ok_or(FeatureError::RequestFailed(
                "the face is parallel to the pull plane",
            ))?;
            let theta = match mode {
                FixedPlaneAngleModes::FixedPlaneAbsoluteAngleMode => angle,
                FixedPlaneAngleModes::FixedPlaneRelativeAngleMode => {
                    (s * n.dot(pull)).clamp(-1.0, 1.0).asin() + angle
                }
            };
            let normal = across * theta.cos() + pull * (s * theta.sin());
            // The hinge: where the face's plane meets the neutral plane.
            let neutral_plane = cw_geom::Plane::create(neutral.point, pull)
                .map_err(|_| failed("the neutral plane cannot be built"))?;
            let hinge = plane
                .intersect_with_plane(&neutral_plane)
                .ok_or(failed("the face does not meet the neutral plane"))?;
            let out = cw_geom::Plane::create(hinge.origin(), normal)
                .map_err(|_| failed("the drafted plane cannot be built"))?;
            Ok(Some(Surface::Plane(out)))
        }
        Surface::Cylinder(cyl) => {
            let (origin, axis, radius) = cyl.get_data();
            let axis = axis
                .try_normalized()
                .ok_or(failed("the cylinder has no axis"))?;
            if axis.cross(pull).length() > 1e-9 {
                return Err(failed(
                    "the cylinder's axis does not run along the pull direction",
                ));
            }
            // Whether the outward normal points away from the axis.
            let foot = origin + axis * (probe - origin).dot(axis);
            let sigma = if n.dot(probe - foot) >= 0.0 {
                1.0
            } else {
                -1.0
            };
            let theta = angle;
            // The radius changes by `k` per unit height along the pull.
            let k = -sigma * s * theta.tan();
            if k.abs() < EPS {
                return Ok(None);
            }
            let centre = origin + axis * (neutral.point - origin).dot(axis);
            let grow = if k > 0.0 { pull } else { -pull };
            let cone = cw_geom::Cone::create(centre, grow, radius, k.abs().atan())
                .map_err(|_| failed("the drafted cone cannot be built"))?;
            Ok(Some(Surface::Cone(cone)))
        }
        _ => Err(failed("the face's surface cannot be drafted")),
    }
}

/// On an existing parting edge the pull plane supplies direction only.
/// A fixed line is its own hinge. A moving line leans about the opposite
/// end of the selected wall, or its explicitly held edge.
fn parting_changes(
    body: &BRepBody,
    faces: &[FaceId],
    pull: Vector3,
    run: &DraftRun,
    line: &Parting,
) -> Result<Vec<(FaceId, Surface)>, FeatureError> {
    let bad = FeatureError::RequestFailed("the parting selection needs edges of the drafted walls");
    let mut edges = Vec::new();
    let mut plane = None;
    for curve in &line.curves {
        let DraftPartingCurve::BRepEdge(e) = curve else {
            return Err(bad);
        };
        let edge = body.edge(*e).ok_or(bad.clone())?;
        for v in [edge.start, edge.end] {
            let point = body.vertex(v).ok_or(bad.clone())?.point;
            let hinge = plane.get_or_insert(Neutral { point, pull });
            if hinge.height(point).abs() > 1e-8 {
                return Err(bad);
            }
        }
        edges.push(*e);
    }
    let seam = plane.ok_or(bad.clone())?;
    let bounds_of = |face: FaceId| -> Result<Vec<_>, FeatureError> {
        let wall = body.face(face).ok_or(bad.clone())?;
        Ok(wall
            .loops
            .iter()
            .flat_map(|l| body.topology().loop_edges(*l))
            .collect())
    };
    let boundaries = faces
        .iter()
        .copied()
        .map(bounds_of)
        .collect::<Result<Vec<_>, _>>()?;
    let eligible = |edge: &EdgeId| boundaries.iter().any(|ring| ring.contains(edge));
    if !edges.iter().all(eligible) || !line.fixed.iter().all(eligible) {
        return Err(bad);
    }
    if line.chained {
        // Follow only the connected boundary within the parting plane.
        let mut next = 0;
        while next < edges.len() {
            let edge = body.edge(edges[next]).ok_or(bad.clone())?;
            next += 1;
            for v in [edge.start, edge.end] {
                for &candidate in &body.vertex(v).ok_or(bad.clone())?.edges {
                    if edges.contains(&candidate) || !eligible(&candidate) {
                        continue;
                    }
                    let other = body.edge(candidate).ok_or(bad.clone())?;
                    if [other.start, other.end].iter().all(|&id| {
                        body.vertex(id)
                            .is_some_and(|p| seam.height(p.point).abs() < 1e-8)
                    }) {
                        edges.push(candidate);
                    }
                }
            }
        }
    }
    let mut changes = Vec::new();
    for (&face, bounds) in faces.iter().zip(boundaries) {
        if !bounds.iter().any(|e| edges.contains(e)) {
            return Err(bad);
        }
        let mut far = 0f64;
        let mut held = None;
        for e in bounds {
            let edge = body.edge(e).ok_or(bad.clone())?;
            for v in [edge.start, edge.end] {
                let h = seam.height(body.vertex(v).ok_or(bad.clone())?.point);
                if h * far < -1e-10 {
                    return Err(bad);
                }
                if h.abs() > far.abs() {
                    far = h;
                }
                if line.fixed.contains(&e) {
                    if held.is_some_and(|prev: f64| (prev - h).abs() > 1e-8) {
                        return Err(bad);
                    }
                    held = Some(h);
                }
            }
        }
        if far.abs() < 1e-9 {
            return Err(bad);
        }
        let sign = far.signum();
        let (hinge, angle) = if let Some(direction) = line.moving {
            if matches!(direction, Direction::AngleAboveMovingPartingLineDirection) && sign < 0.
                || matches!(direction, Direction::AngleBelowMovingPartingLineDirection) && sign > 0.
            {
                continue;
            }
            (
                Neutral {
                    point: seam.point + pull * held.unwrap_or(far),
                    pull,
                },
                run.along,
            )
        } else {
            if sign < 0. && run.sides == DraftRequestSides::OneSide {
                return Err(FeatureError::RequestFailed(
                    "the selected walls require a symmetric or two-sided draft",
                ));
            }
            (seam, if sign > 0. { run.along } else { run.against })
        };
        if let Some(surface) = drafted_surface(body, face, hinge, sign, angle, run.mode)? {
            changes.push((face, surface));
        }
    }
    Ok(changes)
}

/// The draft compute on the captured bodies. `None` when no face resolves
/// (the handle-only model).
///
/// # Errors
/// Code 3 for a draft that turns the body inside out or a face parallel to
/// the pull plane; code 2 for a face or pull plane the compute cannot
/// follow.
pub(crate) fn plan_draft(
    comp: &Component,
    inputs: &InputSnapshot,
    run: &DraftRun,
    name: &str,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let groups = crate::thicken::chained_faces_by_owner(inputs, &run.faces, run.chain);
    if groups.is_empty() {
        return Ok(None);
    }
    let plane = run.plane.ok_or(FeatureError::NullArgument("plane"))?;
    let mut outcome = BodyOutcome::default();
    let Some(neutral) = neutral_plane(comp, inputs, plane, run.flipped)? else {
        for (owner, _) in groups {
            if let Some(body) = inputs.body(owner) {
                outcome.bodies.push((Some(owner), body.clone()));
            }
        }
        return Ok(Some(outcome));
    };
    for (owner, list) in groups {
        let Some(original) = inputs.body(owner) else {
            continue;
        };
        let mut body = original.clone();
        let changes = if let Some(line) = &run.parting {
            parting_changes(&body, &list, neutral.pull, run, line)?
        } else {
            // Each face with its side of the neutral plane.
            let mut pieces: Vec<(FaceId, f64)> = Vec::new();
            for face in list {
                if run.sides == DraftRequestSides::OneSide {
                    pieces.push((face, 1.0));
                    continue;
                }
                let cut = Cut {
                    surface: Surface::Plane(
                        cw_geom::Plane::create(neutral.point, neutral.pull)
                            .map_err(|_| failed("the neutral plane cannot be built"))?,
                    ),
                    bound: None,
                };
                match split_face(&body, face, &cut)? {
                    Some((split, front)) => {
                        body = split;
                        pieces.push((face, -1.0));
                        pieces.extend(front.into_iter().map(|f| (f, 1.0)));
                    }
                    None => {
                        let probe = crate::tweak::face_probe(&body, face)
                            .ok_or(failed("a drafted face cannot be read"))?;
                        let s = if neutral.height(probe) >= 0.0 {
                            1.0
                        } else {
                            -1.0
                        };
                        pieces.push((face, s));
                    }
                }
            }
            let mut changes = Vec::new();
            for (face, s) in pieces {
                let angle = if s > 0.0 { run.along } else { run.against };
                if let Some(surface) = drafted_surface(&body, face, neutral, s, angle, run.mode)? {
                    changes.push((face, surface));
                }
            }
            changes
        };
        let drafted = if changes.is_empty() {
            body
        } else {
            crate::tweak::tweak_faces(&body, &changes)
                .map_err(|e| crate::direct_edit::tweak_failure(e, name))?
        };
        outcome.bodies.push((Some(owner), drafted));
    }
    Ok(Some(outcome))
}
