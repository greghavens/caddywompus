//! The solids an extrude sweeps (§5): one tool per side, then the two sides
//! combined.
//!
//! A side tool sweeps the profile along its unit direction. Its section at
//! distance `z` is the profile offset outward by `z·tan(taper)` (polygon
//! corners stay sharp: neighbouring offset lines are extended until they
//! meet). A thin side sweeps the wall between two offsets of that section
//! instead of the whole region. The tool ends square at its reach, or on an
//! oblique termination plane.
//!
//! Polygon tools are planar solids: two sides are combined with the planar
//! Boolean of [`crate::csg`]. Circular tools are built directly from their
//! cylinders, cones and caps, with analytic volumes and face areas.

use cw_geom::{Cone, Curve3D, Cylinder, Ellipse3D, Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, Topology};

use crate::brep_build::BodyBuilder;
use crate::csg::{CsgOp, csg, faces_polygons, polygons_to_solid};
use crate::error::FeatureError;
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology_with_edges, face_loops, newell};

/// The distance under which a side sweeps nothing (cm).
pub(crate) const NO_TOOL: f64 = 1e-6;

/// One side of an extrude, settled.
#[derive(Clone, Debug)]
pub(crate) struct SideTool {
    /// The unit travel direction.
    pub dir: Vector3,
    /// The reach along the direction (cm, positive).
    pub reach: f64,
    /// An oblique termination plane; `None` ends the tool square at its reach.
    pub end_plane: Option<Plane>,
    /// The taper (rad; positive widens the section along the travel).
    pub taper: f64,
    /// The thin wall's `(inner, outer)` offsets along the section's outward
    /// normal; `None` for a solid side.
    pub wall: Option<(f64, f64)>,
}

/// The cross-section an extrude sweeps.
#[derive(Clone, Debug)]
pub(crate) enum Section {
    /// A circle about `center`, perpendicular to the travel.
    Circle { center: Point3, radius: f64 },
    /// A closed polygon, perpendicular to the travel.
    Polygon { points: Vec<Point3> },
}

/// A built extrude solid.
#[derive(Clone, Debug)]
pub(crate) struct Built {
    /// The topology.
    pub topology: Topology,
    /// The enclosed volume (cm³).
    pub volume: f64,
    /// The area of every face (cm²).
    pub face_areas: Vec<(FaceId, f64)>,
    /// The caps nearest the profile plane.
    pub start_faces: Vec<FaceId>,
    /// The far caps.
    pub end_faces: Vec<FaceId>,
    /// Every other face.
    pub side_faces: Vec<FaceId>,
    /// For a thin circle: the outer and inner radius at the profile plane.
    pub radii: Vec<f64>,
}

/// How two side tools combine.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Combine {
    /// The tools run in opposite directions: their union.
    Union,
    /// The tools run the same way: the first minus the second.
    Subtract,
}

fn failed(what: &'static str) -> FeatureError {
    FeatureError::InternalValidation(what)
}

/// Builds one tool.
///
/// # Errors
/// Code 3 when the taper or the wall closes the section or the termination
/// plane does not cross the tool; code 2 when the shape cannot be built.
pub(crate) fn build_single(section: &Section, tool: &SideTool) -> Result<Built, FeatureError> {
    match section {
        Section::Polygon { points } => {
            let (faces, edges) = polygon_tool(points, tool)?;
            let topology = build_topology_with_edges(
                &[ShellSpec {
                    faces,
                    closed: true,
                    void: false,
                }],
                &edges,
            )?;
            let (start, end) = cap_planes(section, tool, None)?;
            planar_built(topology, &start, &end)
        }
        Section::Circle { center, radius } => circle_single(*center, *radius, tool),
    }
}

/// Builds and combines two tools.
///
/// # Errors
/// As [`build_single`]; code 3 when the combination leaves nothing.
pub(crate) fn build_pair(
    section: &Section,
    one: &SideTool,
    two: &SideTool,
    how: Combine,
) -> Result<Built, FeatureError> {
    match section {
        Section::Polygon { points } => {
            let a = faces_polygons(&polygon_tool_faces(points, one)?);
            let b = faces_polygons(&polygon_tool_faces(points, two)?);
            let (start, end) = cap_planes(section, one, Some((two, how)))?;
            match how {
                Combine::Union => {
                    let solid = polygons_to_solid(&csg(a, b, CsgOp::Union))?;
                    planar_built(solid.topology, &start, &end)
                }
                Combine::Subtract => {
                    let (long, short) = longer_first(one, two, a, b);
                    let solid =
                        match polygons_to_solid(&csg(long.clone(), short.clone(), CsgOp::Subtract))
                        {
                            Ok(s) if s.volume.abs() > NO_TOOL => s,
                            _ => polygons_to_solid(&csg(short, long, CsgOp::Subtract))?,
                        };
                    planar_built(solid.topology, &start, &end)
                }
            }
        }
        Section::Circle { center, radius } => match how {
            Combine::Union => circle_union(*center, *radius, one, two),
            Combine::Subtract => {
                let (long, short) = if two.reach > one.reach {
                    (two, one)
                } else {
                    (one, two)
                };
                match circle_difference(*center, *radius, long, short)? {
                    Some(b) => Ok(b),
                    None => circle_difference(*center, *radius, short, long)?.ok_or(
                        FeatureError::RequestFailed("the two sides of the extrude cancel out"),
                    ),
                }
            }
        },
    }
}

/// The longer tool's polygons first (side one wins a tie).
fn longer_first<T>(one: &SideTool, two: &SideTool, a: T, b: T) -> (T, T) {
    if two.reach > one.reach {
        (b, a)
    } else {
        (a, b)
    }
}

// ---------------------------------------------------------------------------
// Polygon tools
// ---------------------------------------------------------------------------

/// The outward corner vectors of a ring counter-clockwise about `dir`: moving
/// corner `i` by `m_i·δ` offsets every edge outward by `δ`.
pub(crate) fn miters(points: &[Point3], dir: Vector3) -> Result<Vec<Vector3>, FeatureError> {
    let m = points.len();
    let normals: Vec<Vector3> = (0..m)
        .map(|i| {
            (points[(i + 1) % m] - points[i])
                .cross(dir)
                .try_normalized()
                .ok_or(failed("a profile edge has no length"))
        })
        .collect::<Result<_, _>>()?;
    (0..m)
        .map(|i| {
            let a = normals[(i + m - 1) % m];
            let b = normals[i];
            let denom = 1.0 + a.dot(b);
            if denom <= 1e-9 {
                return Err(failed("a profile corner folds back on itself"));
            }
            Ok((a + b) / denom)
        })
        .collect()
}

/// The ring at outward offset `w` and distance `z` along `dir`, or on the end
/// plane when one is given.
fn ring(
    points: &[Point3],
    miter: &[Vector3],
    tool: &SideTool,
    w: f64,
    at_end: bool,
) -> Result<Vec<Point3>, FeatureError> {
    let slope = tool.taper.tan();
    points
        .iter()
        .zip(miter)
        .map(|(p, m)| {
            let base = *p + *m * w;
            if !at_end {
                return Ok(base);
            }
            let lateral = tool.dir + *m * slope;
            let z = match &tool.end_plane {
                Some(plane) => {
                    let nn = plane.unit_normal();
                    let denom = nn.dot(lateral);
                    if denom.abs() < 1e-12 {
                        return Err(FeatureError::RequestFailed(
                            "the termination does not cross the extrude",
                        ));
                    }
                    nn.dot(plane.origin() - base) / denom
                }
                None => tool.reach,
            };
            if z <= NO_TOOL {
                return Err(FeatureError::RequestFailed(
                    "the termination does not cross the extrude",
                ));
            }
            Ok(base + lateral * z)
        })
        .collect()
}

/// Whether `ring` keeps the orientation of `base` (no edge reverses and the
/// area keeps its sign about `dir`).
pub(crate) fn ring_keeps_shape(base: &[Point3], ring: &[Point3], dir: Vector3) -> bool {
    let m = base.len();
    let area = newell(ring).dot(dir);
    area > 1e-12
        && (0..m).all(|i| {
            let a = base[(i + 1) % m] - base[i];
            let b = ring[(i + 1) % m] - ring[i];
            a.dot(b) > 0.0
        })
}

fn planar(loops: Vec<Vec<Point3>>) -> Result<PlanarFace, FeatureError> {
    let normal = loops
        .first()
        .map(|l| newell(l))
        .and_then(Vector3::try_normalized)
        .ok_or(failed("a built face has no area"))?;
    Ok(PlanarFace::polygon(normal, loops))
}

fn reversed(points: &[Point3]) -> Vec<Point3> {
    points.iter().rev().copied().collect()
}

/// A straight edge from its first point to its second.
type Segment = (Point3, Point3);

/// The order the kernel makes the side faces of a swept profile of `m` edges in: from
/// the last-but-one edge back to the first, then the last.
fn sweep_side_order(m: usize) -> Vec<usize> {
    let mut order: Vec<usize> = (0..m.saturating_sub(1)).rev().collect();
    order.push(m - 1);
    order
}

/// A cap face with its plane centred on the loop's box in the plane's own frame.
fn cap(points: Vec<Point3>) -> Result<PlanarFace, FeatureError> {
    let face = planar(vec![points.clone()])?;
    let plane = Plane::create(points[0], face.normal).map_err(|_| failed("a cap plane failed"))?;
    let (u, v) = (plane.u_direction(), plane.v_direction());
    let (mut lo, mut hi) = (
        (f64::INFINITY, f64::INFINITY),
        (f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for p in &points {
        let d = *p - points[0];
        let (a, b) = (d.dot(u), d.dot(v));
        lo = (lo.0.min(a), lo.1.min(b));
        hi = (hi.0.max(a), hi.1.max(b));
    }
    let origin = points[0] + u * (0.5 * (lo.0 + hi.0)) + v * (0.5 * (lo.1 + hi.1));
    Ok(face.with_frame(origin, u))
}

/// The edges of a plain polygon tool in the order and direction the kernel makes them:
/// side by side (in [`sweep_side_order`]), the bottom edge along the profile, the
/// rising edge at its end, the top edge along the profile and the rising edge at its
/// start.
fn sweep_edges(so: &[Point3], eo: &[Point3]) -> Vec<Segment> {
    let m = so.len();
    let mut out = Vec::with_capacity(4 * m);
    for i in sweep_side_order(m) {
        let j = (i + 1) % m;
        out.push((so[i], so[j]));
        out.push((so[j], eo[j]));
        out.push((eo[i], eo[j]));
        out.push((so[i], eo[i]));
    }
    out
}

/// The planar faces of one polygon tool (outward loops).
fn polygon_tool_faces(points: &[Point3], tool: &SideTool) -> Result<Vec<PlanarFace>, FeatureError> {
    Ok(polygon_tool(points, tool)?.0)
}

/// The planar faces of one polygon tool (outward loops), and for a solid tool the edges
/// in the order and direction the kernel makes them (empty for a thin one).
fn polygon_tool(
    points: &[Point3],
    tool: &SideTool,
) -> Result<(Vec<PlanarFace>, Vec<Segment>), FeatureError> {
    if points.len() < 3 {
        return Err(failed("polygon profile with fewer than three points"));
    }
    // The ring counter-clockwise about the travel direction.
    let base: Vec<Point3> = if newell(points).dot(tool.dir) > 0.0 {
        points.to_vec()
    } else {
        reversed(points)
    };
    let miter = miters(&base, tool.dir)?;
    let closes = || FeatureError::RequestFailed("the taper or the wall closes the profile");
    let (outer_w, inner_w) = match tool.wall {
        Some((inner, outer)) => (outer, Some(inner)),
        None => (0.0, None),
    };
    let so = ring(&base, &miter, tool, outer_w, false)?;
    let eo = ring(&base, &miter, tool, outer_w, true)?;
    if !ring_keeps_shape(&base, &so, tool.dir) || !ring_keeps_shape(&base, &eo, tool.dir) {
        return Err(closes());
    }
    let m = base.len();
    let mut faces = Vec::with_capacity(2 * m + 2);
    let mut edges = Vec::new();
    match inner_w {
        None => {
            // The order the kernel sweeps a profile in: the sides from the profile's
            // last-but-one edge back round to its last, each from its bottom edge, then
            // the far cap and the profile-side cap, each from the last side's edge.
            for i in sweep_side_order(m) {
                let j = (i + 1) % m;
                let u = (so[j] - so[i])
                    .try_normalized()
                    .ok_or(failed("a profile edge has no length"))?;
                faces.push(planar(vec![vec![so[i], so[j], eo[j], eo[i]]])?.with_frame(so[i], u));
            }
            let mut end: Vec<Point3> = vec![eo[m - 1]];
            end.extend_from_slice(&eo[..m - 1]);
            faces.push(cap(end)?);
            let mut start: Vec<Point3> = vec![so[0]];
            start.extend(so[1..].iter().rev());
            faces.push(cap(start)?);
            edges = sweep_edges(&so, &eo);
        }
        Some(w) => {
            let si = ring(&base, &miter, tool, w, false)?;
            let ei = ring(&base, &miter, tool, w, true)?;
            if !ring_keeps_shape(&base, &si, tool.dir) || !ring_keeps_shape(&base, &ei, tool.dir) {
                return Err(closes());
            }
            faces.push(planar(vec![reversed(&so), si.clone()])?);
            faces.push(planar(vec![eo.clone(), reversed(&ei)])?);
            for i in 0..m {
                let j = (i + 1) % m;
                faces.push(planar(vec![vec![so[i], so[j], eo[j], eo[i]]])?);
                faces.push(planar(vec![vec![si[i], ei[i], ei[j], si[j]]])?);
            }
        }
    }
    Ok((faces, edges))
}

/// The start and end cap planes of the result: a single tool starts on the
/// profile plane and ends at its reach (or its termination plane); a union
/// starts at side one's end and ends at side two's (the cap on the side-one
/// end is the start, as for a symmetric extrude); a difference starts at the
/// nearer reach and ends at the farther.
fn cap_planes(
    section: &Section,
    one: &SideTool,
    two: Option<(&SideTool, Combine)>,
) -> Result<(Plane, Plane), FeatureError> {
    let origin = match section {
        Section::Circle { center, .. } => *center,
        Section::Polygon { points, .. } => points[0],
    };
    let end_of = |tool: &SideTool| -> Result<Plane, FeatureError> {
        match &tool.end_plane {
            Some(p) => Ok(*p),
            None => Plane::create(origin + tool.dir * tool.reach, tool.dir)
                .map_err(|_| failed("a cap plane failed")),
        }
    };
    let profile = Plane::create(origin, one.dir).map_err(|_| failed("a cap plane failed"))?;
    match two {
        None => Ok((profile, end_of(one)?)),
        Some((two, Combine::Union)) => Ok((end_of(one)?, end_of(two)?)),
        Some((two, Combine::Subtract)) => {
            let (long, short) = if two.reach > one.reach {
                (two, one)
            } else {
                (one, two)
            };
            Ok((end_of(short)?, end_of(long)?))
        }
    }
}

/// Whether a planar face lies on `plane`.
fn on_plane(topo: &Topology, face: FaceId, plane: &Plane) -> bool {
    let Some(f) = topo.face(face) else {
        return false;
    };
    let Surface::Plane(own) = &f.surface else {
        return false;
    };
    let n = plane.unit_normal();
    own.unit_normal().cross(n).length() < 1e-9 && n.dot(own.origin() - plane.origin()).abs() < 1e-7
}

/// Groups the faces of a planar result by the cap planes and measures them.
fn planar_built(topology: Topology, start: &Plane, end: &Plane) -> Result<Built, FeatureError> {
    let volume = crate::polyhedral::signed_volume(&topology)?.abs();
    let mut built = Built {
        volume,
        face_areas: Vec::new(),
        start_faces: Vec::new(),
        end_faces: Vec::new(),
        side_faces: Vec::new(),
        radii: Vec::new(),
        topology: Topology::new(),
    };
    for index in 0..topology.parts().faces.len() {
        let face = FaceId::new(u32::try_from(index).map_err(|_| failed("too many faces"))?);
        let loops = face_loops(&topology, face).ok_or(failed("a built face is not planar"))?;
        let mut loops = loops.into_iter();
        let mut area = loops.next().map_or(0.0, |l| 0.5 * newell(&l).length());
        for hole in loops {
            area -= 0.5 * newell(&hole).length();
        }
        built.face_areas.push((face, area));
        if on_plane(&topology, face, start) {
            built.start_faces.push(face);
        } else if on_plane(&topology, face, end) {
            built.end_faces.push(face);
        } else {
            built.side_faces.push(face);
        }
    }
    built.topology = topology;
    Ok(built)
}

// ---------------------------------------------------------------------------
// Circular tools
// ---------------------------------------------------------------------------

/// A circular boundary of a circular result: a circle, or the ellipse where
/// an untapered side meets an oblique termination plane.
#[derive(Clone, Copy, Debug)]
struct Rim {
    center: Point3,
    /// The axis of the circle, or the normal of the ellipse's plane.
    normal: Vector3,
    radius: f64,
    /// The ellipse's major axis direction and radius.
    major: Option<(Vector3, f64)>,
}

impl Rim {
    fn circle(center: Point3, normal: Vector3, radius: f64) -> Self {
        Self {
            center,
            normal,
            radius,
            major: None,
        }
    }

    /// The enclosed area.
    fn area(&self) -> f64 {
        std::f64::consts::PI * self.radius * self.major.map_or(self.radius, |(_, a)| a)
    }

    fn edge(&self, b: &mut BodyBuilder) -> Result<EdgeId, FeatureError> {
        match self.major {
            None => Ok(b.circle(self.center, self.normal, self.radius)?.0),
            Some((axis, major)) => {
                let ellipse = Ellipse3D::create(self.center, self.normal, axis, major, self.radius)
                    .map_err(|_| failed("an oblique rim failed"))?;
                let curve = Curve3D::Ellipse(ellipse);
                let start = curve
                    .point_at(curve.parameter_range().start)
                    .map_err(|_| failed("an oblique rim does not evaluate"))?;
                let v = b.vertex(start);
                b.edge(curve, v, v)
            }
        }
    }
}

/// The rim of radius `rho` where the tool ends, and the tool's reach at the
/// axis.
fn end_rim(center: Point3, tool: &SideTool, rho: f64) -> Result<(Rim, f64), FeatureError> {
    match &tool.end_plane {
        None => Ok((
            Rim::circle(
                center + tool.dir * tool.reach,
                tool.dir,
                rho + tool.reach * tool.taper.tan(),
            ),
            tool.reach,
        )),
        Some(plane) => {
            if tool.taper.abs() > 1e-12 {
                return Err(FeatureError::RequestFailed(
                    "a tapered circular side cannot end on an oblique plane",
                ));
            }
            let nn = plane.unit_normal();
            let cos = nn.dot(tool.dir);
            if cos.abs() < 1e-9 {
                return Err(FeatureError::RequestFailed(
                    "the termination does not cross the extrude",
                ));
            }
            let h = nn.dot(plane.origin() - center) / cos;
            let tilt = (1.0 - cos * cos).max(0.0).sqrt() / cos.abs();
            if h - rho * tilt <= NO_TOOL {
                return Err(FeatureError::RequestFailed(
                    "the termination does not cross the extrude",
                ));
            }
            let normal = if cos > 0.0 { nn } else { -nn };
            let rim_center = center + tool.dir * h;
            let rim = if tilt < 1e-12 {
                Rim::circle(rim_center, tool.dir, rho)
            } else {
                let axis = (tool.dir - normal * normal.dot(tool.dir))
                    .try_normalized()
                    .ok_or(failed("an oblique rim has no axis"))?;
                Rim {
                    center: rim_center,
                    normal,
                    radius: rho,
                    major: Some((axis, rho / cos.abs())),
                }
            };
            Ok((rim, h))
        }
    }
}

/// The side surface between two coaxial rims along `dir`, starting at `from`
/// with radius `r0` and widening at `taper`.
fn side_surface(from: Point3, dir: Vector3, r0: f64, taper: f64) -> Result<Surface, FeatureError> {
    if taper.abs() < 1e-12 {
        Cylinder::create(from, dir, r0)
            .map(Surface::Cylinder)
            .map_err(|_| failed("a side cylinder failed"))
    } else {
        Cone::create(from, dir, r0, taper)
            .map(Surface::Cone)
            .map_err(|_| failed("a side cone failed"))
    }
}

/// The lateral area of a side band of length `h` from radius `r0` at `taper`.
fn band_area(r0: f64, h: f64, taper: f64) -> f64 {
    let r1 = r0 + h * taper.tan();
    std::f64::consts::PI * (r0 + r1) * h / taper.cos()
}

/// The volume under a band of length `h` from radius `r0` at `taper`.
fn band_volume(r0: f64, h: f64, taper: f64) -> f64 {
    let r1 = r0 + h * taper.tan();
    std::f64::consts::PI * h * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0
}

fn plane_face(center: Point3, normal: Vector3) -> Result<Surface, FeatureError> {
    Plane::create(center, normal)
        .map(Surface::Plane)
        .map_err(|_| failed("a cap plane failed"))
}

/// The wall radii `(outer, inner)` of a circular section at the profile
/// plane; `inner` is `None` for a solid side.
fn wall_radii(radius: f64, tool: &SideTool) -> Result<(f64, Option<f64>), FeatureError> {
    let closes = || FeatureError::RequestFailed("the taper or the wall closes the profile");
    let (outer, inner) = match tool.wall {
        Some((inner, outer)) => (radius + outer, Some(radius + inner)),
        None => (radius, None),
    };
    if outer <= NO_TOOL || inner.is_some_and(|r| r <= NO_TOOL) {
        return Err(closes());
    }
    Ok((outer, inner))
}

fn circle_single(center: Point3, radius: f64, tool: &SideTool) -> Result<Built, FeatureError> {
    let closes = || FeatureError::RequestFailed("the taper or the wall closes the profile");
    let (outer, inner) = wall_radii(radius, tool)?;
    let (outer_end, h) = end_rim(center, tool, outer)?;
    if outer_end.radius <= NO_TOOL {
        return Err(closes());
    }
    let mut b = BodyBuilder::new()?;
    let shell = b.shell(true, false)?;
    let mut areas = Vec::new();
    let start_rim = Rim::circle(center, tool.dir, outer);
    // A solid tool is made in the kernel's order: the far rim first, the side with the
    // far rim's loop first, then the far cap and the profile-side cap.
    let (so, eo) = if inner.is_none() {
        let eo = outer_end.edge(&mut b)?;
        (start_rim.edge(&mut b)?, eo)
    } else {
        let so = start_rim.edge(&mut b)?;
        (so, outer_end.edge(&mut b)?)
    };
    // Each loop keeps the face on its left about the outward normal: the start rim
    // runs anticlockwise about the travel on the side, the end rim back the other way.
    let side_loops = if inner.is_none() {
        [vec![(eo, false)], vec![(so, true)]]
    } else {
        [vec![(so, true)], vec![(eo, false)]]
    };
    let side = b.face(
        shell,
        side_surface(center, tool.dir, outer, tool.taper)?,
        &side_loops,
    )?;
    areas.push((side, lateral_area(outer, h, tool.taper, &outer_end)));
    let mut side_faces = vec![side];
    let mut volume = rim_volume(outer, h, tool.taper, &outer_end);
    let (start, end) = match inner {
        None => {
            let end = b.face(
                shell,
                plane_face(outer_end.center, outer_end.normal)?,
                &[vec![(eo, true)]],
            )?;
            let start = b.face(shell, plane_face(center, -tool.dir)?, &[vec![(so, false)]])?;
            areas.push((start, start_rim.area()));
            areas.push((end, outer_end.area()));
            (start, end)
        }
        Some(r_in) => {
            let (inner_end, _) = end_rim(center, tool, r_in)?;
            if inner_end.radius <= NO_TOOL {
                return Err(closes());
            }
            let inner_start = Rim::circle(center, tool.dir, r_in);
            let si = inner_start.edge(&mut b)?;
            let ei = inner_end.edge(&mut b)?;
            // The bore faces the axis: its face runs against the surface normal.
            let inner_side = b.face(
                shell,
                side_surface(center, tool.dir, r_in, tool.taper)?,
                &[vec![(si, false)], vec![(ei, true)]],
            )?;
            b.reverse_face(inner_side)?;
            areas.push((inner_side, lateral_area(r_in, h, tool.taper, &inner_end)));
            side_faces.push(inner_side);
            volume -= rim_volume(r_in, h, tool.taper, &inner_end);
            let start = b.face(
                shell,
                plane_face(center, -tool.dir)?,
                &[vec![(so, false)], vec![(si, true)]],
            )?;
            let end = b.face(
                shell,
                plane_face(outer_end.center, outer_end.normal)?,
                &[vec![(eo, true)], vec![(ei, false)]],
            )?;
            areas.push((start, start_rim.area() - inner_start.area()));
            areas.push((end, outer_end.area() - inner_end.area()));
            (start, end)
        }
    };
    Ok(Built {
        topology: b.finish()?,
        volume,
        face_areas: areas,
        start_faces: vec![start],
        end_faces: vec![end],
        side_faces,
        radii: inner.map_or_else(Vec::new, |r| vec![outer, r]),
    })
}

/// The lateral area of a band ending at `rim` (an oblique rim on an
/// untapered side: the circumference times the reach at the axis).
fn lateral_area(r0: f64, h: f64, taper: f64, rim: &Rim) -> f64 {
    if rim.major.is_some() {
        std::f64::consts::TAU * r0 * h
    } else {
        band_area(r0, h, taper)
    }
}

/// The volume under a band ending at `rim`.
fn rim_volume(r0: f64, h: f64, taper: f64, rim: &Rim) -> f64 {
    if rim.major.is_some() {
        std::f64::consts::PI * r0 * r0 * h
    } else {
        band_volume(r0, h, taper)
    }
}

/// Two circular tools in opposite directions, joined at the profile plane.
fn circle_union(
    center: Point3,
    radius: f64,
    one: &SideTool,
    two: &SideTool,
) -> Result<Built, FeatureError> {
    let closes = || FeatureError::RequestFailed("the taper or the wall closes the profile");
    let (outer, inner) = wall_radii(radius, one)?;
    let (outer_two, inner_two) = wall_radii(radius, two)?;
    if (outer - outer_two).abs() > 1e-12
        || inner
            .zip(inner_two)
            .is_some_and(|(a, b)| (a - b).abs() > 1e-12)
        || inner.is_some() != inner_two.is_some()
    {
        return Err(FeatureError::RequestFailed(
            "the two sides of a circular thin extrude need the same wall at the profile",
        ));
    }
    let mut b = BodyBuilder::new()?;
    let shell = b.shell(true, false)?;
    let mut areas = Vec::new();
    let mut side_faces = Vec::new();
    let mut volume = 0.0;
    // One wall: the two bands joined on the profile plane (merged into one
    // face when both are untapered and square-ended). Each rim runs
    // anticlockwise about its own normal; on a band the rim at the low end of
    // the axis runs anticlockwise about the axis and the far rim back. A bore
    // faces the axis: its faces run against the surface normal and every
    // sense flips.
    let wall = |b: &mut BodyBuilder,
                rho: f64,
                bore: bool,
                areas: &mut Vec<(FaceId, f64)>,
                side_faces: &mut Vec<FaceId>,
                volume: &mut f64|
     -> Result<(EdgeId, EdgeId, Rim, Rim), FeatureError> {
        let (rim_one, h1) = end_rim(center, one, rho)?;
        let (rim_two, h2) = end_rim(center, two, rho)?;
        if rim_one.radius <= NO_TOOL || rim_two.radius <= NO_TOOL {
            return Err(closes());
        }
        let e1 = rim_one.edge(b)?;
        let e2 = rim_two.edge(b)?;
        *volume +=
            rim_volume(rho, h1, one.taper, &rim_one) + rim_volume(rho, h2, two.taper, &rim_two);
        let merged = one.taper.abs() < 1e-12
            && two.taper.abs() < 1e-12
            && rim_one.major.is_none()
            && rim_two.major.is_none();
        if merged {
            let f = b.face(
                shell,
                side_surface(rim_two.center, one.dir, rho, 0.0)?,
                &[vec![(e2, bore)], vec![(e1, bore)]],
            )?;
            if bore {
                b.reverse_face(f)?;
            }
            areas.push((f, std::f64::consts::TAU * rho * (h1 + h2)));
            side_faces.push(f);
        } else {
            let mid = Rim::circle(center, one.dir, rho).edge(b)?;
            let f1 = b.face(
                shell,
                side_surface(center, one.dir, rho, one.taper)?,
                &[vec![(mid, !bore)], vec![(e1, bore)]],
            )?;
            let f2 = b.face(
                shell,
                side_surface(center, two.dir, rho, two.taper)?,
                &[vec![(mid, bore)], vec![(e2, bore)]],
            )?;
            if bore {
                b.reverse_face(f1)?;
                b.reverse_face(f2)?;
            }
            areas.push((f1, lateral_area(rho, h1, one.taper, &rim_one)));
            areas.push((f2, lateral_area(rho, h2, two.taper, &rim_two)));
            side_faces.push(f1);
            side_faces.push(f2);
        }
        Ok((e1, e2, rim_one, rim_two))
    };
    let (o1, o2, rim_o1, rim_o2) = wall(
        &mut b,
        outer,
        false,
        &mut areas,
        &mut side_faces,
        &mut volume,
    )?;
    let (start, end) = match inner {
        None => {
            let start = b.face(
                shell,
                plane_face(rim_o1.center, rim_o1.normal)?,
                &[vec![(o1, true)]],
            )?;
            let end = b.face(
                shell,
                plane_face(rim_o2.center, rim_o2.normal)?,
                &[vec![(o2, true)]],
            )?;
            areas.push((start, rim_o1.area()));
            areas.push((end, rim_o2.area()));
            (start, end)
        }
        Some(r_in) => {
            let mut inner_volume = 0.0;
            let (i1, i2, rim_i1, rim_i2) = wall(
                &mut b,
                r_in,
                true,
                &mut areas,
                &mut side_faces,
                &mut inner_volume,
            )?;
            volume -= 2.0 * inner_volume;
            let start = b.face(
                shell,
                plane_face(rim_o1.center, rim_o1.normal)?,
                &[vec![(o1, true)], vec![(i1, false)]],
            )?;
            let end = b.face(
                shell,
                plane_face(rim_o2.center, rim_o2.normal)?,
                &[vec![(o2, true)], vec![(i2, false)]],
            )?;
            areas.push((start, rim_o1.area() - rim_i1.area()));
            areas.push((end, rim_o2.area() - rim_i2.area()));
            (start, end)
        }
    };
    Ok(Built {
        topology: b.finish()?,
        volume,
        face_areas: areas,
        start_faces: vec![start],
        end_faces: vec![end],
        side_faces,
        radii: inner.map_or_else(Vec::new, |r| vec![outer, r]),
    })
}

/// `long` minus `short`, both circular, square-ended, in the same direction;
/// `None` when nothing is left.
fn circle_difference(
    center: Point3,
    radius: f64,
    long: &SideTool,
    short: &SideTool,
) -> Result<Option<Built>, FeatureError> {
    if long.end_plane.is_some() || short.end_plane.is_some() {
        return Err(FeatureError::RequestFailed(
            "a circular extrude whose sides overlap must end square on both sides",
        ));
    }
    let (outer, inner) = wall_radii(radius, long)?;
    let (outer_s, inner_s) = wall_radii(radius, short)?;
    let (tl, ts) = (long.taper.tan(), short.taper.tan());
    let (l, s) = (long.reach, short.reach);
    if ts >= tl - 1e-12 {
        // The short tool covers the long one up to its reach: the long tool
        // beyond it is left.
        if l - s <= NO_TOOL {
            return Ok(None);
        }
        if (outer - outer_s).abs() > 1e-12
            || inner
                .zip(inner_s)
                .is_some_and(|(a, b)| (a - b).abs() > 1e-12)
        {
            return Err(FeatureError::RequestFailed(
                "the two sides of a circular thin extrude need the same wall at the profile",
            ));
        }
        let start = center + long.dir * s;
        let segment = SideTool {
            dir: long.dir,
            reach: l - s,
            end_plane: None,
            taper: long.taper,
            wall: long.wall.map(|(i, o)| (i + s * tl, o + s * tl)),
        };
        return circle_single(start, radius, &segment).map(Some);
    }
    if inner.is_some() || inner_s.is_some() || (outer - outer_s).abs() > 1e-12 {
        return Err(FeatureError::RequestFailed(
            "overlapping thin circular sides with different tapers cannot be combined",
        ));
    }
    // The pocket: the long tool with the short one hollowed out of its base.
    let mut b = BodyBuilder::new()?;
    let shell = b.shell(true, false)?;
    let base = b.circle(center, long.dir, outer)?.0;
    let top_rim = Rim::circle(center + long.dir * l, long.dir, outer + l * tl);
    let pocket_rim = Rim::circle(center + long.dir * s, long.dir, outer + s * ts);
    if top_rim.radius <= NO_TOOL || pocket_rim.radius <= NO_TOOL {
        return Err(FeatureError::RequestFailed(
            "the taper or the wall closes the profile",
        ));
    }
    let top = top_rim.edge(&mut b)?;
    let pocket = pocket_rim.edge(&mut b)?;
    let outer_side = b.face(
        shell,
        side_surface(center, long.dir, outer, long.taper)?,
        &[vec![(base, true)], vec![(top, false)]],
    )?;
    // The pocket wall faces the axis: it runs against the surface normal.
    let inner_side = b.face(
        shell,
        side_surface(center, long.dir, outer, short.taper)?,
        &[vec![(base, false)], vec![(pocket, true)]],
    )?;
    b.reverse_face(inner_side)?;
    let end = b.face(
        shell,
        plane_face(top_rim.center, long.dir)?,
        &[vec![(top, true)]],
    )?;
    let floor = b.face(
        shell,
        plane_face(pocket_rim.center, -long.dir)?,
        &[vec![(pocket, false)]],
    )?;
    Ok(Some(Built {
        topology: b.finish()?,
        volume: band_volume(outer, l, long.taper) - band_volume(outer, s, short.taper),
        face_areas: vec![
            (outer_side, band_area(outer, l, long.taper)),
            (inner_side, band_area(outer, s, short.taper)),
            (end, top_rim.area()),
            (floor, pocket_rim.area()),
        ],
        start_faces: vec![floor],
        end_faces: vec![end],
        side_faces: vec![outer_side, inner_side],
        radii: Vec::new(),
    }))
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::PI;

    fn z_tool(reach: f64, taper: f64, wall: Option<(f64, f64)>) -> SideTool {
        SideTool {
            dir: Vector3::new(0.0, 0.0, 1.0),
            reach,
            end_plane: None,
            taper,
            wall,
        }
    }

    fn square(side: f64) -> Section {
        let h = side / 2.0;
        Section::Polygon {
            points: vec![
                Point3::new(-h, -h, 0.0),
                Point3::new(h, -h, 0.0),
                Point3::new(h, h, 0.0),
                Point3::new(-h, h, 0.0),
            ],
        }
    }

    fn unit_circle() -> Section {
        Section::Circle {
            center: Point3::new(0.0, 0.0, 0.0),
            radius: 1.0,
        }
    }

    #[test]
    fn a_square_prism_has_four_walls() {
        let b = build_single(&square(4.0), &z_tool(3.0, 0.0, None)).unwrap();
        assert!((b.volume - 48.0).abs() < 1e-9);
        assert_eq!(
            (b.start_faces.len(), b.end_faces.len(), b.side_faces.len()),
            (1, 1, 4)
        );
    }

    #[test]
    fn a_thin_square_has_inner_and_outer_walls() {
        let b = build_single(&square(4.0), &z_tool(3.0, 0.0, Some((-0.2, 0.0)))).unwrap();
        assert!((b.volume - 9.12).abs() < 1e-9);
        assert_eq!(b.side_faces.len(), 8);
    }

    #[test]
    fn a_tapered_square_frustum() {
        // Outward 45°: the 2×2 square grows to 4×4 over 1 cm.
        let b = build_single(&square(2.0), &z_tool(1.0, PI / 4.0, None)).unwrap();
        assert!((b.volume - (4.0 + 8.0 + 16.0) / 3.0).abs() < 1e-9);
    }

    #[test]
    fn opposite_square_sides_join_and_same_way_sides_subtract() {
        let down = SideTool {
            dir: Vector3::new(0.0, 0.0, -1.0),
            ..z_tool(1.0, 0.0, None)
        };
        let u = build_pair(&square(2.0), &z_tool(2.0, 0.0, None), &down, Combine::Union).unwrap();
        assert!((u.volume - 12.0).abs() < 1e-9);
        assert_eq!(u.side_faces.len(), 4);
        let d = build_pair(
            &square(2.0),
            &z_tool(2.0, 0.0, None),
            &z_tool(1.0, 0.0, None),
            Combine::Subtract,
        )
        .unwrap();
        assert!((d.volume - 4.0).abs() < 1e-9);
    }

    #[test]
    fn circular_tools() {
        let b = build_single(&unit_circle(), &z_tool(3.0, 0.0, None)).unwrap();
        assert!((b.volume - 3.0 * PI).abs() < 1e-9);
        assert_eq!(b.side_faces.len(), 1);
        let t = build_single(&unit_circle(), &z_tool(3.0, 0.0, Some((-0.2, 0.0)))).unwrap();
        assert!((t.volume - 1.08 * PI).abs() < 1e-9);
        assert_eq!(t.side_faces.len(), 2);
        let down = SideTool {
            dir: Vector3::new(0.0, 0.0, -1.0),
            ..z_tool(1.0, 0.0, None)
        };
        let u = build_pair(
            &unit_circle(),
            &z_tool(2.0, 0.0, None),
            &down,
            Combine::Union,
        )
        .unwrap();
        assert!((u.volume - 3.0 * PI).abs() < 1e-9);
        let d = build_pair(
            &unit_circle(),
            &z_tool(2.0, 0.0, None),
            &z_tool(1.0, 0.0, None),
            Combine::Subtract,
        )
        .unwrap();
        assert!((d.volume - PI).abs() < 1e-9);
    }

    #[test]
    fn a_circle_ends_on_an_oblique_plane() {
        let plane = Plane::create(Point3::new(0.0, 0.0, 2.0), Vector3::new(0.0, 1.0, 1.0)).unwrap();
        let tool = SideTool {
            end_plane: Some(plane),
            ..z_tool(2.0, 0.0, None)
        };
        let b = build_single(&unit_circle(), &tool).unwrap();
        assert!((b.volume - 2.0 * PI).abs() < 1e-9);
        let end = b
            .face_areas
            .iter()
            .find(|(f, _)| *f == b.end_faces[0])
            .unwrap()
            .1;
        assert!((end - PI * 2f64.sqrt()).abs() < 1e-9);
    }
}
