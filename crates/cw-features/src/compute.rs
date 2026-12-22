//! Compute layer for the extrude family: settled volumes, radii and face groupings (§5).
//!
//! The layer settles the shape a stored extrude state describes:
//!
//! - a **polygonal** profile becomes a real prism in the `cw-topology` builder (body →
//!   lump → closed shell → planar faces) and is checked with `validity::check` before it
//!   is reported; the face grouping (start cap, end cap, side walls) comes from the
//!   prism's construction order;
//! - a **circular** profile is analytic (area × height): the settled shape has no
//!   topology here (the face grouping of a circular extrude is a capture item,
//!   `UNCERTAIN.md`);
//! - a **thin** extrude settles the wall volume from the outer and inner profile areas
//!   (a circle gets the radii pair `[outer, inner]`; a closed polygon gets the
//!   inward-offset inner area). Thin face groupings are a capture item too.
//!
//! Only distance and symmetric extents are settled; two-sided, through-all and to-entity
//! extents are capture items (`UNCERTAIN.md`).

use cw_expr::{NoVariables, evaluate_expression};
use cw_geom::{Curve3D, Line3D, Plane, Surface};
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, Topology, VertexId, validity};
use cw_units::{UnitContext, UnitSystem};

use crate::component::Component;
use crate::error::FeatureError;
use crate::extent::{ExtentDirection, ExtentKindData, ValueInput};
use crate::extrude::{ExtrudeState, ProfileGeometry, ProfileShape, ThinExtrudeWallLocation};

/// The settled result of an extrude.
#[derive(Clone, Debug)]
pub struct Computed {
    /// The settled volume in cm³ (the internal unit of the design).
    pub volume: f64,
    /// The radii of a thin circular extrude, `[outer, inner]`; empty otherwise.
    pub radii: Vec<f64>,
    /// The faces of the settled shape that lie on the start plane (the profile plane).
    pub start_faces: Vec<FaceId>,
    /// The faces opposite the start (the far cap).
    pub end_faces: Vec<FaceId>,
    /// The side faces (walls) of the settled shape.
    pub side_faces: Vec<FaceId>,
    /// The settled topology the face ids belong to; `None` when the shape is analytic
    /// only (a circular profile or a thin extrude — both are capture items).
    pub topology: Option<Topology>,
}

/// Runs the extrude compute layer for one feature: resolves the profile and the settled
/// extents from the stored state, settles the shape and returns the result (the caller
/// stores it on the component).
///
/// # Errors
/// Code 2 (`InternalValidation`) when the state is incomplete (no profile, no extent,
/// a thin extrude without a thickness parameter) or the settled extent kind is not
/// settled yet (two-sided, through-all, to-entity); code 6 when a distance expression
/// fails to evaluate; code 2 when the settled prism fails structural validity.
pub(crate) fn compute_extrude(
    comp: &Component,
    state: &ExtrudeState,
) -> Result<Computed, FeatureError> {
    let profile =
        state
            .profile
            .and_then(|pid| comp.profile(pid))
            .ok_or(FeatureError::InternalValidation(
                "extrude state without a live profile",
            ))?;
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);
    let (start_offset, end_offset) = settled_span(comp, state, &context)?;
    let height = (end_offset - start_offset).abs();

    // The thin wall thickness (a parameter, evaluated in the internal unit).
    let thickness = if state.thin.is_thin {
        let pid = state
            .thin
            .thickness_one
            .ok_or(FeatureError::InternalValidation(
                "thin extrude without a side-one thickness parameter",
            ))?;
        let param = comp.param(pid).ok_or(FeatureError::InternalValidation(
            "thin extrude thickness parameter is not live",
        ))?;
        Some(param.value(&context)?)
    } else {
        None
    };

    match &profile.shape {
        ProfileShape::Circle { radius, .. } => {
            let radius = *radius;
            let (volume, radii) = match thickness {
                Some(t) => {
                    let inner = radius - t;
                    if inner < 0.0 {
                        return Err(FeatureError::InternalValidation(
                            "thin extrude wall thickness exceeds the profile radius",
                        ));
                    }
                    (
                        std::f64::consts::PI * (radius * radius - inner * inner) * height,
                        vec![radius, inner],
                    )
                }
                None => (std::f64::consts::PI * radius * radius * height, Vec::new()),
            };
            Ok(Computed {
                volume,
                radii,
                start_faces: Vec::new(),
                end_faces: Vec::new(),
                side_faces: Vec::new(),
                topology: None,
            })
        }
        ProfileShape::Polygon { points, closed } => {
            if points.len() < 3 {
                return Err(FeatureError::InternalValidation(
                    "polygon profile with fewer than three points",
                ));
            }
            if thickness.is_some() && !*closed {
                return Err(FeatureError::InternalValidation(
                    "a thin extrude needs a closed profile",
                ));
            }
            let area = polygon_area(points, profile.normal);
            match thickness {
                // Thin: the wall volume from the outer and the inward-offset inner area.
                Some(t) => {
                    let inner_points = inward_offset(points, profile.normal, t).ok_or(
                        FeatureError::InternalValidation(
                            "the thin-extrude inner offset does not settle",
                        ),
                    )?;
                    let inner_area = polygon_area(&inner_points, profile.normal);
                    Ok(Computed {
                        volume: (area - inner_area) * height,
                        radii: Vec::new(),
                        start_faces: Vec::new(),
                        end_faces: Vec::new(),
                        side_faces: Vec::new(),
                        topology: None,
                    })
                }
                None => {
                    let (topology, mut start_faces, mut end_faces, side_faces) =
                        build_prism(profile, start_offset, end_offset)?;
                    // §5.3 `startFaces`: for a symmetric extrude the caps on the
                    // positive-normal side (the prism's end cap); `endFaces` the
                    // opposite one.
                    if start_offset < 0.0 && end_offset > 0.0 {
                        std::mem::swap(&mut start_faces, &mut end_faces);
                    }
                    Ok(Computed {
                        volume: area * height,
                        radii: Vec::new(),
                        start_faces,
                        end_faces,
                        side_faces,
                        topology: Some(topology),
                    })
                }
            }
        }
        ProfileShape::Unresolved => Err(FeatureError::InternalValidation("unresolved profile")),
    }
}

/// The settled `(start, end)` offsets along the profile normal: the start extent is the
/// profile plane (the only settled start kind), the end offset comes from the extent
/// state. A symmetric extent spans −d..+d (`isFullLength=false`: d is the half length).
fn settled_span(
    comp: &Component,
    state: &ExtrudeState,
    context: &UnitContext,
) -> Result<(f64, f64), FeatureError> {
    // The start extent: only the profile-plane start is settled.
    if let Some(eid) = state.start_extent {
        let def = comp.extent(eid).ok_or(FeatureError::InternalValidation(
            "start extent definition is not live",
        ))?;
        if !matches!(def.kind(), ExtentKindData::ProfilePlaneStart { .. }) {
            return Err(FeatureError::InternalValidation(
                "only the profile-plane start extent is settled",
            ));
        }
    }

    if state.symmetric {
        // Symmetric: −d..+d (or the full length split in half).
        let eid =
            state
                .symmetric_extent
                .or(state.extent_one)
                .ok_or(FeatureError::InternalValidation(
                    "symmetric extrude without a symmetric extent",
                ))?;
        let def = comp.extent(eid).ok_or(FeatureError::InternalValidation(
            "symmetric extent definition is not live",
        ))?;
        match def.kind() {
            ExtentKindData::Symmetric {
                is_full_length,
                distance,
            } => {
                let d = eval_value_input(distance, context)?;
                let half = if *is_full_length { d / 2.0 } else { d };
                Ok((-half, half))
            }
            // The retired symmetric distance (`setDistanceExtent(true, d)`): it stores a
            // plain distance extent with the symmetric flag on the state; the distance is
            // the half length (§5.2 ordering rules).
            ExtentKindData::Distance { distance, .. } => {
                let d = eval_value_input(distance, context)?;
                Ok((-d, d))
            }
            _ => Err(FeatureError::InternalValidation(
                "symmetric extrude with an unexpected extent kind",
            )),
        }
    } else if state.extent_two.is_some() {
        // Two-sided extents are not settled yet (capture item, UNCERTAIN.md).
        Err(FeatureError::InternalValidation(
            "two-sided extents are not settled by the compute layer",
        ))
    } else {
        // One-sided: the distance extent along the side-one direction.
        let eid = state.extent_one.ok_or(FeatureError::InternalValidation(
            "extrude without an extent",
        ))?;
        let def = comp.extent(eid).ok_or(FeatureError::InternalValidation(
            "extent definition is not live",
        ))?;
        match def.kind() {
            ExtentKindData::Distance {
                symmetric: false,
                distance,
                ..
            } => {
                let d = eval_value_input(distance, context)?;
                // The sign of the distance is retained (U-EX2); the direction flips it.
                let signed = match state.direction_one {
                    ExtentDirection::Negative => -d,
                    _ => d,
                };
                Ok((0.0, signed))
            }
            _ => Err(FeatureError::InternalValidation(
                "only distance extents are settled by the compute layer",
            )),
        }
    }
}

/// Evaluates an extent `ValueInput` in the internal unit (a real is already in it; an
/// expression is evaluated with no variables, §1.7).
pub(crate) fn eval_value_input(
    value: &Option<ValueInput>,
    context: &UnitContext,
) -> Result<f64, FeatureError> {
    match value {
        Some(ValueInput::Real(v)) => Ok(*v),
        Some(ValueInput::Expression(text)) => {
            evaluate_expression(text, "cm", context, &NoVariables)
                .map_err(|e| FeatureError::Expression(e.to_string()))
        }
        None => Err(FeatureError::InternalValidation(
            "extent without a distance value",
        )),
    }
}

/// The area of a planar polygon: the shoelace sum projected on the plane normal.
fn polygon_area(points: &[Point3], normal: Vector3) -> f64 {
    if points.len() < 3 {
        return 0.0;
    }
    let n = normal.normalized();
    let u = perpendicular(n);
    let v = cross3(n, u);
    let o = points[0];
    let mut twice = 0.0;
    for i in 0..points.len() {
        let a = points[i] - o;
        let b = points[(i + 1) % points.len()] - o;
        twice += a.dot(u) * b.dot(v) - b.dot(u) * a.dot(v);
    }
    (twice / 2.0).abs()
}

/// A unit vector perpendicular to `n` (Gram-Schmidt on the least-aligned axis).
fn perpendicular(n: Vector3) -> Vector3 {
    let candidate = if n.x.abs() < 0.9 {
        Vector3::new(1.0, 0.0, 0.0)
    } else {
        Vector3::new(0.0, 1.0, 0.0)
    };
    (candidate - n * candidate.dot(n)).normalized()
}

/// The 3-vector cross product.
fn cross3(a: Vector3, b: Vector3) -> Vector3 {
    Vector3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

/// Offsets a polygon inward by `thickness` (the thin-extrude inner profile): the settled
/// inner region is the intersection of every edge's offset half-plane, computed by
/// clipping the original polygon with each offset edge line (Sutherland–Hodgman). The
/// winding decides which side is inward.
///
/// Returns `None` when the offset region is empty or degenerate: the offset distance
/// exceeds the profile's inradius and the offset lines cross over each other (U-EX5: a
/// thickness of 3 on a 4 × 4 square leaves no inner profile).
pub(crate) fn inward_offset(
    points: &[Point3],
    normal: Vector3,
    thickness: f64,
) -> Option<Vec<Point3>> {
    let m = points.len();
    if m < 3 {
        return None;
    }
    // Project onto the plane's basis, relative to the first point.
    let n = normal.normalized();
    let u = perpendicular(n);
    let v = cross3(n, u);
    let o = points[0];
    let pts2: Vec<(f64, f64)> = points
        .iter()
        .map(|p| {
            let d = *p - o;
            (d.dot(u), d.dot(v))
        })
        .collect();

    // The winding sign: +1 when the polygon is counter-clockwise in the basis (the
    // interior is on the left of each edge).
    let mut signed2 = 0.0;
    for i in 0..m {
        let (x0, y0) = pts2[i];
        let (x1, y1) = pts2[(i + 1) % m];
        signed2 += x0 * y1 - x1 * y0;
    }
    let sign = if signed2 < 0.0 { -1.0 } else { 1.0 };

    // Clip the polygon with every offset edge half-plane: the half-plane of edge `i`
    // keeps the points whose signed side distance from the edge line is at least
    // `thickness` (the offset line sits one thickness inward of the edge).
    let mut poly = pts2.clone();
    for i in 0..m {
        if poly.is_empty() {
            return None;
        }
        let (ax, ay) = pts2[i];
        let (bx, by) = pts2[(i + 1) % m];
        let (dx, dy) = (bx - ax, by - ay);
        let len = dx.hypot(dy);
        if len < 1e-12 {
            // A degenerate edge: its half-plane is the unoffset line.
            poly = clip_half_plane(&poly, ax, ay, dx, dy, sign, 0.0);
            continue;
        }
        // side(p) = sign * cross(d, p - a); keep side(p) >= thickness * |d|.
        poly = clip_half_plane(&poly, ax, ay, dx, dy, sign, thickness * len);
    }
    if poly.len() < 3 {
        return None;
    }
    // Lift back to 3-space.
    let inner: Vec<Point3> = poly
        .iter()
        .map(|(x, y)| {
            Point3::new(
                o.x + x * u.x + y * v.x,
                o.y + x * u.y + y * v.y,
                o.z + x * u.z + y * v.z,
            )
        })
        .collect();
    Some(inner)
}

/// Clips a 2D polygon with the half-plane `sign * cross(d, p - a) >= threshold`
/// (Sutherland–Hodgman on one line).
fn clip_half_plane(
    poly: &[(f64, f64)],
    ax: f64,
    ay: f64,
    dx: f64,
    dy: f64,
    sign: f64,
    threshold: f64,
) -> Vec<(f64, f64)> {
    let n = poly.len();
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(n + 1);
    for i in 0..n {
        let (cx, cy) = poly[i];
        let (nx, ny) = poly[(i + 1) % n];
        let sc = sign * (dx * (cy - ay) - dy * (cx - ax));
        let sn = sign * (dx * (ny - ay) - dy * (nx - ax));
        if sc >= threshold {
            out.push((cx, cy));
        }
        // A crossing between the two endpoints.
        if (sc >= threshold) != (sn >= threshold) {
            let t = (sc - threshold) / (sc - sn);
            out.push((cx + t * (nx - cx), cy + t * (ny - cy)));
        }
    }
    out
}

/// The inner and outer wall offsets of a thin wall of thickness `t` at `location`,
/// measured along the profile region's outward normal: Side1 `(−t, 0)`, Center
/// `(−t/2, +t/2)`, Side2 `(0, +t)`.
pub(crate) fn thin_wall_offsets(location: ThinExtrudeWallLocation, t: f64) -> (f64, f64) {
    match location {
        ThinExtrudeWallLocation::Side1 => (-t, 0.0),
        ThinExtrudeWallLocation::Center => (-t / 2.0, t / 2.0),
        ThinExtrudeWallLocation::Side2 => (0.0, t),
    }
}

/// The thin-extrude wall check at `add` time: `None` when the wall can be built,
/// otherwise the kernel failure key.
///
/// - A wall whose inner offset is above −1e-6 and whose outer offset is below +1e-6
///   (zero or negative thickness) is refused before any offset: `ASM_API_FAILED`.
/// - The inward depth `d` (Side1 `t`, Center `t/2`, Side2 none) must leave room inside
///   the profile: a circle whose inner radius `r − d` falls below 1e-6 loses its wall
///   face and cannot be repaired (`ASM_REM_NO_SOLUTION`); a polygon with two parallel,
///   opposite walls `w` apart is refused when `2d ≥ w − 1e-6`
///   (`ASM_LOP_OFF_BAD_OFFSET`), and so is any polygon whose inward offset leaves no
///   region.
pub(crate) fn thin_thickness_health(
    profile: &ProfileGeometry,
    location: ThinExtrudeWallLocation,
    thickness: f64,
) -> Option<&'static str> {
    if !thickness.is_finite() {
        return Some("ASM_API_FAILED");
    }
    let (inner, outer) = thin_wall_offsets(location, thickness);
    if inner > -1e-6 && outer < 1e-6 {
        return Some("ASM_API_FAILED");
    }
    let depth = -inner;
    if depth <= 0.0 {
        return None;
    }
    match &profile.shape {
        ProfileShape::Circle { radius, .. } => {
            (*radius - depth < 1e-6).then_some("ASM_REM_NO_SOLUTION")
        }
        ProfileShape::Polygon { points, .. } => {
            let too_thick = opposite_wall_widths(points, profile.normal)
                .into_iter()
                .any(|w| 2.0 * depth >= w - 1e-6);
            (too_thick || inward_offset(points, profile.normal, depth).is_none())
                .then_some("ASM_LOP_OFF_BAD_OFFSET")
        }
        ProfileShape::Unresolved => None,
    }
}

/// The distances between every pair of parallel, opposite-facing edges of a closed
/// polygon (the wall pairs an inward offset closes up first).
fn opposite_wall_widths(points: &[Point3], normal: Vector3) -> Vec<f64> {
    let n = normal.normalized();
    let m = points.len();
    let mut widths = Vec::new();
    for i in 0..m {
        let a = points[i];
        let da = points[(i + 1) % m] - a;
        if da.length() < 1e-12 {
            continue;
        }
        let ua = da.normalized();
        for j in (i + 1)..m {
            let b = points[j];
            let db = points[(j + 1) % m] - b;
            if db.length() < 1e-12 {
                continue;
            }
            let ub = db.normalized();
            // Opposite-facing in a closed loop: the edge directions are antiparallel.
            if ua.dot(ub) > -1.0 + 1e-9 {
                continue;
            }
            let across = cross3(n, ua);
            widths.push((b - a).dot(across).abs());
        }
    }
    widths
}

/// The failure a modelling-kernel key reports: the key, a spaced hyphen, then our
/// two-line explanation (the second line indented four spaces). Code 3.
pub(crate) fn kernel_failure(key: &'static str) -> FeatureError {
    let explanation = match key {
        "ASM_API_FAILED" => {
            "The modeling operation failed.\n    Adjust the values or the input geometry."
        }
        "ASM_LOP_OFF_BAD_OFFSET" => {
            "The selected faces cannot be offset by this amount.\n    Adjust the thickness or the selection."
        }
        "ASM_REM_NO_SOLUTION" => {
            "The body could not be closed again after faces were removed.\n    Adjust the values or the input geometry."
        }
        _ => {
            "The modeling kernel reported a failure.\n    Adjust the values or the input geometry."
        }
    };
    FeatureError::RequestFailedRuntime(format!("{key} -   {explanation}"))
}

/// Builds the settled prism of a polygonal profile: a body with one lump, one closed
/// shell and `2 + m` planar faces (start cap, end cap, `m` side walls), checked with
/// `validity::check`. Returns the topology with the face grouping.
///
/// The caps share their edges with the side walls with opposite co-edge directions; the
/// side wall of edge `i` loops `[s_i fwd, t_i fwd, s_{i+1} back, b_i back]`, which
/// chains vertex-to-vertex.
/// The `build_prism` output: the built topology and the start-cap, end-cap and side-wall
/// face groupings.
type PrismBuild = (Topology, Vec<FaceId>, Vec<FaceId>, Vec<FaceId>);

fn build_prism(
    profile: &ProfileGeometry,
    start_offset: f64,
    end_offset: f64,
) -> Result<PrismBuild, FeatureError> {
    let points = match &profile.shape {
        ProfileShape::Polygon { points, .. } => points,
        _ => {
            return Err(FeatureError::InternalValidation(
                "prism build requested for a non-polygon profile",
            ));
        }
    };
    let n = profile.normal.normalized();
    let m = points.len();

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo
        .add_lump(body)
        .map_err(|_| FeatureError::InternalValidation("prism: the body has no lump slot"))?;
    let shell = topo
        .add_shell(lump, true)
        .map_err(|_| FeatureError::InternalValidation("prism: the lump has no shell slot"))?;

    // The rings: the profile points at the start offset, shifted along the normal to
    // the end offset (a symmetric extrude spans −half..+half about the profile plane).
    let start_pts: Vec<Point3> = points.iter().map(|p| *p + n * start_offset).collect();
    let end_pts: Vec<Point3> = points.iter().map(|p| *p + n * end_offset).collect();
    let sv: Vec<VertexId> = start_pts.iter().map(|p| topo.add_vertex(*p)).collect();
    let ev: Vec<VertexId> = end_pts.iter().map(|p| topo.add_vertex(*p)).collect();

    let mut b_edges: Vec<EdgeId> = Vec::with_capacity(m);
    let mut t_edges: Vec<EdgeId> = Vec::with_capacity(m);
    let mut s_edges: Vec<EdgeId> = Vec::with_capacity(m);
    for i in 0..m {
        let j = (i + 1) % m;
        let b = line_curve(start_pts[i], start_pts[j])?;
        b_edges.push(
            topo.add_edge(b, sv[i], sv[j])
                .map_err(|_| FeatureError::InternalValidation("prism: start edge failed"))?,
        );
        let t = line_curve(end_pts[i], end_pts[j])?;
        t_edges.push(
            topo.add_edge(t, ev[i], ev[j])
                .map_err(|_| FeatureError::InternalValidation("prism: end edge failed"))?,
        );
        let s = line_curve(start_pts[i], end_pts[i])?;
        s_edges.push(
            topo.add_edge(s, sv[i], ev[i])
                .map_err(|_| FeatureError::InternalValidation("prism: side edge failed"))?,
        );
    }

    // The start cap: the profile plane, forward co-edges in order.
    let start_face = topo
        .add_face(Surface::Plane(plane_at(start_pts[0], n)?), shell)
        .map_err(|_| FeatureError::InternalValidation("prism: start face failed"))?;
    let start_loop = topo
        .add_loop(start_face)
        .map_err(|_| FeatureError::InternalValidation("prism: start loop failed"))?;
    for e in &b_edges {
        topo.add_coedge(*e, start_loop, true)
            .map_err(|_| FeatureError::InternalValidation("prism: start coedge failed"))?;
    }

    // The end cap: backward co-edges in reverse order (opposed to the side walls'
    // forward top edges).
    let end_face = topo
        .add_face(Surface::Plane(plane_at(end_pts[0], n)?), shell)
        .map_err(|_| FeatureError::InternalValidation("prism: end face failed"))?;
    let end_loop = topo
        .add_loop(end_face)
        .map_err(|_| FeatureError::InternalValidation("prism: end loop failed"))?;
    for i in (0..m).rev() {
        topo.add_coedge(t_edges[i], end_loop, false)
            .map_err(|_| FeatureError::InternalValidation("prism: end coedge failed"))?;
    }

    // The side walls: `[s_i fwd, t_i fwd, s_{i+1} back, b_i back]`.
    let mut side_faces = Vec::with_capacity(m);
    for i in 0..m {
        let j = (i + 1) % m;
        let edge_dir = start_pts[j] - start_pts[i];
        // The outward normal of a counter-clockwise profile: edge_dir × n.
        let outward = cross3(edge_dir, n).normalized();
        let face = topo
            .add_face(Surface::Plane(plane_at(start_pts[i], outward)?), shell)
            .map_err(|_| FeatureError::InternalValidation("prism: side face failed"))?;
        let loop_id = topo
            .add_loop(face)
            .map_err(|_| FeatureError::InternalValidation("prism: side loop failed"))?;
        topo.add_coedge(s_edges[i], loop_id, true)
            .map_err(|_| FeatureError::InternalValidation("prism: side coedge failed"))?;
        topo.add_coedge(t_edges[i], loop_id, true)
            .map_err(|_| FeatureError::InternalValidation("prism: side coedge failed"))?;
        topo.add_coedge(s_edges[j], loop_id, false)
            .map_err(|_| FeatureError::InternalValidation("prism: side coedge failed"))?;
        topo.add_coedge(b_edges[i], loop_id, false)
            .map_err(|_| FeatureError::InternalValidation("prism: side coedge failed"))?;
        side_faces.push(face);
    }

    let problems = validity::check(&topo);
    if !problems.is_empty() {
        return Err(FeatureError::InternalValidation(
            "the settled prism failed structural validity",
        ));
    }
    Ok((topo, vec![start_face], vec![end_face], side_faces))
}

/// A line-segment curve between two distinct points.
fn line_curve(a: Point3, b: Point3) -> Result<Curve3D, FeatureError> {
    Line3D::create_proper(a, b)
        .map(Curve3D::Line)
        .map_err(|_| FeatureError::InternalValidation("prism: degenerate profile edge"))
}

/// A plane through `origin` with the given normal.
fn plane_at(origin: Point3, normal: Vector3) -> Result<Plane, FeatureError> {
    let finite = [origin.x, origin.y, origin.z, normal.x, normal.y, normal.z]
        .iter()
        .all(|c| c.is_finite());
    if !finite {
        return Err(FeatureError::InternalValidation("prism: invalid plane"));
    }
    Plane::create(origin, normal)
        .map_err(|_| FeatureError::InternalValidation("prism: invalid plane"))
}

/// Settles the cut of a hole feature (§6, U-HO9): the bore cylinder plus the
/// drill-tip cone appended beyond the cylinder depth, and — once the conversion
/// path has landed the head dimensions — the head frustum (`buildToolBody`
/// unions them; CF-39).
///
/// The settled shape (U-HO9, re-verified):
///
/// - the **cylinder** has radius `r` and the `HoleDepth` parameter's value as its
///   height. For a tapped hole (`HoleTapType::Tapped` / `TaperTapped`) the radius is
///   the internal thread's minor radius (`MinorDia / 2` — the M6×1 6H straight tap
///   cuts at 0.25175 cm, not at the `HoleDiameter` parameter); for every other tap
///   type it is the `HoleDiameter` parameter's value over two;
/// - the **tip cone** carries the `TipAngle` parameter's included angle (the 118°
///   default, §6.2): its height is `r / tan(angle / 2)` and it is appended beyond
///   the cylinder depth;
/// - the **head frustum** (a counterbored hole unions the `CBDepth` x
///   `CBDiameter` cylinder, a countersunk hole the `CSDiameter`-to-`r` cone
///   frustum at `CSAngle`): the settled frusta of `buildToolBody`, computed from
///   the on-demand parameters the state carries — skipped while the conversion
///   path has not landed them (CF-39); the head diameter must exceed the bore
///   diameter (`HOLE_CBORE_DEPTH_ERROR` / `HOLE_CSUNK_DEPTH_ERROR`).
///
/// The cut total is the sum of the frustum volumes (the union overlap
/// correction rides with the CF-25 boolean seam).
///
/// The face grouping of a hole cut is a capture item (`UNCERTAIN.md`): the result
/// carries the settled cut volume only.
///
/// # Errors
/// Code 2 (`InternalValidation`) when the hole has no stored state, the feature is
/// not live, a settled parameter is missing or does not evaluate, a tapped hole has
/// no hidden thread, the depth or the tip angle is not positive, the radius is
/// not positive, or a landed head diameter does not exceed the bore diameter.
pub(crate) fn compute_hole(
    comp: &Component,
    hole_id: crate::feature::FeatureId,
) -> Result<Computed, FeatureError> {
    use crate::hole::{HoleTapType, HoleTypes};

    let state = comp
        .hole_state(hole_id)
        .cloned()
        .ok_or(FeatureError::InternalValidation(
            "compute of a hole without hole state",
        ))?;
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);

    let depth = role_param_value(comp, hole_id, "HoleDepth", &context)?;
    if depth.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return Err(FeatureError::InternalValidation(
            "hole compute: the settled depth is not positive",
        ));
    }
    let radius = match state.tap_type {
        HoleTapType::Tapped | HoleTapType::TaperTapped => {
            // The tapped cut runs at the thread's minor radius (U-HO9): the hidden
            // thread the hole owns carries the resolved info.
            let thread = crate::thread::tapped_thread(comp, hole_id).ok_or(
                FeatureError::InternalValidation("tapped hole without its hidden thread"),
            )?;
            thread.thread_info().minor_diameter() / 2.0
        }
        HoleTapType::Simple | HoleTapType::Clearance => {
            role_param_value(comp, hole_id, "HoleDiameter", &context)? / 2.0
        }
    };
    if radius.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return Err(FeatureError::InternalValidation(
            "hole compute: the settled radius is not positive",
        ));
    }
    let tip_angle = role_param_value(comp, hole_id, "TipAngle", &context)?;
    if tip_angle.partial_cmp(&0.0) != Some(core::cmp::Ordering::Greater) {
        return Err(FeatureError::InternalValidation(
            "hole compute: the tip angle is not positive",
        ));
    }

    let cylinder = std::f64::consts::PI * radius * radius * depth;
    let cone_height = radius / (tip_angle / 2.0).tan();
    let cone = std::f64::consts::PI * radius * radius * cone_height / 3.0;

    // The head geometry (§6, the hole tool-body build): the tool
    // body unions the bore frustum with the head frustum — the counterbore
    // cylinder (`CBDepth` x `CBDiameter`, landed only for a positive depth) or
    // the countersink cone frustum (`CSDiameter` tapering to the bore radius at
    // `CSAngle`, landed only for an angle in (0, π)). The head dimensions are
    // on-demand parameters the state stores as `Option<ParamId>`: while the
    // conversion path has not landed them the head frustum is skipped
    // (`UNCERTAIN.md` CF-39), and the two health gates below apply to landed
    // dimensions only. The frustum volumes are summed — the union overlap
    // correction rides with the CF-25 boolean seam.
    let head_volume = match state.hole_type {
        HoleTypes::SimpleHoleType => 0.0,
        HoleTypes::CounterboreHoleType => {
            match (state.cb_diameter, state.cb_depth) {
                (Some(cb_diameter), Some(cb_depth)) => {
                    let cb_radius = head_param_value(comp, cb_diameter, &context)? / 2.0;
                    // HOLE_CBORE_DEPTH_ERROR: the counterbore must be wider
                    // than the bore.
                    if cb_radius <= radius {
                        return Err(FeatureError::InternalValidation(
                            "hole compute: HOLE_CBORE_DEPTH_ERROR — the counterbore diameter does not exceed the bore diameter",
                        ));
                    }
                    let cb_depth_value = head_param_value(comp, cb_depth, &context)?;
                    if cb_depth_value > 0.0 {
                        std::f64::consts::PI * cb_radius * cb_radius * cb_depth_value
                    } else {
                        0.0
                    }
                }
                _ => 0.0,
            }
        }
        HoleTypes::CountersinkHoleType => {
            match (state.cs_diameter, state.cs_angle) {
                (Some(cs_diameter), Some(cs_angle)) => {
                    let cs_radius = head_param_value(comp, cs_diameter, &context)? / 2.0;
                    // HOLE_CSUNK_DEPTH_ERROR: the countersink must be wider
                    // than the bore.
                    if cs_radius <= radius {
                        return Err(FeatureError::InternalValidation(
                            "hole compute: HOLE_CSUNK_DEPTH_ERROR — the countersink diameter does not exceed the bore diameter",
                        ));
                    }
                    let cs_angle_value = head_param_value(comp, cs_angle, &context)?;
                    if cs_angle_value > 0.0 && cs_angle_value < std::f64::consts::PI {
                        let height = (cs_radius - radius) / (cs_angle_value / 2.0).tan();
                        std::f64::consts::PI * height / 3.0
                            * (cs_radius * cs_radius + cs_radius * radius + radius * radius)
                    } else {
                        0.0
                    }
                }
                _ => 0.0,
            }
        }
    };

    Ok(Computed {
        volume: cylinder + cone + head_volume,
        radii: Vec::new(),
        start_faces: Vec::new(),
        end_faces: Vec::new(),
        side_faces: Vec::new(),
        topology: None,
    })
}

/// One stored head parameter's value in the internal unit (the head frusta read
/// the on-demand `ParamId`s the hole state carries; CF-39).
fn head_param_value(
    comp: &Component,
    pid: crate::parameter::ParamId,
    context: &UnitContext,
) -> Result<f64, FeatureError> {
    let param = comp.param(pid).ok_or(FeatureError::InternalValidation(
        "hole compute: the head parameter is not live",
    ))?;
    param.value(context)
}

/// One role parameter of a feature's value in the internal unit (the hole compute
/// seam resolves `HoleDepth`, `HoleDiameter` and `TipAngle` by role).
fn role_param_value(
    comp: &Component,
    id: crate::feature::FeatureId,
    role: &str,
    context: &UnitContext,
) -> Result<f64, FeatureError> {
    let feature = comp.feature(id).ok_or(FeatureError::InternalValidation(
        "hole compute: the feature is not live",
    ))?;
    let pid = feature
        .parameters()
        .iter()
        .copied()
        .find(|pid| comp.param(*pid).is_some_and(|p| p.role() == role))
        .ok_or(FeatureError::InternalValidation(
            "hole compute: the feature carries no such parameter",
        ))?;
    let param = comp.param(pid).ok_or(FeatureError::InternalValidation(
        "hole compute: the parameter is not live",
    ))?;
    param.value(context)
}
