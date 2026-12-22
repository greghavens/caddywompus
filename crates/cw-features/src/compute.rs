//! Compute layer for the extrude family and the hole cut (§5, §6).
//!
//! An extrude settles one tool per side ([`crate::extrude_solid`]): a distance side
//! travels its signed length, a through-all side reaches the farthest body along its
//! direction, a to-entity side ends on its target plane. Two sides in opposite
//! directions join; two sides in the same direction leave the longer minus the
//! shorter. A side that fails while the other one builds leaves a warning.

use cw_expr::{NoVariables, evaluate_expression};
use cw_geom::{Plane, Surface};
use cw_math::{Point3, Vector3};
use cw_topology::{FaceId, Topology};
use cw_units::{UnitContext, UnitSystem};

use crate::component::Component;
use crate::error::FeatureError;
use crate::extent::{ExtentDirection, ExtentId, ExtentKindData, GeometryIdentity, ValueInput};
use crate::extrude::{ExtrudeState, ProfileGeometry, ProfileShape, ThinExtrudeWallLocation};
use crate::extrude_solid::{Combine, NO_TOOL, Section, SideTool, build_pair, build_single};
use crate::parameter::ParamId;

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
    /// The area of every face of the settled shape (cm²).
    pub face_areas: Vec<(FaceId, f64)>,
    /// The settled topology the face ids belong to; `None` when the shape is analytic
    /// only (a circular profile or a thin extrude — both are capture items).
    pub topology: Option<Topology>,
}

/// Runs the extrude compute layer for one feature: resolves the profile and every side
/// from the stored state, builds the side tools, combines them and returns the result
/// with the warning a failed side leaves (the caller stores both on the component).
///
/// # Errors
/// Code 2 (`InternalValidation`) when the state is incomplete (no profile, no extent, a
/// thin extrude without its thickness parameter) or a side cannot be resolved; code 6
/// when a distance expression fails to evaluate; code 3 when the sides sweep nothing,
/// both sides fail, or the combination leaves nothing.
pub(crate) fn compute_extrude(
    comp: &Component,
    state: &ExtrudeState,
) -> Result<(Computed, Option<String>), FeatureError> {
    let profile =
        state
            .profile
            .and_then(|pid| comp.profile(pid))
            .ok_or(FeatureError::InternalValidation(
                "extrude state without a live profile",
            ))?;
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);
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
    let section = section_of(profile, state.thin.is_thin)?;
    let n = profile
        .normal
        .try_normalized()
        .ok_or(FeatureError::InternalValidation(
            "the profile has no normal",
        ))?;
    let base = match state.direction_one {
        ExtentDirection::Negative => -n,
        _ => n,
    };
    let taper = |pid: Option<crate::parameter::ParamId>| -> Result<f64, FeatureError> {
        match pid {
            Some(pid) => comp
                .param(pid)
                .ok_or(FeatureError::InternalValidation(
                    "the taper parameter is not live",
                ))?
                .value(&context),
            None => Ok(0.0),
        }
    };
    let wall = |side_two: bool| -> Result<Option<(f64, f64)>, FeatureError> {
        if !state.thin.is_thin {
            return Ok(None);
        }
        let (pid, location) = if side_two {
            (state.thin.thickness_two, state.thin.location_two)
        } else {
            (state.thin.thickness_one, state.thin.location_one)
        };
        let pid = pid.ok_or(FeatureError::InternalValidation(
            "thin extrude without its wall thickness parameter",
        ))?;
        let t = comp
            .param(pid)
            .ok_or(FeatureError::InternalValidation(
                "thin extrude thickness parameter is not live",
            ))?
            .value(&context)?;
        Ok(Some(thin_wall_offsets(location, t)))
    };

    let (built, warning) = if state.symmetric {
        // Symmetric: the same half length, taper and wall on both sides.
        let half = symmetric_half(comp, state, &context)?;
        if half.abs() <= NO_TOOL {
            return Err(FeatureError::RequestFailed("the extrude has no length"));
        }
        let one = SideTool {
            dir: n,
            reach: half.abs(),
            end_plane: None,
            taper: taper(state.taper_one)?,
            wall: wall(false)?,
        };
        let two = SideTool {
            dir: -n,
            ..one.clone()
        };
        (build_pair(&section, &one, &two, Combine::Union)?, None)
    } else if let Some(two_id) = state.extent_two {
        let side = |eid: Option<ExtentId>,
                    dir: Vector3,
                    taper_pid,
                    side_two: bool|
         -> Result<Option<SideTool>, FeatureError> {
            let eid = eid.ok_or(FeatureError::InternalValidation(
                "extrude without an extent",
            ))?;
            let tool = side_tool(
                comp,
                profile,
                eid,
                dir,
                taper(taper_pid)?,
                wall(side_two)?,
                &context,
            )?;
            if let Some(t) = &tool {
                build_single(&section, t)?;
            }
            Ok(tool)
        };
        let one = side(state.extent_one, base, state.taper_one, false);
        let two = side(Some(two_id), -base, state.taper_two, true);
        match (one, two) {
            (Err(a), Err(b)) => {
                return Err(FeatureError::RequestFailedRuntime(format!(
                    "{}\n{}",
                    a.message(),
                    b.message()
                )));
            }
            (Err(e), Ok(t)) | (Ok(t), Err(e)) => {
                let t = t.ok_or(FeatureError::RequestFailed("the extrude has no length"))?;
                (build_single(&section, &t)?, Some(e.message()))
            }
            (Ok(None), Ok(None)) => {
                return Err(FeatureError::RequestFailed("the extrude has no length"));
            }
            (Ok(Some(t)), Ok(None)) | (Ok(None), Ok(Some(t))) => {
                (build_single(&section, &t)?, None)
            }
            (Ok(Some(a)), Ok(Some(b))) => {
                let how = if a.dir.dot(b.dir) < 0.0 {
                    Combine::Union
                } else {
                    Combine::Subtract
                };
                (build_pair(&section, &a, &b, how)?, None)
            }
        }
    } else {
        let eid = state.extent_one.ok_or(FeatureError::InternalValidation(
            "extrude without an extent",
        ))?;
        let tool = side_tool(
            comp,
            profile,
            eid,
            base,
            taper(state.taper_one)?,
            wall(false)?,
            &context,
        )?
        .ok_or(FeatureError::RequestFailed("the extrude has no length"))?;
        (build_single(&section, &tool)?, None)
    };
    Ok((
        Computed {
            volume: built.volume,
            radii: built.radii,
            start_faces: built.start_faces,
            end_faces: built.end_faces,
            side_faces: built.side_faces,
            face_areas: built.face_areas,
            topology: Some(built.topology),
        },
        warning,
    ))
}

/// The section a profile sweeps.
fn section_of(profile: &ProfileGeometry, thin: bool) -> Result<Section, FeatureError> {
    match &profile.shape {
        ProfileShape::Circle { center, radius } => Ok(Section::Circle {
            center: *center,
            radius: *radius,
        }),
        ProfileShape::Polygon { points, closed } => {
            if points.len() < 3 {
                return Err(FeatureError::InternalValidation(
                    "polygon profile with fewer than three points",
                ));
            }
            if thin && !*closed {
                return Err(FeatureError::InternalValidation(
                    "a thin extrude needs a closed profile",
                ));
            }
            Ok(Section::Polygon {
                points: points.clone(),
            })
        }
        ProfileShape::Unresolved => Err(FeatureError::InternalValidation("unresolved profile")),
    }
}

/// The half length of a symmetric extrude (`isFullLength` splits the distance in two).
fn symmetric_half(
    comp: &Component,
    state: &ExtrudeState,
    context: &UnitContext,
) -> Result<f64, FeatureError> {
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
            Ok(if *is_full_length { d / 2.0 } else { d })
        }
        // The retired symmetric distance (`setDistanceExtent(true, d)`): a plain distance
        // extent with the symmetric flag on the state; the distance is the half length.
        ExtentKindData::Distance { distance, .. } => eval_value_input(distance, context),
        _ => Err(FeatureError::InternalValidation(
            "symmetric extrude with an unexpected extent kind",
        )),
    }
}

/// Settles one side: a distance travels its signed length along `dir`; a through-all
/// side reaches the farthest body along `dir`; a to-entity side travels toward its
/// target and ends on it. `None` when the side sweeps nothing.
fn side_tool(
    comp: &Component,
    profile: &ProfileGeometry,
    eid: ExtentId,
    dir: Vector3,
    taper: f64,
    wall: Option<(f64, f64)>,
    context: &UnitContext,
) -> Result<Option<SideTool>, FeatureError> {
    let def = comp.extent(eid).ok_or(FeatureError::InternalValidation(
        "extent definition is not live",
    ))?;
    let tool = |dir: Vector3, reach: f64, end_plane: Option<Plane>| SideTool {
        dir,
        reach,
        end_plane,
        taper,
        wall,
    };
    match def.kind() {
        ExtentKindData::Distance {
            symmetric: false,
            distance,
            ..
        } => {
            // The sign of the distance is retained (U-EX2): a negative one travels back.
            let d = eval_value_input(distance, context)?;
            if d.abs() <= NO_TOOL {
                return Ok(None);
            }
            Ok(Some(tool(dir * d.signum(), d.abs(), None)))
        }
        ExtentKindData::ThroughAll { .. } => {
            let reach =
                through_all_reach(comp, profile, dir).ok_or(FeatureError::RequestFailed(
                    "no body was found to extrude through; check the inputs and the direction",
                ))?;
            Ok(Some(tool(dir, reach, None)))
        }
        ExtentKindData::ToEntity {
            identity, offset, ..
        } => {
            let plane = termination_plane(comp, profile, *identity)?;
            let offset = match offset {
                Some(_) => eval_value_input(offset, context)?,
                None => 0.0,
            };
            let n = profile
                .normal
                .try_normalized()
                .ok_or(FeatureError::InternalValidation(
                    "the profile has no normal",
                ))?;
            let nn = plane.unit_normal();
            let cos = nn.dot(n);
            if cos.abs() < 1e-9 {
                return Err(FeatureError::RequestFailed(
                    "the termination does not cross the extrude",
                ));
            }
            // The travel heads toward the target: behind the profile plane it flips.
            let h = nn.dot(plane.origin() - profile.origin) / cos;
            if h.abs() <= NO_TOOL {
                return Err(FeatureError::RequestFailed(
                    "the termination lies on the profile plane",
                ));
            }
            let travel = n * h.signum();
            if nn.cross(n).length() < 1e-9 {
                let reach = h.abs() + offset;
                if reach <= NO_TOOL {
                    return Ok(None);
                }
                return Ok(Some(tool(travel, reach, None)));
            }
            let facing = if nn.dot(travel) > 0.0 { nn } else { -nn };
            let shifted = Plane::create(plane.origin() + facing * offset, facing)
                .map_err(|_| FeatureError::InternalValidation("the termination plane failed"))?;
            Ok(Some(tool(
                travel,
                h.abs() + offset / cos.abs(),
                Some(shifted),
            )))
        }
        _ => Err(FeatureError::InternalValidation(
            "the extent kind is not settled by the compute layer",
        )),
    }
}

/// The plane a to-entity side ends on: a registered construction plane, a planar face
/// of the one registered body that owns it, or the plane through a vertex parallel to
/// the profile.
fn termination_plane(
    comp: &Component,
    profile: &ProfileGeometry,
    identity: Option<GeometryIdentity>,
) -> Result<Plane, FeatureError> {
    let unresolved = FeatureError::InternalValidation("the to-entity target cannot be resolved");
    match identity {
        Some(GeometryIdentity::Plane(pid)) => comp.plane_geometry(pid).cloned().ok_or(unresolved),
        Some(GeometryIdentity::Face(face)) => {
            let mut owners = comp
                .resolved_body_geometries()
                .into_iter()
                .filter_map(|(_, body)| body.face(face).map(|f| f.surface.clone()));
            match (owners.next(), owners.next()) {
                (Some(Surface::Plane(plane)), None) => Ok(plane),
                (Some(_), None) => Err(FeatureError::RequestFailed(
                    "the to-entity face is not planar",
                )),
                _ => Err(unresolved),
            }
        }
        Some(GeometryIdentity::Vertex(vertex)) => {
            let mut owners = comp
                .resolved_body_geometries()
                .into_iter()
                .filter_map(|(_, body)| body.vertex(vertex).map(|v| v.point));
            match (owners.next(), owners.next()) {
                (Some(point), None) => Plane::create(point, profile.normal)
                    .map_err(|_| FeatureError::InternalValidation("the termination plane failed")),
                _ => Err(unresolved),
            }
        }
        Some(GeometryIdentity::Body(_)) | None => Err(unresolved),
    }
}

/// The farthest-body search of a through-all side (§5.6): every resolving body is
/// cast against from the start and middle point of every profile edge along `dir`;
/// hits within 1e-6 of the start are ignored, the farthest hit wins (a later body
/// only when farther by more than 1e-6), and a body counts as found only at a
/// distance above zero.
pub(crate) fn through_all_reach(
    comp: &Component,
    profile: &ProfileGeometry,
    dir: Vector3,
) -> Option<f64> {
    let samples: Vec<Point3> = match &profile.shape {
        ProfileShape::Circle { center, radius } => {
            let u = perpendicular(profile.normal.normalized());
            vec![*center + u * *radius, *center - u * *radius]
        }
        ProfileShape::Polygon { points, .. } => {
            let m = points.len();
            (0..m)
                .flat_map(|i| {
                    let a = points[i];
                    let b = points[(i + 1) % m];
                    [a, a + (b - a) * 0.5]
                })
                .collect()
        }
        ProfileShape::Unresolved => return None,
    };
    let mut best = 0.0_f64;
    for (_, body) in comp.resolved_body_geometries() {
        let far = samples
            .iter()
            .flat_map(|p| crate::ray::ray_hits(body.topology(), *p, dir, 1e-6))
            .fold(0.0_f64, f64::max);
        if far > best + 1e-6 {
            best = far;
        }
    }
    (best > 0.0).then_some(best)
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

/// Settles the cut of a hole feature (§6, U-HO9): the bore cylinder, the
/// drill-tip cone appended beyond the cylinder depth and, for a counterbored or
/// countersunk hole, the head, joined into one tool body.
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
/// - the **head**: a counterbored hole adds the `CBDiameter` cylinder from the top
///   down to `CBDepth` (built only for a positive depth); a countersunk hole adds
///   the cone frustum from the `CSDiameter` radius down to `r`, of height
///   `(r_cs − r) / tan(CSAngle / 2)` (built only for an angle strictly between 0
///   and π). The head shares the top of the bore, so the joined volume is
///   `bore + tip + head − π·r²·min(head height, depth)`.
///
/// Before any geometry, the head must be wider than the bore whatever its depth or
/// angle (`HOLE_CBORE_DEPTH_ERROR` / `HOLE_CSUNK_DEPTH_ERROR`).
///
/// # Errors
/// Code 2 (`InternalValidation`) when the hole has no stored state, the feature is
/// not live, a settled parameter is missing or does not evaluate, a tapped hole has
/// no hidden thread, the depth or the tip angle is not positive, the radius is
/// not positive, or the head diameter does not exceed the bore diameter.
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

    // The depth: the HoleDepth parameter, or for a through-all hole the farthest body
    // along the hole, or for a face-target hole the distance to the target.
    let target = state
        .extent
        .and_then(|eid| comp.extent(eid))
        .map(|def| def.kind().clone());
    let depth = match target {
        Some(ExtentKindData::All { .. }) | Some(ExtentKindData::OneSideTo { .. }) => {
            let position = state
                .position
                .as_ref()
                .ok_or(FeatureError::InternalValidation(
                    "hole compute: the hole has no position",
                ))?;
            let dir =
                crate::hole_geometry::hole_direction(comp, position, state.is_default_direction)?;
            let origins = crate::hole_geometry::hole_origins(comp, position)?;
            match target {
                Some(ExtentKindData::OneSideTo {
                    identity: Some(identity),
                    ..
                }) => crate::hole_geometry::face_target_reach(comp, identity, origins[0], dir)?,
                Some(ExtentKindData::OneSideTo { .. }) => {
                    return Err(FeatureError::InternalValidation(
                        "hole compute: the face target has no entity",
                    ));
                }
                _ => crate::hole_geometry::through_reach(comp, &origins, dir).ok_or(
                    FeatureError::InternalValidation(
                        "hole compute: no body lies along the through-all hole",
                    ),
                )?,
            }
        }
        _ => role_param_value(comp, hole_id, "HoleDepth", &context)?,
    };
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

    // The head dimensions: (head radius, head depth or angle). The factories
    // always supply them, so a counterbored or countersunk hole without them is
    // an internal error.
    let missing_head =
        || FeatureError::InternalValidation("hole compute: the head parameters are missing");
    let head = match state.hole_type {
        HoleTypes::SimpleHoleType => None,
        HoleTypes::CounterboreHoleType => {
            let (diameter, depth) = state
                .cb_diameter
                .zip(state.cb_depth)
                .ok_or_else(missing_head)?;
            Some((
                head_param_value(comp, diameter, &context)? / 2.0,
                head_param_value(comp, depth, &context)?,
            ))
        }
        HoleTypes::CountersinkHoleType => {
            let (diameter, angle) = state
                .cs_diameter
                .zip(state.cs_angle)
                .ok_or_else(missing_head)?;
            Some((
                head_param_value(comp, diameter, &context)? / 2.0,
                head_param_value(comp, angle, &context)?,
            ))
        }
    };
    // The health gates run before any geometry: the head must be wider than the
    // bore, whatever its depth or angle.
    if let Some((head_radius, _)) = head
        && head_radius <= radius
    {
        return Err(FeatureError::InternalValidation(
            if state.hole_type == HoleTypes::CounterboreHoleType {
                "hole compute: HOLE_CBORE_DEPTH_ERROR — the counterbore diameter does not exceed the bore diameter"
            } else {
                "hole compute: HOLE_CSUNK_DEPTH_ERROR — the countersink diameter does not exceed the bore diameter"
            },
        ));
    }

    let cylinder = std::f64::consts::PI * radius * radius * depth;
    let cone_height = radius / (tip_angle / 2.0).tan();
    let cone = std::f64::consts::PI * radius * radius * cone_height / 3.0;

    // The head piece and its height; the part of the bore it covers is counted
    // once.
    let (head_volume, head_height) = match (state.hole_type, head) {
        (HoleTypes::CounterboreHoleType, Some((cb_radius, cb_depth))) if cb_depth > 0.0 => (
            std::f64::consts::PI * cb_radius * cb_radius * cb_depth,
            cb_depth,
        ),
        (HoleTypes::CountersinkHoleType, Some((cs_radius, cs_angle)))
            if cs_angle > 0.0 && cs_angle < std::f64::consts::PI =>
        {
            let height = (cs_radius - radius) / (cs_angle / 2.0).tan();
            (
                std::f64::consts::PI * height / 3.0
                    * (cs_radius * cs_radius + cs_radius * radius + radius * radius),
                height,
            )
        }
        _ => (0.0, 0.0),
    };
    let overlap = std::f64::consts::PI * radius * radius * head_height.min(depth);

    Ok(Computed {
        volume: cylinder + cone + head_volume - overlap,
        radii: Vec::new(),
        start_faces: Vec::new(),
        end_faces: Vec::new(),
        side_faces: Vec::new(),
        face_areas: Vec::new(),
        topology: None,
    })
}

/// One stored head parameter's value in the internal unit (the head pieces read
/// the parameter ids the hole state carries).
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

// ---------------------------------------------------------------------------
// Fillet and chamfer (§7, §8)
// ---------------------------------------------------------------------------

/// Which blend family a compute runs for: it picks the health keys.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BlendFamily {
    Fillet,
    /// A full-round fillet: its missing entities are faces.
    FullRoundFillet,
    Chamfer,
}

/// The cross-section one edge set cuts, by its parameters.
#[derive(Clone, Copy, Debug)]
pub(crate) enum BlendProfile {
    /// A constant-radius fillet.
    Round(Option<ParamId>),
    /// A chord-length fillet.
    Chord(Option<ParamId>),
    /// An equal-distance chamfer.
    Equal(Option<ParamId>),
    /// A two-distances chamfer: `Distance 1` on the left face, `Distance 2` on
    /// the right face, swapped when flipped.
    TwoDistances(Option<ParamId>, Option<ParamId>, bool),
    /// A distance-and-angle chamfer: the distance on the right face, the angle
    /// leaning toward the left face, swapped when flipped.
    DistanceAndAngle(Option<ParamId>, Option<ParamId>, bool),
    /// A blend whose shape this compute does not settle (asymmetric and
    /// variable fillets, full-round and rule fillets).
    Unsettled,
}

/// One edge set of a blend compute: what it selects, its cross-section and
/// (fillets) its tangency weight.
#[derive(Clone, Debug)]
pub(crate) struct BlendSet {
    pub(crate) entities: Vec<crate::fillet::BlendEntity>,
    pub(crate) profile: BlendProfile,
    pub(crate) weight: Option<ParamId>,
}

/// The health message of a blend failure: the key, a spaced hyphen and our
/// two-line explanation.
pub(crate) fn blend_health_message(key: &str) -> String {
    let explanation = match key {
        "FILLET_NO_EDGE_FOUND" | "CHAMFER_NO_EDGE_FOUND" => {
            "An edge the blend refers to no longer exists.\n    Reselect the edges."
        }
        "FILLET_NO_FACE_FOUND" => {
            "A face the full-round fillet refers to no longer exists.\n    Reselect the faces."
        }
        "FILLET_TAN_WEIGHT_OUT_OF_RANGE" => {
            "The tangency weight must lie between 0.1 and 2.0.\n    Change the weight."
        }
        "FILLET_BRANCHING_CHAIN_ERROR" | "CHAMFER_BRANCHING_CHAIN_ERROR" => {
            "The selected edges branch where three or more of them meet.\n    Select edges that form simple chains."
        }
        "FILLET_DATA_CORRUPT" => {
            "The fillet's stored values cannot be read.\n    Edit the fillet and enter its values again."
        }
        "CHAMFER_GENERIC_FEATURE_FAILURE" => {
            "The chamfer could not be built.\n    Adjust the distances or the selected edges."
        }
        "ASM_API_FAILED" => return kernel_failure("ASM_API_FAILED").message(),
        _ => "The blend could not be built.\n    Adjust the values or the selected edges.",
    };
    format!("{key} -   {explanation}")
}

/// One straight edge to blend, with the two planar faces it joins.
struct BlendEdge {
    length: f64,
    /// The perpendicular extent of the face on the left of the edge, then of
    /// the face on the right.
    widths: [f64; 2],
}

/// The result of a blend compute: the settled shape and the health key of a
/// failure that left the body unchanged.
pub(crate) type BlendOutcome = (Computed, Option<&'static str>);

/// Settles a fillet or chamfer (§7, §8) on the registered body that owns its
/// edges. The checks run in this order; each one that fails leaves the body
/// unchanged and reports its health key:
///
/// 1. every entity resolves to an edge of a registered body (a face stands for
///    its edges): otherwise `FILLET_NO_EDGE_FOUND` / `CHAMFER_NO_EDGE_FOUND`
///    (`FILLET_NO_FACE_FOUND` for a full-round fillet);
/// 2. every parameter is live and evaluates: otherwise `FILLET_DATA_CORRUPT` /
///    `CHAMFER_GENERIC_FEATURE_FAILURE`;
/// 3. a fillet's tangency weight lies in `[0.1, 2.0]`: otherwise
///    `FILLET_TAN_WEIGHT_OUT_OF_RANGE`;
/// 4. no vertex joins three or more blended edges: otherwise
///    `FILLET_BRANCHING_CHAIN_ERROR` / `CHAMFER_BRANCHING_CHAIN_ERROR`;
/// 5. the blend fits on both faces of every edge: otherwise the kernel failure
///    (`ASM_API_FAILED` for a fillet, `CHAMFER_GENERIC_FEATURE_FAILURE` for a
///    chamfer).
///
/// The settled shapes are those of a straight convex 90° edge of length `L`
/// whose end vertices join no other blended edge; the volume they remove is
/// `(1 − π/4)·r²·L` for a fillet of radius `r`, `(1 − π/4)·(c²/2)·L` for a
/// chord-length fillet of chord `c`, `d₁·d₂·L/2` for a chamfer with the
/// distances `d₁`, `d₂` (an equal-distance chamfer uses `d` twice, a
/// distance-and-angle chamfer `d` and `d·tan(angle)`).
///
/// # Errors
/// Code 2 when no registered body can be found, when the body's volume cannot
/// be measured, or when the blend is not one of the settled shapes (another
/// edge or face shape, another dihedral angle, edges sharing a vertex, an
/// asymmetric, variable, full-round or rule fillet).
pub(crate) fn compute_blend(
    comp: &Component,
    family: BlendFamily,
    sets: &[BlendSet],
    full_round_faces: &[FaceId],
) -> Result<BlendOutcome, FeatureError> {
    use crate::fillet::BlendEntity;

    let unsettled = || FeatureError::InternalValidation("the blend shape is not settled here");
    let chamfer = family == BlendFamily::Chamfer;
    let missing_key = match family {
        BlendFamily::Fillet => "FILLET_NO_EDGE_FOUND",
        BlendFamily::FullRoundFillet => "FILLET_NO_FACE_FOUND",
        BlendFamily::Chamfer => "CHAMFER_NO_EDGE_FOUND",
    };

    // The body: the owner of the first entity that resolves, or the only body.
    let first_owner = sets
        .iter()
        .flat_map(|set| set.entities.iter())
        .find_map(|entity| match entity {
            BlendEntity::Edge(edge) => comp.edge_owner(*edge),
            BlendEntity::Face(face) => comp.face_owner(*face),
            BlendEntity::Feature(_) => None,
        })
        .or_else(|| full_round_faces.iter().find_map(|f| comp.face_owner(*f)));
    let (body_id, body) = match first_owner {
        Some(owner) => owner,
        None => {
            let bodies = comp.resolved_body_geometries();
            match bodies.as_slice() {
                [only] => *only,
                _ => {
                    return Err(FeatureError::InternalValidation(
                        "the blend has no body to work on",
                    ));
                }
            }
        }
    };
    let topo = body.topology();
    let signed = crate::polyhedral::signed_volume(topo)?;
    let unchanged = |key: &'static str| -> Result<BlendOutcome, FeatureError> {
        Ok((blend_computed(signed.abs()), Some(key)))
    };

    // 1. The entities resolve to edges of this body.
    for face in full_round_faces {
        if comp.face_owner(*face).map(|(id, _)| id) != Some(body_id) {
            return unchanged(missing_key);
        }
    }
    let mut set_edges: Vec<Vec<cw_topology::EdgeId>> = Vec::with_capacity(sets.len());
    for set in sets {
        let mut edges = Vec::new();
        for entity in &set.entities {
            match entity {
                BlendEntity::Edge(edge) if comp.edge_owner(*edge).map(|o| o.0) == Some(body_id) => {
                    edges.push(*edge);
                }
                BlendEntity::Face(face) if comp.face_owner(*face).map(|o| o.0) == Some(body_id) => {
                    for &loop_id in topo.face_loops(*face) {
                        for &coedge in topo.loop_coedges(loop_id) {
                            if let Some(c) = topo.coedge(coedge) {
                                edges.push(c.edge);
                            }
                        }
                    }
                }
                _ => return unchanged(missing_key),
            }
        }
        if edges.is_empty() {
            return unchanged(missing_key);
        }
        edges.sort_by_key(|e| e.index());
        edges.dedup();
        set_edges.push(edges);
    }

    // 2. The parameters evaluate.
    let context = UnitContext::for_system(UnitSystem::CentimeterGram);
    let data_key = if chamfer {
        "CHAMFER_GENERIC_FEATURE_FAILURE"
    } else {
        "FILLET_DATA_CORRUPT"
    };
    let value = |pid: Option<ParamId>| -> Option<f64> {
        let v = comp.param(pid?)?.value(&context).ok()?;
        v.is_finite().then_some(v)
    };
    // Per set: the distances on the left and right faces, or `None` for a
    // round section with its radius.
    let mut sections: Vec<BlendSection> = Vec::with_capacity(sets.len());
    for set in sets {
        let section = match set.profile {
            BlendProfile::Round(r) => value(r).map(BlendSection::Round),
            BlendProfile::Chord(c) => {
                value(c).map(|c| BlendSection::Round(c / std::f64::consts::SQRT_2))
            }
            BlendProfile::Equal(d) => value(d).map(|d| BlendSection::Flat([d, d])),
            BlendProfile::TwoDistances(one, two, flipped) => value(one)
                .zip(value(two))
                .map(|(a, b)| BlendSection::Flat(if flipped { [b, a] } else { [a, b] })),
            BlendProfile::DistanceAndAngle(d, angle, flipped) => {
                value(d).zip(value(angle)).map(|(d, a)| {
                    let lean = d * a.tan();
                    BlendSection::Flat(if flipped { [d, lean] } else { [lean, d] })
                })
            }
            BlendProfile::Unsettled => Some(BlendSection::Unsettled),
        };
        let Some(section) = section else {
            return unchanged(data_key);
        };
        sections.push(section);
    }

    // 3. The tangency weights.
    if !chamfer {
        for set in sets {
            let Some(pid) = set.weight else {
                continue;
            };
            let Some(weight) = value(Some(pid)) else {
                return unchanged(data_key);
            };
            if !(0.1..=2.0).contains(&weight) {
                return unchanged("FILLET_TAN_WEIGHT_OUT_OF_RANGE");
            }
        }
    }

    // 4. Branching: no vertex joins three or more blended edges.
    let all_edges: Vec<cw_topology::EdgeId> = set_edges.iter().flatten().copied().collect();
    let mut uses: std::collections::HashMap<cw_topology::VertexId, usize> =
        std::collections::HashMap::new();
    for edge in &all_edges {
        let e = topo.edge(*edge).ok_or_else(unsettled)?;
        for v in [e.start, e.end] {
            *uses.entry(v).or_insert(0) += 1;
        }
    }
    if uses.values().any(|n| *n >= 3) {
        return unchanged(if chamfer {
            "CHAMFER_BRANCHING_CHAIN_ERROR"
        } else {
            "FILLET_BRANCHING_CHAIN_ERROR"
        });
    }
    if family == BlendFamily::FullRoundFillet
        || sections
            .iter()
            .any(|s| matches!(s, BlendSection::Unsettled))
        || uses.values().any(|n| *n >= 2)
    {
        return Err(unsettled());
    }

    // 5. The settled shapes, and whether each fits on its faces.
    let mut removed = 0.0;
    for (edges, section) in set_edges.iter().zip(&sections) {
        for edge in edges {
            let geometry = blend_edge(topo, *edge, signed > 0.0).ok_or_else(unsettled)?;
            let (needs, area) = match *section {
                BlendSection::Round(r) => ([r, r], (1.0 - std::f64::consts::FRAC_PI_4) * r * r),
                BlendSection::Flat([left, right]) => ([left, right], left * right / 2.0),
                BlendSection::Unsettled => return Err(unsettled()),
            };
            let tol = cw_math::Tolerance::GLOBAL.equal_point;
            let fits = needs
                .iter()
                .zip(geometry.widths)
                .all(|(need, width)| *need > tol && *need < width - tol);
            if !fits {
                if chamfer {
                    return unchanged("CHAMFER_GENERIC_FEATURE_FAILURE");
                }
                return unchanged("ASM_API_FAILED");
            }
            removed += area * geometry.length;
        }
    }
    Ok((blend_computed(signed.abs() - removed), None))
}

/// The cross-section of one set once its parameters are read.
#[derive(Clone, Copy, Debug)]
enum BlendSection {
    /// A round of this radius.
    Round(f64),
    /// A flat cut: the distance on the left face, then on the right face.
    Flat([f64; 2]),
    Unsettled,
}

fn blend_computed(volume: f64) -> Computed {
    Computed {
        volume,
        radii: Vec::new(),
        start_faces: Vec::new(),
        end_faces: Vec::new(),
        side_faces: Vec::new(),
        face_areas: Vec::new(),
        topology: None,
    }
}

/// The settled geometry of one edge: a straight edge between two planar faces
/// meeting at a convex right angle. `ccw_outward` tells whether the body's loops
/// run counter-clockwise about the outward normals; the face whose loop runs
/// along the edge is then on the left of the edge.
fn blend_edge(topo: &Topology, edge: cw_topology::EdgeId, ccw_outward: bool) -> Option<BlendEdge> {
    let e = topo.edge(edge)?;
    if !matches!(e.curve, cw_geom::Curve3D::Line(_)) {
        return None;
    }
    let p0 = topo.vertex(e.start)?.point;
    let p1 = topo.vertex(e.end)?.point;
    let along = p1 - p0;
    let length = along.length();
    let t = along.try_normalized()?;
    let faces = topo.edge_faces(edge);
    let [fa, fb] = faces.as_slice() else {
        return None;
    };
    // Outward normal and loop points of each face.
    let face_data = |face: FaceId| -> Option<(Vector3, Vec<Point3>, bool)> {
        let loops = crate::polyhedral::face_loops(topo, face)?;
        let outer = loops.first()?.clone();
        let mut newell = Vector3::new(0.0, 0.0, 0.0);
        for i in 0..outer.len() {
            let a = outer[i].as_vector();
            let b = outer[(i + 1) % outer.len()].as_vector();
            newell = newell + a.cross(b);
        }
        let mut normal = newell.try_normalized()?;
        if !ccw_outward {
            normal = -normal;
        }
        let forward = topo.edge_coedges(edge).iter().find_map(|c| {
            let coedge = topo.coedge(*c)?;
            (topo.loop_(coedge.in_loop)?.face == face).then_some(coedge.forward)
        })?;
        Some((normal, outer, forward == ccw_outward))
    };
    let (na, pa, a_left) = face_data(*fa)?;
    let (nb, pb, b_left) = face_data(*fb)?;
    if a_left == b_left || na.dot(nb).abs() > 1e-9 {
        return None;
    }
    let centroid = |points: &[Point3]| {
        let n = points.len() as f64;
        let sum = points
            .iter()
            .fold(Vector3::new(0.0, 0.0, 0.0), |acc, p| acc + p.as_vector());
        sum / n
    };
    // Convex: each face lies behind the other's outward normal.
    if (centroid(&pb) - p0.as_vector()).dot(na) >= 0.0
        || (centroid(&pa) - p0.as_vector()).dot(nb) >= 0.0
    {
        return None;
    }
    let width = |points: &[Point3]| {
        points
            .iter()
            .map(|q| {
                let d = *q - p0;
                (d - t * d.dot(t)).length()
            })
            .fold(0.0_f64, f64::max)
    };
    let (wa, wb) = (width(&pa), width(&pb));
    let widths = if a_left { [wa, wb] } else { [wb, wa] };
    Some(BlendEdge { length, widths })
}
