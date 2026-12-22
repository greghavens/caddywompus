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
        face_areas: Vec::new(),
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
