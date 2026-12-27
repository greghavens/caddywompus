//! Swept sections on piecewise linear paths and arcs.
use super::{
    Component, FeatureError, Point3, SweepFeatureInput, SweepOrientationTypes, SweepProfile,
    SweepProfileMember, ValueInput, profile_plane,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::extrude::ProfileShape;
use crate::path_eval::PathEval;
use crate::revolve::{RevolveProfileItem, arc_sweep};
use crate::sections;
use cw_geom::Curve3D;

const INVALID: FeatureError =
    FeatureError::InternalValidation("the sweep section cannot follow the path");

fn profiles(c: &Component, profile: &SweepProfile) -> Option<Vec<RevolveProfileItem>> {
    let resolve = |member: &SweepProfileMember| {
        Some(match *member {
            SweepProfileMember::Profile(pid) => RevolveProfileItem::Profile(pid),
            SweepProfileMember::Face(face) => RevolveProfileItem::Face {
                body: c.face_owner(face)?.0,
                face,
            },
        })
    };
    match profile {
        SweepProfile::Profile(pid) => Some(vec![RevolveProfileItem::Profile(*pid)]),
        SweepProfile::Face(face) => Some(vec![resolve(&SweepProfileMember::Face(*face))?]),
        SweepProfile::CoPlanar(items) => items.iter().map(resolve).collect(),
    }
}

fn shape(c: &Component, item: RevolveProfileItem) -> Option<ProfileShape> {
    match item {
        RevolveProfileItem::Profile(pid) => Some(c.profile(pid)?.shape.clone()),
        RevolveProfileItem::Face { body, face } => {
            let mut loops = crate::polyhedral::face_loops(c.body_geometry(body)?.topology(), face)?;
            if loops.len() != 1 {
                return None;
            }
            Some(ProfileShape::Polygon {
                points: loops.pop()?,
                closed: true,
            })
        }
    }
}

pub(super) fn plan(
    c: &Component,
    inputs: &InputSnapshot,
    input: &SweepFeatureInput,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let Some(profile) = input.profile.as_ref() else {
        return Ok(None);
    };
    let Some((origin, normal)) = profile_plane(c, Some(profile)) else {
        return Ok(None);
    };
    let Some(items) = profiles(c, profile) else {
        return Ok(None);
    };
    let Some(path) = PathEval::new(c, &input.path) else {
        return Ok(None);
    };
    if !input.guide_surfaces.is_empty() || input.solid_body.is_some() {
        return Ok(None);
    }
    let value = |v: &ValueInput, unit: &str| match v {
        ValueInput::Real(n) => Ok(*n),
        ValueInput::Expression(text) => c.params().evaluate(text, unit, c.document_units()),
    };
    let taper = value(&input.taper_angle, "rad")?;
    if !taper.is_finite() || taper.abs() >= std::f64::consts::FRAC_PI_2 {
        return Err(INVALID);
    }
    let twist = value(&input.twist_angle, "rad")?;
    if !twist.is_finite() {
        return Err(INVALID);
    }
    let shaped = taper != 0. || twist != 0.;
    if (shaped || input.guide_rail.is_some())
        && !matches!(path.segments.as_slice(),[s] if matches!(s.curve,Curve3D::Line(_)))
    {
        return Ok(None);
    }
    let one = value(&input.distance_one, "")?;
    let two = value(&input.distance_two, "")?;
    if !(0.0..=1.0).contains(&one) || !(0.0..=1.0).contains(&two) {
        return Err(INVALID);
    }
    let (a, u) = path.at(0.).ok_or(INVALID)?;
    let solid = input.is_solid;
    let finish = |body| {
        sections::outcome(inputs, &body, input.operation, &input.participant_bodies).map(Some)
    };
    if path.segments.len() > 1
        && input.orientation == SweepOrientationTypes::Perpendicular
        && two == 0.
        && items.len() == 1
        && let Some(ProfileShape::Circle { center, radius }) = shape(c, items[0])
        && (center - a).length() < 1e-7
        && normal.dot(u).abs() > 1. - 1e-8
    {
        return finish(sections::circular_chain(
            &path,
            0.,
            one * path.total,
            &[radius],
            solid,
        )?);
    }
    if let [seg] = path.segments.as_slice() {
        let arc = match &seg.curve {
            Curve3D::Circle(c) => Some((c.center(), c.radius())),
            Curve3D::Arc(c) => Some((c.center(), c.radius())),
            _ => None,
        };
        if let Some((center, radius)) = arc {
            if input.orientation != SweepOrientationTypes::Perpendicular
                || (a - origin).dot(normal).abs() > 1e-7
            {
                return Ok(None);
            }
            let axis = (a - center).cross(u).try_normalized().ok_or(INVALID)?;
            let Some(body) = arc_sweep(c, &items, center, axis, path.total * one / radius, solid)?
            else {
                return Ok(None);
            };
            return finish(body);
        }
    }
    if !path
        .segments
        .iter()
        .all(|s| matches!(s.curve, Curve3D::Line(_)))
        || items.len() != 1
    {
        return Ok(None);
    }
    let dot = normal.dot(u);
    if dot.abs() < 1e-9 {
        return Ok(None);
    }
    let station = ((origin - a).dot(normal) / dot).clamp(0., path.total);
    if let Some(rail) = &input.guide_rail {
        if shaped || dot.abs() < 1. - 1e-9 {
            return Ok(None);
        }
        let (Some(guide), Some(profile)) = (PathEval::new(c, rail), shape(c, items[0])) else {
            return Ok(None);
        };
        let Some(body) = guided(input, &guide, profile, &path, station, one)? else {
            return Ok(None);
        };
        return finish(body);
    }
    if path.segments.len() > 1
        && (station > 1e-8 || input.orientation != SweepOrientationTypes::Perpendicular)
    {
        return Ok(None);
    }
    let reverse = if station >= path.total - 1e-8 {
        one
    } else {
        two
    };
    let from = station * (1. - reverse);
    let to = station + (path.total - station) * one;
    if to - from <= 1e-9 {
        return Err(INVALID);
    }
    if shaped && (dot.abs() < 1. - 1e-9 || (station - from > 1e-9 && to - station > 1e-9)) {
        return Ok(None);
    }
    let offset = |s: f64| (s - station).abs() * taper.tan();
    let shift = u * (from - station);
    match shape(c, items[0]) {
        Some(ProfileShape::Polygon { mut points, closed }) => {
            if closed && crate::polyhedral::newell(&points).dot(u) < 0. {
                points.reverse();
            }
            if shaped {
                if !closed {
                    return Ok(None);
                }
                let miters = crate::extrude_solid::miters(&points, u)?;
                let ring = |s: f64| -> Result<Vec<_>, FeatureError> {
                    let result: Vec<_> = points
                        .iter()
                        .zip(&miters)
                        .map(|(p, m)| *p + u * (s - station) + *m * offset(s))
                        .collect();
                    if !crate::extrude_solid::ring_keeps_shape(&points, &result, u) {
                        return Err(INVALID);
                    }
                    Ok(result)
                };
                let first = ring(from)?;
                let last = ring(to)?;
                if twist != 0. {
                    let start_angle = if station - from > 1e-9 { -twist } else { 0. };
                    return finish(twisted(
                        &first,
                        &last,
                        a + u * from,
                        u,
                        (start_angle, twist),
                        solid,
                    )?);
                }
                return finish(sections::polygon(&[first, last], true, solid)?);
            }
            let first: Vec<Point3> = points.iter().map(|p| *p + shift).collect();
            let rings = if path.segments.len() == 1 {
                let last = first.iter().map(|p| *p + u * (to - from)).collect();
                vec![first, last]
            } else {
                sections::stations(&path, from, to, first)?
            };
            finish(sections::polygon(&rings, closed, solid)?)
        }
        Some(ProfileShape::Circle { center, radius })
            if path.segments.len() == 1 && dot.abs() > 1. - 1e-9 =>
        {
            let start = center + shift;
            let r = radius + offset(from);
            let end_radius = radius + offset(to);
            if r <= 0. || end_radius <= 0. {
                return Err(INVALID);
            }
            if twist != 0. && (center - a).cross(u).length() > 1e-8 {
                let start_angle = if station - from > 1e-9 { -twist } else { 0. };
                let (rails, knots) = twist_rails(
                    &[start],
                    &[start + u * (to - from)],
                    a + u * from,
                    u,
                    (start_angle, twist),
                )?;
                let centers = &rails[0];
                // A circle is invariant under rotation around its own center.
                // Keep the seam direction fixed while its center winds about the path.
                let radial = u.arbitrary_perpendicular().normalized();
                let points: Vec<_> = centers
                    .iter()
                    .enumerate()
                    .map(|(i, c)| {
                        let t = i as f64 / (centers.len() - 1) as f64;
                        *c + radial * (r + (end_radius - r) * t)
                    })
                    .collect();
                return finish(sections::round_skin(centers, u, &points, &knots, solid)?);
            }
            if taper != 0. {
                return finish(sections::round(
                    start,
                    r,
                    start + u * (to - from),
                    end_radius,
                    solid,
                )?);
            }
            finish(sections::circular(
                (start, u),
                (start + u * (to - from), u),
                None,
                vec![radius],
                false,
                solid,
            )?)
        }
        _ => Ok(None),
    }
}

/// Each span turns by at most a quarter turn. Multiplying the angular
/// Bernstein polynomial by a linear taper adds one degree. Neighbouring
/// spans share their end control and form a single edge per corner.
fn twisted(
    first: &[Point3],
    last: &[Point3],
    origin: Point3,
    axis: cw_math::Vector3,
    angles: (f64, f64),
    solid: bool,
) -> Result<cw_brep::BRepBody, FeatureError> {
    let (controls, knots) = twist_rails(first, last, origin, axis, angles)?;
    sections::skin(&controls, TWIST_DEGREE, &knots, solid)
}

const TWIST_DEGREE: usize = 13;

fn twist_rails(
    first: &[Point3],
    last: &[Point3],
    origin: Point3,
    axis: cw_math::Vector3,
    angles: (f64, f64),
) -> Result<(Vec<Vec<Point3>>, Vec<f64>), FeatureError> {
    const DEG: usize = TWIST_DEGREE;
    let (start, turn) = angles;
    let count = (turn.abs() / std::f64::consts::FRAC_PI_2).ceil() as usize;
    if count == 0 || count > 4096 {
        return Err(INVALID);
    }
    let angle = turn / count as f64;
    let mut knots = vec![0.; DEG + 1];
    for i in 1..count {
        knots.extend([i as f64 / count as f64; DEG]);
    }
    knots.extend([1.; DEG + 1]);
    let mut controls = Vec::new();
    for (&a, &b) in first.iter().zip(last) {
        let mut rail = Vec::new();
        for span in 0..count {
            let mid = start + (span as f64 + 0.5) * angle;
            let arc = |i: usize| {
                let p = a + (b - a) * (i as f64 / count as f64);
                let v = crate::brep_build::rotate_about(p, origin, axis, mid) - origin;
                sections::angular_controls(v, axis, angle)
            };
            let lo = arc(span);
            let hi = arc(span + 1);
            for k in usize::from(span != 0)..=DEG {
                let t = k as f64 / DEG as f64;
                rail.push(origin + lo[k.min(DEG - 1)] * (1. - t) + hi[k.saturating_sub(1)] * t);
            }
        }
        rail[0] = crate::brep_build::rotate_about(a, origin, axis, start);
        *rail.last_mut().ok_or(INVALID)? =
            crate::brep_build::rotate_about(b, origin, axis, start + turn);
        controls.push(rail);
    }
    Ok((controls, knots))
}

/// For a straight coplanar rail the distance to the path varies linearly.
/// Scale both coordinates, stretch along the rail offset, or retain size.
fn guided(
    input: &SweepFeatureInput,
    guide: &PathEval,
    shape: ProfileShape,
    path: &PathEval,
    station: f64,
    fraction: f64,
) -> Result<Option<cw_brep::BRepBody>, FeatureError> {
    use super::{SweepExtentTypes, SweepProfileScalingOptions as Scaling};
    if !matches!(guide.segments.as_slice(),[s] if matches!(s.curve,Curve3D::Line(_))) {
        return Ok(None);
    }
    let (origin, axis) = path.at(station).ok_or(INVALID)?;
    let forward = station < 1e-9 || (station < path.total - 1e-9 && input.is_direction_flipped);
    let run = if forward {
        path.total - station
    } else {
        -station
    };
    let (a, _) = guide.at(0.).ok_or(INVALID)?;
    let (b, _) = guide.at(guide.total).ok_or(INVALID)?;
    let za = (a - origin).dot(axis);
    let zb = (b - origin).dot(axis);
    if (za - zb).abs() < 1e-9 || za.min(zb) > 1e-8 || za.max(zb) < -1e-8 {
        return Ok(None);
    }
    let end = if forward { za.max(zb) } else { za.min(zb) };
    if end * run <= 0. {
        return Err(INVALID);
    }
    let (travel, rail_z) = match input.extent {
        SweepExtentTypes::PerpendicularToPath => {
            let d = run.signum() * run.abs().min(end.abs()) * fraction;
            (d, d)
        }
        SweepExtentTypes::FullExtents => (run * fraction, end * fraction),
    };
    if travel.abs() < 1e-9 {
        return Err(INVALID);
    }
    let offset = |z: f64| a + (b - a) * ((z - za) / (zb - za)) - origin - axis * z;
    let start = offset(0.);
    let dir = start.try_normalized().ok_or(INVALID)?;
    let finish = offset(rail_z);
    if finish.cross(dir).length() > 1e-8 {
        return Ok(None);
    }
    let ratio = finish.dot(dir) / start.length();
    if ratio <= 1e-9 {
        return Err(INVALID);
    }
    let scale = match input.profile_scaling {
        Scaling::NoScaling => 1.,
        _ => ratio,
    };
    let solid = input.is_solid;
    let result = match shape {
        ProfileShape::Polygon { mut points, closed } => {
            if closed && crate::polyhedral::newell(&points).dot(axis) * travel < 0. {
                points.reverse();
            }
            let last = points
                .iter()
                .map(|p| {
                    let q = *p - origin;
                    let scaled = if input.profile_scaling == Scaling::Stretch {
                        dir * q.dot(dir)
                    } else {
                        q
                    };
                    *p + axis * travel + scaled * (scale - 1.)
                })
                .collect();
            sections::polygon(&[points, last], closed, solid)?
        }
        ProfileShape::Circle { center, radius }
            if input.profile_scaling != Scaling::Stretch && (center - origin).length() < 1e-8 =>
        {
            sections::round(
                center,
                radius,
                center + axis * travel,
                radius * scale,
                solid,
            )?
        }
        _ => return Ok(None),
    };
    Ok(Some(result))
}
