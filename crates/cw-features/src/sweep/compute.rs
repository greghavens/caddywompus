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

/// At each bend the two adjacent straight sections meet on the plane
/// bisecting their tangents. Projecting along the incoming tangent keeps
/// their widths unchanged on both sides.
fn stations(
    path: &PathEval,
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
    if input.guide_rail.is_some() || !input.guide_surfaces.is_empty() || input.solid_body.is_some()
    {
        return Ok(None);
    }
    let value = |v: &ValueInput, unit: &str| match v {
        ValueInput::Real(n) => Ok(*n),
        ValueInput::Expression(text) => c.params().evaluate(text, unit, c.document_units()),
    };
    if value(&input.twist_angle, "rad")? != 0. || value(&input.taper_angle, "rad")? != 0. {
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
    let shift = u * (from - station);
    match shape(c, items[0]) {
        Some(ProfileShape::Polygon { mut points, closed }) => {
            if closed && crate::polyhedral::newell(&points).dot(u) < 0. {
                points.reverse();
            }
            let first: Vec<Point3> = points.iter().map(|p| *p + shift).collect();
            let rings = if path.segments.len() == 1 {
                let last = first.iter().map(|p| *p + u * (to - from)).collect();
                vec![first, last]
            } else {
                stations(&path, from, to, first)?
            };
            finish(sections::polygon(&rings, closed, solid)?)
        }
        Some(ProfileShape::Circle { center, radius })
            if path.segments.len() == 1 && dot.abs() > 1. - 1e-9 =>
        {
            let start = center + shift;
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
