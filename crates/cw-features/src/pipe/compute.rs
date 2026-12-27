//! Pipe sections on straight and constant-curvature paths.
use super::{
    Component, FRACTION_SUM_TOL, FeatureError, PipeFeatureInput, PipeSectionTypes, ValueInput,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};

use crate::path_eval::PathEval;

use cw_geom::Curve3D;
use cw_math::Vector3;

const INVALID: FeatureError =
    FeatureError::InternalValidation("the pipe section or extent is invalid");

pub(super) fn plan(
    comp: &Component,
    inputs: &InputSnapshot,
    input: &PipeFeatureInput,
) -> Result<Option<BodyOutcome>, FeatureError> {
    let Some(path) = PathEval::new(comp, &input.path) else {
        return Ok(None);
    };
    let value = |v: &ValueInput, unit: &str| match v {
        ValueInput::Real(x) => Ok(*x),
        ValueInput::Expression(text) => comp.params().evaluate(text, unit, comp.document_units()),
    };
    let one = value(&input.distance_one, "")?;
    let mut two = if input.path.is_closed() {
        value(&input.distance_two, "")?
    } else {
        0.
    };
    if !(0.0..=1.0).contains(&one) || !(0.0..=1.0).contains(&two) {
        return Err(INVALID);
    }
    if one + two > 1. + FRACTION_SUM_TOL {
        two = 0.;
    }
    if one + two <= 0. {
        return Err(INVALID);
    }
    let outer = value(&input.section_size, "cm")? * 0.5;
    if !outer.is_finite() || outer <= 0. {
        return Err(INVALID);
    }
    let triangular = input.section_type == PipeSectionTypes::Triangular;
    let inradius = if triangular {
        outer / 3f64.sqrt()
    } else {
        outer
    };
    let mut radii = vec![inradius];
    if input.is_hollow {
        let inner = inradius - value(&input.section_thickness, "cm")?;
        if !(inner > 0. && inner < inradius) {
            return Err(INVALID);
        }
        radii.push(inner);
    }
    let start = if two > 0. { 1. - two } else { 0. };
    if path.segments.len() > 1 && input.section_type == PipeSectionTypes::Circular {
        let from = if two > 0. {
            (1. - two) * path.total
        } else {
            0.
        };
        let to = if two > 0. {
            path.total + one * path.total
        } else {
            one * path.total
        };
        let body = crate::sections::circular_chain(&path, from, to, &radii, true)?;
        return crate::sections::outcome(inputs, &body, input.operation, &input.participant_bodies)
            .map(Some);
    }
    let bend = match path.segments.as_slice() {
        [segment] => match &segment.curve {
            Curve3D::Line(_) => None,
            Curve3D::Arc(a) => Some((a.center(), a.radius())),
            Curve3D::Circle(c) => Some((c.center(), c.radius())),
            _ => return Ok(None),
        },
        segments
            if input.section_type != PipeSectionTypes::Circular
                && !input.path.is_closed()
                && segments.iter().all(|s| matches!(s.curve, Curve3D::Line(_))) =>
        {
            None
        }
        _ => return Ok(None),
    };
    let (a, u) = path.at(start * path.total).ok_or(INVALID)?;
    let (b, v) = path.at(one * path.total).ok_or(INVALID)?;
    let full =
        (a - b).length() < 1e-8 && bend.is_some() && (one + two - 1.).abs() <= FRACTION_SUM_TOL;
    let body = if input.section_type == PipeSectionTypes::Circular {
        crate::sections::circular((a, u), (b, v), bend, &radii, full, true)?
    } else {
        // Use the bend radius for the first section axis. On straight
        // paths keep a side parallel to the horizontal plane.
        let x = if let Some((center, radius)) = bend {
            (a - center) * (1. / radius)
        } else if u.z.abs() > 1. - 1e-10 {
            (Vector3::X - u * u.x).try_normalized().ok_or(INVALID)?
        } else {
            Vector3::Z.cross(u).try_normalized().ok_or(INVALID)?
        };
        let y = u.cross(x);
        let mut loops = Vec::new();
        for r in radii {
            let mut ring = if triangular {
                let half = r * 3f64.sqrt();
                vec![a - x * half - y * r, a + x * half - y * r, a + y * (2. * r)]
            } else {
                vec![
                    a - x * r - y * r,
                    a + x * r - y * r,
                    a + x * r + y * r,
                    a - x * r + y * r,
                ]
            };
            if !loops.is_empty() {
                ring.reverse();
            }
            loops.push(ring);
        }
        if let Some((center, radius)) = bend {
            if outer >= radius {
                return Err(INVALID);
            }
            crate::revolve::revolve_section(
                loops,
                center,
                x.cross(u),
                path.total * (one + two) / radius,
            )?
            .ok_or(INVALID)?
        } else {
            let mut strips = loops
                .into_iter()
                .map(|ring| crate::sections::stations(&path, 0., path.total * one, ring))
                .collect::<Result<Vec<_>, _>>()?;
            let holes = strips.split_off(1);
            crate::sections::polygon_with_holes(&strips[0], &holes, true, true)?
        }
    };
    crate::sections::outcome(inputs, &body, input.operation, &input.participant_bodies).map(Some)
}
