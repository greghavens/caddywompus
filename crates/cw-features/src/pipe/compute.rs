//! Circular sections on straight and constant-curvature paths.
use super::{
    Component, FRACTION_SUM_TOL, FeatureError, PipeFeatureInput, PipeSectionTypes, ValueInput,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};

use crate::path_eval::PathEval;

use cw_geom::Curve3D;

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
    let [segment] = path.segments.as_slice() else {
        return Ok(None);
    };
    if input.section_type != PipeSectionTypes::Circular {
        return Ok(None);
    }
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
    let mut radii = vec![outer];
    if input.is_hollow {
        let inner = outer - value(&input.section_thickness, "cm")?;
        if !(inner > 0. && inner < outer) {
            return Err(INVALID);
        }
        radii.push(inner);
    }
    let bend = match &segment.curve {
        Curve3D::Line(_) => None,
        Curve3D::Arc(a) => Some((a.center(), a.radius())),
        Curve3D::Circle(c) => Some((c.center(), c.radius())),
        _ => return Ok(None),
    };
    let start = if two > 0. { 1. - two } else { 0. };
    let (a, u) = path.at(start * path.total).ok_or(INVALID)?;
    let (b, v) = path.at(one * path.total).ok_or(INVALID)?;
    let full =
        (a - b).length() < 1e-8 && bend.is_some() && (one + two - 1.).abs() <= FRACTION_SUM_TOL;
    let body = crate::sections::circular((a, u), (b, v), bend, radii, full, true)?;
    crate::sections::outcome(inputs, &body, input.operation, &input.participant_bodies).map(Some)
}
