//! Circular sections on straight and constant-curvature paths.
use super::{
    Component, FRACTION_SUM_TOL, FeatureError, FeatureOperations, PipeFeatureInput,
    PipeSectionTypes, ValueInput,
};
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::brep_build::BodyBuilder;
use crate::copy_ops::Work;
use crate::path_eval::PathEval;
use cw_brep::BRepBody;
use cw_geom::{Curve3D, Cylinder, Plane, Surface, Torus};
use cw_math::eval::SurfaceEvaluator;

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
    let mut builder = BodyBuilder::new()?;
    let shell = builder.shell(true, false)?;
    let mut first = Vec::new();
    let mut last = Vec::new();
    for (i, r) in radii.into_iter().enumerate() {
        let inner = i != 0;
        let shell = if inner && full {
            builder.shell(true, true)?
        } else {
            shell
        };
        let (surface, out, end_out) = if let Some((center, major)) = bend {
            if major <= outer {
                return Err(INVALID);
            }
            let out = (a - center).normalized();
            let torus = Torus::create(center, out.cross(u), major, r).map_err(|_| INVALID)?;
            (Surface::Torus(torus), out, (b - center).normalized())
        } else {
            let out = u.arbitrary_perpendicular().normalized();
            (
                Surface::Cylinder(Cylinder::create(a, u, r).map_err(|_| INVALID)?),
                out,
                out,
            )
        };
        let point = a + out * r;
        let normal = surface
            .parameter_at_point(point)
            .and_then(|uv| surface.normal_at_parameter(uv))
            .map_err(|_| INVALID)?;
        let face = if full {
            builder.closed_face(shell, surface)?
        } else {
            let e0 = builder.circle_through(a, u, point)?;
            let e1 = builder.circle_through(b, v, b + end_out * r)?;
            first.push(vec![(e0, inner)]);
            last.push(vec![(e1, !inner)]);
            builder.face(shell, surface, &[vec![(e0, !inner)], vec![(e1, inner)]])?
        };
        if (normal.dot(out) < 0.) != inner {
            builder.reverse_face(face)?;
        }
    }
    if !full {
        for (p, n, loops) in [(a, -u, first), (b, v, last)] {
            builder.face(
                shell,
                Surface::Plane(Plane::create(p, n).map_err(|_| INVALID)?),
                &loops,
            )?;
        }
    }
    let body = BRepBody::from_built_topology(builder.finish()?);
    let mut work = Work::new(inputs);
    work.apply(&body, input.operation, &input.participant_bodies)?;
    let mut outcome = work.outcome(&[]);
    outcome.new_component = input.operation == FeatureOperations::NewComponentFeatureOperation;
    Ok(Some(outcome))
}
