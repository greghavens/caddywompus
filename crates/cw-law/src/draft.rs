//! DRAFT: the direction a draft surface leaves a curve in.
//!
//! The first argument is the curve's derivative (a DCUR); the other eight are constants the law
//! reads once, when it is made: a draft axis, the draft angle, two angles and four directions
//! that only the kernel's fanning option (off) uses.
//!
//! Exactly, the law at `t` is the unit vector of `axis × D(t)` turned by the draft angle about
//! `D(t)`. The kernel's `use_draft_approx` option, which it leaves on, then fits a cubic spline
//! to that within `resfit` when the law is made, and the law is evaluated on the fit from then
//! on.

use crate::data::{DataKind, LawData};
use cw_geom::kernel::curve::{KernelCurve, SplineForm};
use cw_geom::kernel::spline_curve;
use cw_math::Point3;
use cw_nurbs::NurbsCurve;

use crate::domain::term_domain;
use crate::eval::eval_p;
use crate::fit::{KnotRemoval, RESFIT, law_to_spline};
use crate::frame::{cross, unit};
use crate::interval::{Interval, RESABS};
use crate::law::{Kind, Law, State, need};
use crate::problem::{LawError, Problems, Result};
use crate::registry::Class;
use crate::transf::Transf;

const RESNOR: f64 = 1e-10;

/// What a DRAFT reads from its constant arguments when it is made, and its fit.
#[derive(Clone, Debug)]
pub(crate) struct Draft {
    axis: [f64; 3],
    angle: f64,
    /// The fanning option's angles and directions, read and kept although the option is off.
    _fan: ([f64; 2], [[f64; 3]; 4]),
    pub(crate) fit: Option<LawData>,
}

fn three(v: &[f64]) -> Result<[f64; 3]> {
    match v {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(LawError::Crash("a value of three is read from fewer")),
    }
}

/// An argument's value: the kernel evaluates it with no input at all.
fn value(p: &mut dyn Problems, law: &Law) -> Result<Vec<f64>> {
    if law.take_dim()? > 0 {
        return Err(LawError::Crash(
            "a DRAFT argument that takes inputs is evaluated without any",
        ));
    }
    eval_p(p, law, &[], None)
}

/// Makes a DRAFT of `laws` (checked by the caller), with its fit.
pub(crate) fn make(p: &mut dyn Problems, laws: Vec<Option<Law>>) -> Result<Law> {
    if laws.len() < 9 {
        return Err(LawError::Crash("a DRAFT reads arguments it was not given"));
    }
    let arg = |i: usize| need(&laws[i]);
    let axis = unit(three(&value(p, arg(1)?)?)?);
    let angle = *value(p, arg(2)?)?
        .first()
        .ok_or(LawError::Crash("an empty value is read"))?;
    let a3 = *value(p, arg(3)?)?
        .first()
        .ok_or(LawError::Crash("an empty value is read"))?;
    let a4 = *value(p, arg(4)?)?
        .first()
        .ok_or(LawError::Crash("an empty value is read"))?;
    let mut dirs = [[0.0; 3]; 4];
    for (k, d) in dirs.iter_mut().enumerate() {
        *d = unit(three(&value(p, arg(5 + k)?)?)?);
    }
    let first = arg(0)?.clone();
    let law = Law::new(Kind::Multiple {
        class: Class::Draft,
        subs: Some(laws),
    });
    let mut draft = Draft {
        axis,
        angle,
        _fan: ([a3, a4], dirs),
        fit: None,
    };
    law.set_state(State::Draft(Box::new(draft.clone())));
    let mut range = Interval::EMPTY;
    term_domain(p, &first, 0, &mut range)?;
    let fitted = law_to_spline(
        p,
        &law,
        range.low,
        range.high,
        RESFIT,
        KnotRemoval::Tolerant,
    )?;
    let points: Vec<Point3> = fitted
        .points
        .iter()
        .map(|q| Point3::new(q[0], q[1], q[2]))
        .collect();
    let curve = NurbsCurve::create_non_rational(&points, 3, &fitted.knots, false)
        .map_err(|_| LawError::Unported("a fitted spline the spline type refuses"))?;
    let periodic = is_periodic(&curve)?;
    let form = if periodic {
        SplineForm::Periodic
    } else if curve.is_closed() {
        SplineForm::Closed
    } else {
        SplineForm::Open
    };
    let spline = KernelCurve::Spline {
        curve,
        form,
        subset: cw_geom::kernel::interval::Interval::unbounded(),
    };
    draft.fit = Some(LawData::with_curve(
        DataKind::Curve,
        spline,
        range.low,
        range.high,
    ));
    law.set_state(State::Draft(Box::new(draft)));
    Ok(law)
}

fn at(curve: &NurbsCurve<Point3>, t: f64, order: usize) -> Result<Vec<[f64; 3]>> {
    spline_curve::evaluate(curve, t, order).ok_or(LawError::Crash("a periodic fit is evaluated"))
}

/// The kernel's `bs3_curve_set_form`: a spline whose ends meet within `resabs` with parallel
/// tangents is periodic.
fn is_periodic(curve: &NurbsCurve<Point3>) -> Result<bool> {
    let r = curve.parameter_range();
    if r.end - r.start < RESNOR {
        return Ok(false);
    }
    let a = at(curve, r.start, 1)?;
    let b = at(curve, r.end, 1)?;
    let d = [a[0][0] - b[0][0], a[0][1] - b[0][1], a[0][2] - b[0][2]];
    for c in d {
        if !(-RESABS..=RESABS).contains(&c) {
            return Ok(false);
        }
    }
    // NaN fails the kernel's test too.
    let len2 = d[1] * d[1] + d[0] * d[0] + d[2] * d[2];
    if len2.partial_cmp(&(RESABS * RESABS)) == Some(std::cmp::Ordering::Greater) || len2.is_nan() {
        return Ok(false);
    }
    let u = unit(a[1]);
    let v = unit(b[1]);
    let dot = v[0] * u[0] + v[1] * u[1] + v[2] * u[2];
    if dot < 0.0 || dot * dot < 0.999 || dot.is_nan() {
        return Ok(false);
    }
    let c0 = v[2] * u[1] - u[2] * v[1];
    let c1 = u[2] * v[0] - v[2] * u[0];
    let c2 = u[0] * v[1] - v[0] * u[1];
    Ok(c0 * c0 + c1 * c1 + c2 * c2 <= RESNOR * RESNOR)
}

/// A DRAFT's value at `x`: on its fit once it has one, exactly while it is being fitted.
pub(crate) fn evaluate(
    p: &mut dyn Problems,
    law: &Law,
    subs: &[Option<Law>],
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let draft = match &*law.state() {
        State::Draft(d) => (**d).clone(),
        _ => return Err(LawError::Crash("a DRAFT without what it read when made")),
    };
    let t = *x
        .first()
        .ok_or(LawError::Crash("a law is evaluated with no input"))?;
    if let Some(fit) = &draft.fit {
        let Some(crate::data::Geometry::Curve(curve)) = fit.geometry() else {
            return Err(LawError::Crash("a draft fit has no curve"));
        };
        return curve
            .evaluate(t, 0, 0)
            .map(|v| v.point.to_vec())
            .ok_or(LawError::Crash("a draft fit requires a clamped spline"));
    }
    let first = need(
        subs.first()
            .ok_or(LawError::Crash("a missing law is used"))?,
    )?;
    let v = three(&eval_p(p, first, x, side)?)?;
    let c = cross(draft.axis, v);
    let turned = Transf::rotation(draft.angle, v).vector(c);
    Ok(unit(turned).to_vec())
}
