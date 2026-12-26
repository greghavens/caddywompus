//! Evaluating laws, as the kernel's evaluators do.
//!
//! [`evaluate`] gives a law's outputs at a point of its inputs. A point with fewer inputs than
//! a law reads is input the kernel does not survive (it reads past its argument). Errors the
//! kernel raises while evaluating (a square root of a negative number, a division by zero)
//! are [`LawError::Hard`] with its codes.
//!
//! The elementary functions are the platform's; the kernel's are its runtime's. They agree
//! but for the last bit in rare cases.

// The kernel's comparisons are negated ones in places, and NaN goes where they send it.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use crate::cyclide::{self, Cyc};
use crate::data::{DataKind, LawData};
use crate::law::{Kind, Law};
use crate::problem::{LawError, Problems, Result, Session, truncate};
use crate::registry::Class;
use crate::transf::{Transf, unit};

/// The angular tolerance the kernel's evaluators use (its default).
pub(crate) const RESNOR: f64 = 1e-10;

const PI: f64 = std::f64::consts::PI;
const HALF_PI: f64 = std::f64::consts::FRAC_PI_2;

pub(crate) const PAST_INPUTS: LawError =
    LawError::Crash("a law reads more inputs than it is given");
const NO_LAW: LawError = LawError::Crash("a missing law is used");

pub(crate) fn hard(code: u32) -> LawError {
    LawError::Hard(code)
}

/// The law's first output at the one-input point `x` (the kernel's `eval`).
pub(crate) fn eval1(p: &mut dyn Problems, law: &Law, x: f64) -> Result<f64> {
    first(p, law, &[x], None)
}

/// The law's first output at `x`.
pub(crate) fn first(p: &mut dyn Problems, law: &Law, x: &[f64], side: Option<i32>) -> Result<f64> {
    Ok(*eval_p(p, law, x, side)?.first().ok_or(NO_LAW)?)
}

fn sub_first(p: &mut dyn Problems, law: &Option<Law>, x: &[f64], side: Option<i32>) -> Result<f64> {
    first(p, law.as_ref().ok_or(NO_LAW)?, x, side)
}

fn sub_all(
    p: &mut dyn Problems,
    law: &Option<Law>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    eval_p(p, law.as_ref().ok_or(NO_LAW)?, x, side)
}

fn input(x: &[f64], i: usize) -> Result<f64> {
    x.get(i).copied().ok_or(PAST_INPUTS)
}

/// The law's outputs at `x`; `side` is the side a law with a jump is evaluated from (`-1`
/// below, `1` above). Problems met on the way stop the evaluation.
pub fn evaluate(law: &Law, x: &[f64], side: Option<i32>) -> Result<Vec<f64>> {
    let mut session = Session::STOP;
    eval_p(&mut session, law, x, side)
}

/// [`evaluate`], reporting problems met on the way to `problems`.
pub fn evaluate_with(
    problems: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    eval_p(problems, law, x, side)
}

/// The law's outputs at `x`; `side` is the side a law with a jump is evaluated from (`-1`
/// below, `1` above).
pub(crate) fn eval_p(
    p: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    match law.kind() {
        Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
        Kind::Constant { value, .. } => Ok(vec![*value]),
        Kind::Identity { index, .. } => {
            let i = usize::try_from(*index).map_err(|_| PAST_INPUTS)?;
            Ok(vec![input(x, i)?])
        }
        Kind::Unary {
            class: class @ (Class::Frenet | Class::Norm | Class::Size | Class::Surfnorm),
            ..
        } => match law.helper() {
            Some(h) => eval_p(p, h, x, side),
            // FRENET and NORM leave the result untouched when they built nothing; SIZE and
            // SURFNORM call through the missing law.
            None if matches!(class, Class::Frenet | Class::Norm) => {
                Err(LawError::Crash("a result that was never written is read"))
            }
            None => Err(LawError::Crash("a missing law is evaluated")),
        },
        Kind::Unary { class, sub } => unary(p, *class, sub, x, side),
        Kind::Multiple {
            class: class @ (Class::Bend | Class::TwistPath | Class::Unbend),
            ..
        } => match law.helper() {
            Some(h) => eval_p(p, h, x, side),
            // TWIST leaves the result untouched when it built nothing; BEND and UNBEND call
            // through the missing law.
            None if *class == Class::TwistPath => {
                Err(LawError::Crash("a result that was never written is read"))
            }
            None => Err(LawError::Crash("a missing law is evaluated")),
        },
        Kind::Binary { class, left, right } => binary(p, law, *class, left, right, x, side),
        Kind::Multiple {
            class: Class::Derivative,
            subs,
        } => derivative(p, law, subs.as_deref(), x, side),
        Kind::Multiple {
            class: Class::MinRotation,
            subs,
        } => crate::minrot::evaluate(p, law, subs.as_deref().ok_or(NO_LAW)?, x, side),
        Kind::Multiple {
            class: Class::MultipleCurve,
            subs,
        } => crate::multicur::evaluate(p, law, subs.as_deref().ok_or(NO_LAW)?, x, side),
        Kind::Multiple {
            class: Class::MultipleCurveperp,
            subs,
        } => crate::multicur::evaluate_perp(p, law, subs.as_deref().ok_or(NO_LAW)?, x, side),
        Kind::Multiple {
            class: Class::Draft,
            subs,
        } => crate::draft::evaluate(p, law, subs.as_deref().ok_or(NO_LAW)?, x, side),
        Kind::Multiple {
            class: Class::Surfvec,
            subs,
        } => surfvec(p, law, subs.as_deref(), x, side),
        Kind::Multiple { class, subs } => multiple(p, *class, subs.as_deref(), x, side),
        Kind::MultipleData {
            class: class @ (Class::Rotate | Class::Transform),
            data,
        } => {
            let inner = data
                .first()
                .and_then(crate::data::LawData::held_law)
                .ok_or(NO_LAW)?;
            let v = eval_p(p, inner, x, side)?;
            let first = *v
                .first()
                .ok_or(LawError::Crash("a result that was never written is read"))?;
            let v = [
                first,
                v.get(1).copied().unwrap_or(0.0),
                v.get(2).copied().unwrap_or(0.0),
            ];
            let t = data.get(1).and_then(crate::data::LawData::transf);
            Ok(match (t, *class == Class::Rotate) {
                (None, _) => v.to_vec(),
                (Some(t), true) => t.vector(v).to_vec(),
                (Some(t), false) => t.position(v).to_vec(),
            })
        }
        Kind::UnaryData { class, data } => unary_data(*class, data.as_ref(), x, side),
        Kind::MultipleData { class, data } => multiple_data(p, *class, data, x, side),
    }
}

const NO_DATA: LawError = LawError::Crash("a missing data item is used");

/// The side a data law passes on to its item: the caller's, or none (0).
fn side_of(side: Option<i32>) -> i32 {
    side.unwrap_or(0)
}

/// The laws over one data item.
fn unary_data(
    class: Class,
    data: Option<&LawData>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    use crate::geometry as g;
    let item = data.ok_or(NO_DATA)?;
    match class {
        Class::Spline => Ok(item.spline_data()?.evaluate(input(x, 0)?, side_of(side))),
        Class::Patterntrans => {
            let transform = item.pattern_transform(x)?;
            let mut values = Vec::with_capacity(13);
            values.extend(transform.matrix);
            values.extend(transform.translation);
            values.push(transform.scale);
            Ok(values)
        }
        Class::Pcurve => Ok(g::pcurve_eval(item, input(x, 0)?, 0)?.to_vec()),
        Class::Curve | Class::MinrotRail | Class::Wire => {
            Ok(g::curve_eval(item, input(x, 0)?, 0, side_of(side))?.to_vec())
        }
        Class::Curvature => Ok(vec![g::path_curvature(item, input(x, 0)?)?]),
        Class::DistanceI | Class::IntersectI => {
            let (a, b) = (input(x, 0)?, input(x, 1)?);
            let p = g::curve_eval(item, a, 0, side_of(side))?;
            let q = g::curve_eval(item, b, 0, side_of(side))?;
            let d = [p[0] - q[0], p[1] - q[1], p[2] - q[2]];
            if class == Class::DistanceI {
                Ok(vec![(d[1] * d[1] + d[0] * d[0] + d[2] * d[2]).sqrt()])
            } else {
                let dt = a - b;
                // The negated comparison keeps the kernel's outcome for NaN.
                #[allow(clippy::neg_cmp_op_on_partial_ord)]
                let close = !(crate::interval::RESABS <= dt.abs());
                if close {
                    Ok(vec![10_000_000_000.0])
                } else {
                    Ok(vec![(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]) / (dt * dt)])
                }
            }
        }
        Class::Surface if item.kind() == DataKind::Surface => {
            Ok(g::surface_eval(item, [input(x, 0)?, input(x, 1)?])?
                .point
                .to_vec())
        }
        Class::GaussianCurvature
        | Class::MeanCurvature
        | Class::MaxCurvature
        | Class::MinCurvature
            if item.kind() == DataKind::Surface =>
        {
            use g::SurfaceCurvature as S;
            let which = match class {
                Class::GaussianCurvature => S::Gaussian,
                Class::MeanCurvature => S::Mean,
                Class::MaxCurvature => S::Max,
                _ => S::Min,
            };
            Ok(vec![g::surface_curvature(
                item,
                [input(x, 0)?, input(x, 1)?],
                which,
            )?])
        }
        Class::Bs3Surface if item.kind() == DataKind::Surface => {
            Ok(g::surface_spline_position(item, [input(x, 0)?, input(x, 1)?])?.to_vec())
        }
        _ => Err(LawError::Unported(
            "evaluating a law over this kind of item",
        )),
    }
}

/// The laws over a data item and laws (the order of a derivative, a parameter law).
fn multiple_data(
    p: &mut dyn Problems,
    class: Class,
    data: &[LawData],
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    use crate::geometry as g;
    let item = data.first().ok_or(NO_DATA)?;
    let held = |i: usize| -> Result<&Law> { data.get(i).and_then(LawData::held_law).ok_or(NO_LAW) };
    match class {
        Class::Dpcurve => {
            let order = truncate(eval1(p, held(1)?, 1.0)?);
            Ok(g::pcurve_eval(item, input(x, 0)?, order)?.to_vec())
        }
        Class::Dcurve | Class::Dwire => {
            let which = truncate(eval1(p, held(1)?, 1.0)?);
            Ok(g::curve_eval(item, input(x, 0)?, which, side_of(side))?.to_vec())
        }
        Class::Dsurface if item.kind() == DataKind::Surface => {
            let du = truncate(eval1(p, held(1)?, 0.0)?);
            let dv = truncate(eval1(p, held(2)?, 0.0)?);
            let d = g::surface_eval(item, [input(x, 0)?, input(x, 1)?])?;
            let v = match (du, dv) {
                (0, 0) => d.point,
                (0, 1) => d.derivs[0][1],
                (0, 2) => d.derivs[1][2],
                (1, 0) => d.derivs[0][0],
                (1, 1) => d.derivs[1][1],
                (2, 0) => d.derivs[1][0],
                _ => return Err(hard(0x17701)),
            };
            Ok(v.to_vec())
        }
        // The mapped law: the law of item 0 at `(e − s)·x + s` for the range `s..e` of item 1.
        Class::Map => {
            let (s, e) = data.get(1).ok_or(NO_DATA)?.range();
            let t = (e - s) * input(x, 0)? + s;
            eval_p(p, held(0)?, &[t], side)
        }
        // The parameter on a curve item at the length given by law 2 from the parameter law 1
        // gives.
        Class::LengthParam if item.kind().type_id() == 3 => {
            let start = first(p, held(1)?, x, side)?;
            let len = first(p, held(2)?, x, side)?;
            Ok(vec![g::curve_length_param(item, start, len)?])
        }
        // The parameter of the foot on a curve item of the point law 1 gives, near the
        // parameter law 2 gives when there is one.
        Class::Curveperp if item.kind().type_id() == 3 => {
            let pos = point_of(&eval_p(p, held(1)?, x, side)?)?;
            let guess = if data.len() == 3 {
                Some(first(p, held(2)?, x, side)?)
            } else {
                None
            };
            Ok(vec![g::curve_point_perp(item, pos, guess)?])
        }
        // The parameters of the foot on a surface item of the point law 1 gives, near the
        // parameters law 2 gives when there is one.
        Class::Surfperp if item.kind() == DataKind::Surface => {
            let pos = point_of(&eval_p(p, held(1)?, x, side)?)?;
            let guess = if data.len() == 3 {
                match eval_p(p, held(2)?, x, side)?.as_slice() {
                    [u, v, ..] => Some([*u, *v]),
                    _ => {
                        return Err(LawError::Crash(
                            "a law with fewer than two outputs gives parameters",
                        ));
                    }
                }
            } else {
                None
            };
            Ok(g::surface_point_perp(item, pos, guess)?.to_vec())
        }
        _ => Err(LawError::Unported(
            "evaluating a law over this kind of item",
        )),
    }
}

/// The first three outputs of a law, as a point.
fn point_of(v: &[f64]) -> Result<[f64; 3]> {
    match v {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(LawError::Crash(
            "a law with fewer than three outputs gives a point",
        )),
    }
}

fn unary(
    p: &mut dyn Problems,
    class: Class,
    sub: &Option<Law>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    use Class as C;
    if class == C::Negate {
        let s = sub.as_ref().ok_or(NO_LAW)?;
        if s.return_dim()? == 1 {
            return Ok(vec![-first(p, s, x, side)?]);
        }
        return Ok(eval_p(p, s, x, side)?.into_iter().map(|v| -v).collect());
    }
    let v = sub_first(p, sub, x, side)?;
    let small = |a: f64, t: f64| a.abs() <= t && a.abs() != t;
    let out = match class {
        C::Abs => v.abs(),
        C::Arccos => {
            if 1.00000000001 <= v.abs() && v.abs() != 1.00000000001 {
                return Err(hard(0x17726));
            }
            if 1.0 < v {
                0.0
            } else if v < -1.0 {
                PI
            } else {
                v.acos()
            }
        }
        C::Arccosh => {
            if v <= 0.99999999999 {
                return Err(hard(0x17733));
            }
            ((v * v - 1.0).sqrt() + v).ln()
        }
        C::Arccot => {
            if v == 0.0 {
                HALF_PI
            } else {
                (1.0 / v).atan() + PI
            }
        }
        C::Arccoth => {
            if (-1.0..=1.0).contains(&v) {
                return Err(hard(0x17736));
            }
            ((v + 1.0) / (v - 1.0)).ln() * 0.5
        }
        C::Arccsc => {
            if v < 1.0 && -1.0 < v {
                return Err(hard(0x17729));
            }
            let r = 1.0 / v;
            let a = if r <= 1.0 {
                if -1.0 <= r { r.asin() } else { -HALF_PI }
            } else {
                HALF_PI
            };
            -PI - a
        }
        C::Arccsch => {
            if small(v, 1e-10) {
                return Err(hard(0x17737));
            }
            let s = (v * v + 1.0).sqrt();
            let n = if v <= 0.0 { 1.0 - s } else { s + 1.0 };
            (n / v).ln()
        }
        C::Arcsec => {
            if v < 1.0 && -1.0 < v {
                return Err(hard(0x17728));
            }
            let r = 1.0 / v;
            let a = if r <= 1.0 {
                if -1.0 <= r { r.acos() } else { PI }
            } else {
                0.0
            };
            -a
        }
        C::Arcsech => {
            if v <= 0.0 || 1.0 < v {
                return Err(hard(0x17735));
            }
            ((1.0 - v * v).sqrt() + 1.0).ln() / v
        }
        C::Arcsin => {
            if 1.00000000001 <= v.abs() && v.abs() != 1.00000000001 {
                return Err(hard(0x17727));
            }
            if 1.0 < v {
                HALF_PI
            } else if v < -1.0 {
                -HALF_PI
            } else {
                v.asin()
            }
        }
        C::Arcsinh => ((v * v + 1.0).sqrt() + v).ln(),
        C::Arctanh => {
            if 0.99999999999 < v.abs() {
                return Err(hard(0x17734));
            }
            ((v + 1.0) / (1.0 - v)).ln() * 0.5
        }
        C::Ceil => v.ceil(),
        C::Cos => v.cos(),
        C::Cosh => v.cosh(),
        C::Cot => {
            let k = (v / PI + 0.5).floor();
            if (v - k * PI).abs() < 1e-11 {
                return Err(hard(0x1772f));
            }
            (HALF_PI - v).tan()
        }
        C::Coth => {
            let t = v.tanh();
            if small(t, 1e-11) {
                return Err(hard(0x17731));
            }
            1.0 / t
        }
        C::Csc => {
            let s = v.sin();
            if small(s, 1e-11) {
                return Err(hard(0x17730));
            }
            1.0 / s
        }
        C::Csch => {
            if 200.0 < v.abs() {
                0.0
            } else {
                let s = v.sinh();
                if small(s, 1e-11) {
                    return Err(hard(0x17732));
                }
                1.0 / s
            }
        }
        C::Even => {
            let i = truncate(v);
            bool_value(f64::from(i) == v && f64::from(i / 2 * 2) == v)
        }
        C::Exp => v.exp(),
        C::Floor => v.floor(),
        C::Int => bool_value(f64::from(truncate(v)) == v),
        C::NaturalLog => {
            if v <= 0.0 {
                return Err(hard(0x1772a));
            }
            v.ln()
        }
        C::Not => bool_value(v == 0.0),
        C::Odd => {
            let i = truncate(v);
            bool_value(f64::from(i) == v && f64::from(i / 2 * 2) != v)
        }
        C::Prime => prime(v),
        C::Rand => {
            let c = v.cos();
            c * 100.0 - (c * 100.0).floor()
        }
        C::Sec => {
            let c = v.cos();
            if small(c, 1e-11) {
                return Err(hard(0x1772e));
            }
            1.0 / c
        }
        C::Sech => {
            if (-200.0..=200.0).contains(&v) {
                1.0 / v.cosh()
            } else {
                0.0
            }
        }
        C::Set => bool_value(!(v <= 0.0)),
        C::Sin => v.sin(),
        C::Sinh => v.sinh(),
        C::Sqrt => {
            if 0.0 <= v {
                v.sqrt()
            } else if -1e-11 < v {
                0.0
            } else {
                return Err(hard(0x1772c));
            }
        }
        C::Tan => {
            let k = ((v - HALF_PI) / PI + 0.5).floor();
            if small((v - HALF_PI) - k * PI, 1e-11) {
                return Err(hard(0x1772d));
            }
            v.tan()
        }
        C::Tanh => v.tanh(),
        _ => unreachable!("not a unary class"),
    };
    Ok(vec![out])
}

fn bool_value(b: bool) -> f64 {
    if b { 1.0 } else { 0.0 }
}

/// The kernel's prime test: odd positive whole numbers with no divisor from 3 up to the
/// single-precision square root (so 1 and 2 count as they come out of it: 1 is prime, 2 not).
fn prime(v: f64) -> f64 {
    let n = truncate(v);
    if f64::from(n) != v || n <= 0 || n == n / 2 * 2 {
        return 0.0;
    }
    if n < 4 {
        return 1.0;
    }
    let root = (n as f32).sqrt();
    let limit = if root.is_nan() || !(-2_147_483_649.0..2_147_483_648.0).contains(&root) {
        i32::MIN
    } else {
        root as i32
    };
    let mut d = 3;
    if limit < 3 {
        return 1.0;
    }
    while n % d != 0 {
        d += 1;
        if limit < d {
            return 1.0;
        }
    }
    0.0
}

fn binary(
    p: &mut dyn Problems,
    law: &Law,
    class: Class,
    left: &Option<Law>,
    right: &Option<Law>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    use Class as C;
    let same = match (left, right) {
        (Some(a), Some(b)) => std::rc::Rc::ptr_eq(&a.0, &b.0),
        _ => false,
    };
    let mut compare = |f: fn(f64, f64) -> bool| -> Result<Vec<f64>> {
        let a = sub_first(p, left, x, side)?;
        let b = sub_first(p, right, x, side)?;
        Ok(vec![bool_value(f(a, b))])
    };
    match class {
        C::And => {
            let mut a = sub_first(p, left, x, side)?;
            if a != 0.0 {
                if !same {
                    a = sub_first(p, right, x, side)?;
                }
                if a != 0.0 {
                    return Ok(vec![1.0]);
                }
            }
            Ok(vec![0.0])
        }
        C::Or => {
            let a = sub_first(p, left, x, side)?;
            let b = sub_first(p, right, x, side)?;
            Ok(vec![bool_value(!(a == 0.0 && b == 0.0))])
        }
        C::Equal => compare(|a, b| a == b),
        C::NotEqual => compare(|a, b| a != b),
        C::GreaterThan => compare(|a, b| !(a <= b)),
        C::GreaterThanOrEqual => compare(|a, b| !(a < b)),
        C::LessThan => compare(|a, b| !(b <= a)),
        C::LessThanOrEqual => compare(|a, b| !(b < a)),
        C::Exponent => {
            let base = sub_first(p, left, x, side)?;
            let mut power = base;
            if !same {
                power = sub_first(p, right, x, side)?;
            }
            if base == 0.0 && power <= 0.0 {
                return Err(hard(0x1773e));
            }
            if base < 0.0 {
                let whole = (power + 0.5).floor();
                let off = power - whole;
                power = whole;
                if 1e-11 <= off.abs() && off.abs() != 1e-11 {
                    return Err(hard(0x1773e));
                }
            }
            Ok(vec![base.powf(power)])
        }
        C::Composite => {
            let inner = sub_all(p, right, x, side)?;
            sub_all(p, left, &inner, side)
        }
        C::Division => division(p, left, right, x, side),
        C::Plus | C::Minus => sum(p, law, class == C::Plus, (left, right), same, x, side),
        C::Times => times(p, left, right, same, x, side),
        _ => unreachable!("not a binary class"),
    }
}

fn division(
    p: &mut dyn Problems,
    left: &Option<Law>,
    right: &Option<Law>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let l = left.as_ref().ok_or(NO_LAW)?;
    if l.return_dim()? == 1 {
        let a = sub_first(p, left, x, side)?;
        let b = sub_first(p, right, x, side)?;
        if 1e-15 <= a.abs() || 1e-15 <= b.abs() {
            if 1e-11 <= b.abs() {
                return Ok(vec![a / b]);
            }
            return Err(hard(0x1771c));
        }
        // For a vanishing pair the kernel differentiates with respect to
        // the first input and evaluates both derivatives without a side.
        let dl = l.derivative(p, 0)?;
        let dr = right.as_ref().ok_or(NO_LAW)?.derivative(p, 0)?;
        let da = first(p, &dl, x, None)?;
        let db = first(p, &dr, x, None)?;
        if da.abs() >= 1e-15 || db.abs() >= 1e-15 {
            return Ok(vec![da / db]);
        }
        return Err(hard(0x1773a));
    }
    let num = eval_p(p, l, x, side)?;
    let mut d = sub_first(p, right, x, side)?;
    let mut out = Vec::with_capacity(num.len());
    for v in num {
        if (0.0..1e-15).contains(&d) {
            d = 1e-15;
        }
        if d < 0.0 && -1e-15 < d {
            d = -1e-15;
        }
        out.push(v / d);
    }
    Ok(out)
}

fn sum(
    p: &mut dyn Problems,
    law: &Law,
    plus: bool,
    (left, right): (&Option<Law>, &Option<Law>),
    same: bool,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let (l, r) = (left.as_ref().ok_or(NO_LAW)?, right.as_ref().ok_or(NO_LAW)?);
    let (nl, nr) = (l.return_dim()?, r.return_dim()?);
    if nl == 1 && nr == 1 {
        let a = first(p, l, x, side)?;
        if plus && same {
            return Ok(vec![a + a]);
        }
        let b = first(p, r, x, side)?;
        return Ok(vec![if plus { a + b } else { a - b }]);
    }
    let n = usize::try_from(law.return_dim()?).unwrap_or(0);
    let mut out = vec![0.0; n];
    let at = |v: &[f64], i: usize| v.get(i).copied().unwrap_or(0.0);
    if nl == 1 {
        let a = first(p, l, x, side)?;
        let b = eval_p(p, r, x, side)?;
        if n > 0 {
            out[0] = if plus { a + b[0] } else { a - b[0] };
        }
        for (i, o) in out.iter_mut().enumerate().skip(1) {
            *o = if plus { at(&b, i) } else { -at(&b, i) };
        }
    } else if nr == 1 {
        let a = eval_p(p, l, x, side)?;
        let b = first(p, r, x, side)?;
        if n > 0 {
            out[0] = if plus { a[0] + b } else { a[0] - b };
        }
        for (i, o) in out.iter_mut().enumerate().skip(1) {
            *o = at(&a, i);
        }
    } else {
        let a = eval_p(p, l, x, side)?;
        let b = eval_p(p, r, x, side)?;
        for (i, o) in out.iter_mut().enumerate() {
            *o = if plus {
                at(&a, i) + at(&b, i)
            } else {
                at(&a, i) - at(&b, i)
            };
        }
    }
    Ok(out)
}

fn times(
    p: &mut dyn Problems,
    left: &Option<Law>,
    right: &Option<Law>,
    same: bool,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let (l, r) = (left.as_ref().ok_or(NO_LAW)?, right.as_ref().ok_or(NO_LAW)?);
    let (nl, nr) = (l.return_dim()?, r.return_dim()?);
    if nl == 1 && nr == 1 {
        let a = first(p, l, x, side)?;
        if same {
            return Ok(vec![a * a]);
        }
        return Ok(vec![a * first(p, r, x, side)?]);
    }
    if nl == 1 {
        let a = first(p, l, x, side)?;
        return Ok(eval_p(p, r, x, side)?.into_iter().map(|v| a * v).collect());
    }
    if nr == 1 {
        let a = eval_p(p, l, x, side)?;
        let b = first(p, r, x, side)?;
        return Ok(a.into_iter().map(|v| b * v).collect());
    }
    Err(hard(0x1771a))
}

fn nth(subs: Option<&[Option<Law>]>, i: usize) -> Result<&Law> {
    subs.and_then(|s| s.get(i))
        .and_then(Option::as_ref)
        .ok_or(NO_LAW)
}

fn multiple(
    p: &mut dyn Problems,
    class: Class,
    subs: Option<&[Option<Law>]>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    use Class as C;
    let count = subs.map_or(0, <[_]>::len);
    match class {
        C::Arctan => {
            if count == 1 {
                return Ok(vec![first(p, nth(subs, 0)?, x, side)?.atan()]);
            }
            let b = first(p, nth(subs, 1)?, x, side)?;
            let a = first(p, nth(subs, 0)?, x, side)?;
            if a == 0.0 && b == 0.0 {
                return Err(hard(5000));
            }
            Ok(vec![a.atan2(b)])
        }
        C::Cross => {
            let (a, b) = (nth(subs, 0)?, nth(subs, 1)?);
            if std::rc::Rc::ptr_eq(&a.0, &b.0) {
                return Ok(vec![0.0, 0.0, 0.0]);
            }
            let u = m_v(p, a, x, side)?;
            let v = m_v(p, b, x, side)?;
            Ok(vec![
                u[1] * v[2] - v[1] * u[2],
                v[0] * u[2] - u[0] * v[2],
                u[0] * v[1] - v[0] * u[1],
            ])
        }
        C::Domain | C::PermanentDomain => eval_p(p, nth(subs, 0)?, x, side),
        C::Dot => dot(p, nth(subs, 0)?, nth(subs, 1)?, x, side),
        C::Log => {
            let base = first(p, nth(subs, 1)?, x, side)?;
            let v = first(p, nth(subs, 0)?, x, side)?;
            if base <= 0.0 || (base - 1.0).abs() < 1e-11 {
                return Err(hard(0x17712));
            }
            if v <= 0.0 {
                return Err(hard(0x1772b));
            }
            Ok(vec![v.ln() / base.ln()])
        }
        C::Max | C::Min => {
            let mut m = first(p, nth(subs, 0)?, x, side)?;
            for i in 1..count {
                let v = first(p, nth(subs, i)?, x, side)?;
                let better = if class == C::Max { m < v } else { v < m };
                if better {
                    m = v;
                }
            }
            Ok(vec![m])
        }
        C::Mod => {
            let a = first(p, nth(subs, 0)?, x, side)?;
            let b = first(p, nth(subs, 1)?, x, side)?;
            Ok(vec![a - (a / b).floor() * b])
        }
        C::Piecewise => {
            let mut chosen = nth(subs, count.wrapping_sub(1))?;
            let mut i = 0;
            while i + 1 < count {
                if first(p, nth(subs, i)?, x, side)? != 0.0 {
                    chosen = nth(subs, i + 1)?;
                    break;
                }
                i += 2;
            }
            eval_p(p, chosen, x, side)
        }
        C::Postrans | C::Scaletrans | C::Vectrans => transform_law(p, class, subs, x, side),
        C::Step => step(p, subs, count, x, side),
        C::Term => {
            let values = eval_p(p, nth(subs, 0)?, x, side)?;
            let k = eval1(p, nth(subs, 1)?, 1.0)?;
            let i = truncate(k - 1.0);
            let v = usize::try_from(i)
                .ok()
                .and_then(|i| values.get(i))
                .ok_or(LawError::Crash("a TERM reads past its law's outputs"))?;
            Ok(vec![*v])
        }
        C::Vector => {
            let mut out = Vec::with_capacity(count);
            for i in 0..count {
                out.push(first(p, nth(subs, i)?, x, side)?);
            }
            Ok(out)
        }
        C::ConicTroughLine => Err(hard(96000)),
        C::ConicLine => {
            let pt = m_p(p, nth(subs, 0)?, x, side)?;
            let v = m_v(p, nth(subs, 1)?, x, side)?;
            let e = first(p, nth(subs, 2)?, x, side)?;
            let f = first(p, nth(subs, 3)?, x, side)?;
            Ok(crate::roots::conic_line(pt, v, e, f)?.to_vec())
        }
        C::Cyclide => Ok(Cyc::of(p, subs.ok_or(NO_LAW)?)?.point(x)?.to_vec()),
        C::CyclidePerp => {
            Ok(cyclide::perp(&Cyc::of(p, subs.ok_or(NO_LAW)?)?, count > 3, x)?.to_vec())
        }
        C::Dcyclide => {
            let subs = subs.ok_or(NO_LAW)?;
            let (n1, n2) = cyclide::orders(p, subs)?;
            Ok(cyclide::dcyclide(&Cyc::of(p, subs)?, n1, n2, x)?.to_vec())
        }
        _ => Err(LawError::Unported("evaluating this multiple class")),
    }
}

fn three(v: Vec<f64>) -> Result<[f64; 3]> {
    match v.as_slice() {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(LawError::Crash("a law gives fewer values than are read")),
    }
}

/// SURFVEC over a surface law `S(u, v)`, a vector law `V` and a parameter law `uv`: the
/// direction `(s, t)` in the surface's parameters at `uv(x)` whose image `s·Su + t·Sv` is
/// `V(x)` projected onto the tangent plane, made unit length, then `uv(x)` itself. Where one
/// parameter derivative is shorter than `resabs` the direction is that parameter's, pointing
/// into the domain from the nearer end of the law's first term domain, and the other parameter
/// is the one at which `S` reaches furthest along `V`, a step inside that end.
fn surfvec(
    p: &mut dyn Problems,
    law: &Law,
    subs: Option<&[Option<Law>]>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    use crate::build;
    use crate::frame::{len, unit};
    use crate::interval::{Interval, RESABS};
    let s = nth(subs, 0)?;
    let su = s.derivative(p, 0)?;
    let sv = s.derivative(p, 1)?;
    let uv = eval_p(p, nth(subs, 2)?, x, side)?;
    let (u, v) = match uv.as_slice() {
        [u, v, ..] => (*u, *v),
        _ => {
            return Err(LawError::Crash(
                "a law with fewer than two outputs gives parameters",
            ));
        }
    };
    let da = m_v(p, &su, &uv, side)?;
    let db = m_v(p, &sv, &uv, side)?;
    let la = len(da);
    let lb = len(db);
    let w = m_v(p, nth(subs, 1)?, x, side)?;
    if !(RESABS > la) && !(RESABS > lb) {
        let a = unit(da);
        let b = unit(db);
        let n = [
            a[1] * b[2] - b[1] * a[2],
            a[2] * b[0] - b[2] * a[0],
            b[1] * a[0] - a[1] * b[0],
        ];
        let c = [
            n[1] * w[2] - n[2] * w[1],
            n[2] * w[0] - w[2] * n[0],
            w[1] * n[0] - n[1] * w[0],
        ];
        let t = [
            n[2] * c[1] - n[1] * c[2],
            n[0] * c[2] - n[2] * c[0],
            n[1] * c[0] - n[0] * c[1],
        ];
        // The two coordinates the normal leans least towards.
        let (i, j) = if n[2].abs() > n[1].abs() && n[2].abs() > n[0].abs() {
            (0, 1)
        } else if n[1].abs() > n[0].abs() {
            (0, 2)
        } else {
            (1, 2)
        };
        let det = b[j] * a[i] - a[j] * b[i];
        let ds = (t[i] * b[j] - t[j] * b[i]) / det;
        let dt = (t[j] * a[i] - t[i] * a[j]) / det;
        let l = (dt * dt + ds * ds).sqrt();
        return Ok(vec![ds / l, dt / l, u, v]);
    }
    let mut domain = Interval::EMPTY;
    crate::domain::term_domain(p, law, 0, &mut domain)?;
    let (lo, hi) = (domain.low, domain.high);
    // How far `S` reaches along `V` with one parameter held at `held`, as a law of the other.
    let reach = |p: &mut dyn Problems, held: f64, first: bool| -> Result<f64> {
        let held = build::konst(held);
        let free = build::x(0);
        let at = if first {
            build::multi(Class::Vector, vec![held, free])
        } else {
            build::multi(Class::Vector, vec![free, held])
        };
        let along = build::multi(
            Class::Vector,
            vec![build::konst(w[0]), build::konst(w[1]), build::konst(w[2])],
        );
        let f = build::multi(
            Class::Dot,
            vec![along, build::bin(Class::Composite, s.clone(), at)],
        );
        crate::nroot::nmax(p, &f, lo, hi)
    };
    if RESABS > lb {
        let (held, dir) = if (hi - u).abs() > (lo - u).abs() {
            (lo + RESABS, 1.0)
        } else {
            (hi - RESABS, -1.0)
        };
        let best = reach(p, held, true)?;
        Ok(vec![dir, 0.0, u, best])
    } else {
        let (held, dir) = if (hi - v).abs() > (lo - v).abs() {
            (lo + RESABS, 1.0)
        } else {
            (hi - RESABS, -1.0)
        };
        let best = reach(p, held, false)?;
        Ok(vec![0.0, dir, best, v])
    }
}

/// The kernel's DOT: two scalars give their sum, a scalar and a vector the product with the
/// vector's first value, two vectors the dot product over the longer, padding with zeros.
fn dot(p: &mut dyn Problems, a: &Law, b: &Law, x: &[f64], side: Option<i32>) -> Result<Vec<f64>> {
    let (na, nb) = (a.return_dim()?, b.return_dim()?);
    if na == 1 && nb == 1 {
        let u = first(p, a, x, side)?;
        let v = first(p, b, x, side)?;
        return Ok(vec![u + v]);
    }
    if na == 1 {
        let u = first(p, a, x, side)?;
        let v = eval_p(p, b, x, side)?;
        return Ok(vec![u * v[0]]);
    }
    let u = eval_p(p, a, x, side)?;
    if nb == 1 {
        let v = first(p, b, x, side)?;
        return Ok(vec![v * u[0]]);
    }
    let v = if std::rc::Rc::ptr_eq(&a.0, &b.0) {
        u.clone()
    } else {
        eval_p(p, b, x, side)?
    };
    let mut acc = 0.0;
    for i in 0..u.len().max(v.len()) {
        let p = u.get(i).copied().unwrap_or(0.0);
        let q = v.get(i).copied().unwrap_or(0.0);
        acc += q * p;
    }
    Ok(vec![acc])
}

fn step(
    p: &mut dyn Problems,
    subs: Option<&[Option<Law>]>,
    count: usize,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let t = input(x, 0)?;
    let mut chosen = nth(subs, count.wrapping_sub(1))?;
    let mut i = 1;
    while i < count {
        let at = eval1(p, nth(subs, i)?, 0.0)?;
        let above = match side {
            None => !(at < t) && at != t,
            Some(s) => {
                if RESNOR <= (t - at).abs() {
                    let at = eval1(p, nth(subs, i)?, 0.0)?;
                    !(at < t) && at != t
                } else if s == -1 {
                    true
                } else if s == 1 {
                    chosen = nth(subs, i + 1)?;
                    break;
                } else {
                    false
                }
            }
        };
        if above {
            chosen = nth(subs, i - 1)?;
            break;
        }
        i += 2;
    }
    eval_p(p, chosen, x, side)
}

/// A law's value as a position (the kernel's `evaluateM_P`): a scalar law that is zero at
/// 0.896543 is the origin, any other scalar law an error.
pub(crate) fn m_p(
    p: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    side: Option<i32>,
) -> Result<[f64; 3]> {
    if law.return_dim()? == 1 && first(p, law, &[0.896543], None)? == 0.0 {
        return Ok([0.0; 3]);
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17703));
    }
    three(eval_p(p, law, x, side)?)
}

/// A law's value as a vector (the kernel's `evaluateM_V`): a scalar law is the zero vector.
pub(crate) fn m_v(
    p: &mut dyn Problems,
    law: &Law,
    x: &[f64],
    side: Option<i32>,
) -> Result<[f64; 3]> {
    if law.return_dim()? == 1 {
        return Ok([0.0; 3]);
    }
    if law.return_dim()? != 3 {
        return Err(hard(0x17705));
    }
    three(eval_p(p, law, x, side)?)
}

/// A law's value as a transform (the kernel's `evaluateM_T`): a scalar law is the identity; a
/// law of 13 values gives three axes, an origin and a scale.
pub(crate) fn m_t(p: &mut dyn Problems, law: &Law, x: &[f64], side: Option<i32>) -> Result<Transf> {
    let n = law.return_dim()?;
    if n == 1 {
        return Ok(Transf::IDENTITY);
    }
    if n != 13 {
        return Err(hard(0x17709));
    }
    let v = eval_p(p, law, x, side)?;
    let a = unit([v[0], v[1], v[2]]);
    let b = unit([v[3], v[4], v[5]]);
    let c = unit([v[6], v[7], v[8]]);
    let origin = [v[9], v[10], v[11]];
    let det = ((b[0] * a[2] - a[0] * b[2]) * c[1] + (a[1] * b[2] - b[1] * a[2]) * c[0])
        + (a[0] * b[1] - b[0] * a[1]) * c[2];
    let scale = Transf::scale(v[12]);
    let frame = if 0.0 > det {
        let o = [origin[0] - 0.0, origin[1] - 0.0, origin[2] - 0.0];
        Transf::coordinate([0.0; 3], a, b)
            .then(&Transf::reflect(c))
            .then(&Transf::translate(o))
    } else {
        Transf::coordinate(origin, a, b)
    };
    Ok(scale.then(&frame))
}

fn transform_law(
    p: &mut dyn Problems,
    class: Class,
    subs: Option<&[Option<Law>]>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let (what, by) = (nth(subs, 0)?, nth(subs, 1)?);
    match class {
        Class::Postrans => {
            let pt = m_p(p, what, x, side)?;
            Ok(m_t(p, by, x, side)?.position(pt).to_vec())
        }
        Class::Vectrans => {
            let v = m_v(p, what, x, side)?;
            Ok(m_t(p, by, x, side)?.vector(v).to_vec())
        }
        _ => {
            let t = m_t(p, by, x, side)?;
            match what.return_dim()? {
                1 => Ok(vec![t.scale * first(p, what, x, side)?]),
                3 => Ok(m_v(p, what, x, side)?.iter().map(|c| c * t.scale).collect()),
                _ => Err(hard(0x17742)),
            }
        }
    }
}

/// `D(f, X<w>, k)`: the `k`-th numeric derivative of `f` by input `w`. By the first input it
/// steps to the side asked for, or, with none, away from whichever end of `f`'s range the
/// centred samples would pass; by any other input it centres its samples unless a side is
/// asked for.
fn derivative(
    p: &mut dyn Problems,
    law: &Law,
    subs: Option<&[Option<Law>]>,
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let order = truncate(eval1(p, nth(subs, 2)?, 1.0)?);
    let which = nth(subs, 1)?.take_dim()?.wrapping_sub(1);
    let f = nth(subs, 0)?;
    if which != 0 {
        return match side {
            Some(s) if s != 0 => crate::ndiff::sided(p, f, x, which, i32::from(s != -1) + 1, order),
            _ => crate::ndiff::centred(p, f, x, which, order),
        };
    }
    let to = match side {
        Some(-1) => 1,
        Some(1) => 2,
        _ => {
            let (low, high) = match *law.state() {
                crate::law::State::Range(low, high) => (low, high),
                _ => return Err(LawError::Crash("a D by its first input kept no range")),
            };
            let x0 = *x.first().ok_or(NO_LAW)?;
            let reach = f64::from(order) * 0.00015;
            let mut to = 0;
            if x0 - reach < low {
                to = 2;
            }
            if high < x0 + reach {
                to = 1;
            }
            to
        }
    };
    crate::ndiff::sided(p, f, x, 0, to, order)
}
