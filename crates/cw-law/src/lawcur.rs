//! A curve given by a law of one input: the kernel's law intersection curve.
//!
//! The curve's point at `t` is the law's value there and its derivatives are the law's
//! derivatives by its input. When it is made, the curve finds whether its ends meet (closed)
//! and whether its direction also carries on through them (periodic).

use cw_geom::kernel::cvec::len_sq;

use crate::base::map_into_range;
use crate::interval::RESABS;
use crate::problem::{LawError, Problems};
use crate::{Law, Result};

/// The kernel's normal resolution.
const RESNOR: f64 = 1e-10;

/// The algorithm version from which a failed evaluation is reported as a failure rather than
/// raised as an error.
const CAUGHT_FROM: i32 = 0x2143a0;

/// How the ends of the curve meet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Form {
    /// The ends are apart.
    Open,
    /// The ends meet.
    Closed,
    /// The ends meet and the direction carries on through them.
    Periodic,
}

/// What an evaluation of the curve gives.
#[derive(Clone, Debug, PartialEq)]
pub struct Evaluated {
    /// The point.
    pub point: [f64; 3],
    /// `derivs[k]` is the `(k + 1)`-th derivative; fewer than asked for where one failed.
    pub derivs: Vec<[f64; 3]>,
}

/// The kernel's law intersection curve over `[lo, hi]`.
#[derive(Clone, Debug)]
pub struct LawCurve {
    law: Law,
    lo: f64,
    hi: f64,
    form: Form,
}

/// Whether `a` and `b` point the same way within the angle whose sine is `tol`.
pub(crate) fn same_direction(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    let dot = b[0] * a[0] + a[1] * b[1] + a[2] * b[2];
    let la = len_sq(a);
    let lb = len_sq(b);
    if 0.0 > dot {
        return false;
    }
    if la * 0.999 * lb > dot * dot {
        return false;
    }
    let c = [
        a[1] * b[2] - a[2] * b[1],
        b[0] * a[2] - a[0] * b[2],
        a[0] * b[1] - b[0] * a[1],
    ];
    tol * tol * la * lb >= len_sq(c)
}

/// The kernel's test that `x` lies within `tol` of `[lo, hi]`.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn contains(lo: f64, hi: f64, x: f64, tol: f64) -> bool {
    if lo > hi {
        return false;
    }
    if x < lo - tol {
        return false;
    }
    !(tol + hi < x)
}

/// How the curve of `law` over `[lo, hi]` meets itself: open when its ends lie apart (within
/// `resabs`, box then distance), periodic when the tangents there also point the same way,
/// closed otherwise.
pub(crate) fn end_form(p: &mut dyn Problems, law: &Law, lo: f64, hi: f64) -> Result<Form> {
    let a = crate::frame::vector_side(p, law, lo, None)?;
    let b = crate::frame::vector_side(p, law, hi, None)?;
    let r = RESABS;
    let mut form = Form::Open;
    let d = [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    if d.iter().all(|&c| r >= c && c >= -r) && r * r >= d[1] * d[1] + d[0] * d[0] + d[2] * d[2] {
        let ta = crate::multicur::tangent(p, law, lo)?;
        let tb = crate::multicur::tangent(p, law, hi)?;
        form = if same_direction(ta, tb, RESNOR) {
            Form::Periodic
        } else {
            Form::Closed
        };
    }
    Ok(form)
}

impl LawCurve {
    /// The curve of `law` over `[lo, hi]`.
    pub fn new(p: &mut dyn Problems, law: Law, lo: f64, hi: f64) -> Result<Self> {
        let form = end_form(p, &law, lo, hi)?;
        Ok(Self { law, lo, hi, form })
    }

    /// The law the curve follows.
    pub fn law(&self) -> &Law {
        &self.law
    }

    /// The curve's parameter range.
    pub fn range(&self) -> (f64, f64) {
        (self.lo, self.hi)
    }

    /// How the ends meet.
    pub fn form(&self) -> Form {
        self.form
    }

    /// The point and its first `nd` derivatives at `t`, looked at from `side` (`1` above, `-1`
    /// below, `0` either); `None` where the point itself cannot be evaluated.
    pub fn evaluate(
        &self,
        p: &mut dyn Problems,
        t: f64,
        side: i32,
        nd: usize,
    ) -> Result<Option<Evaluated>> {
        let mut t = t;
        let mut side_used = 0;
        if self.form == Form::Periodic {
            if !contains(self.lo, self.hi, t, RESABS) {
                map_into_range(self.lo, self.hi, &mut t, self.hi - self.lo, 1)?;
            }
            if (t - self.lo).abs() < 1e-11 && side == -1 {
                t = self.hi;
            }
            if (t - self.hi).abs() < 1e-11 && side == 1 {
                t = self.lo;
                side_used = 1;
            }
        }
        if side_used == 0 && (side == 1 || side == -1) {
            side_used = side;
        }
        let caught = p.version() >= CAUGHT_FROM;
        let point = match crate::frame::position_side(p, &self.law, t, Some(side_used)) {
            Ok(v) => v,
            Err(e) if caught && catchable(e) => return Ok(None),
            Err(e) => return Err(e),
        };
        let mut derivs = Vec::with_capacity(nd);
        let mut d = self.law.clone();
        for _ in 0..nd {
            let next = match d.derivative(p, 0) {
                Ok(l) => l,
                Err(e) if caught && catchable(e) => break,
                Err(e) => return Err(e),
            };
            d = next;
            match crate::frame::vector_side(p, &d, t, Some(side_used)) {
                Ok(v) => derivs.push(v),
                Err(e) if caught && catchable(e) => break,
                Err(e) => return Err(e),
            }
        }
        Ok(Some(Evaluated { point, derivs }))
    }
}

/// Whether the kernel's error handler around an evaluation catches `e`: errors and stopping
/// problems are raised as errors and caught; what the kernel does not survive is not.
fn catchable(e: LawError) -> bool {
    matches!(e, LawError::Hard(_) | LawError::Problem)
}
