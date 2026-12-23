//! MINROT: a vector carried along a curve with as little rotation as the kernel's stepping
//! allows. When it is made, the kernel steps the starting vector through evenly spaced samples
//! of the curve's range and keeps each; evaluating steps from the nearest sample below.

use crate::deriv::derivative;
use crate::eval::{eval_p, eval1};
use crate::frame::{cross, len, unit};
use crate::law::{Law, State};
use crate::problem::{LawError, Problems, Result, truncate};

/// The kernel's default number of samples (its `min_rot_samples` option).
const SAMPLES: i32 = 1000;
/// `cos 1°`: a corrected step is kept only when it is within this of the plain one.
const KEEP: f64 = 0.999_847_695_2;

fn three(v: &[f64]) -> Result<[f64; 3]> {
    match v {
        [a, b, c, ..] => Ok([*a, *b, *c]),
        _ => Err(LawError::Crash("a value of three is read from fewer")),
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

/// The kernel's matrix of rows `r` times the column `v`.
fn times(r: &[[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [dot(r[0], v), dot(r[1], v), dot(r[2], v)]
}

fn transpose(r: &[[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [r[0][0], r[1][0], r[2][0]],
        [r[0][1], r[1][1], r[2][1]],
        [r[0][2], r[1][2], r[2][2]],
    ]
}

/// Carries `v` from `t0` to `t1` along `curve`: `v` made perpendicular to the tangent at `t1`
/// and of unit length, or, when `corrected`, the kernel's rotation-minimising estimate when
/// that is within a degree of it.
pub(crate) fn step(
    p: &mut dyn Problems,
    curve: &Law,
    v: [f64; 3],
    t0: f64,
    t1: f64,
    corrected: bool,
    side: Option<i32>,
) -> Result<[f64; 3]> {
    let p0 = three(&eval_p(p, curve, &[t0], side)?)?;
    let p1 = three(&eval_p(p, curve, &[t1], side)?)?;
    let chord = unit([p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2]]);
    let n = unit(cross(v, chord));
    let b = cross(chord, n);
    let m = [b, chord, n];
    let d = derivative(p, curve, 0)?;
    let d0 = three(&eval_p(p, &d, &[t0], side)?)?;
    let d1 = three(&eval_p(p, &d, &[t1], side)?)?;
    let a0 = unit(times(&m, d0));
    let a1 = unit(times(&m, d1));
    let plain = unit(cross(cross(d1, v), d1));
    let k = a0[0] * a1[2] - a0[2] * a1[0];
    if !corrected || k.abs() <= 1e-12 || k.is_nan() {
        return Ok(plain);
    }
    let alpha = (a0[1] * a1[2] + a0[2] * a1[1]) / k;
    let beta = (a0[0] * a1[1] + a0[1] * a1[0]) / k;
    let root = -((alpha * alpha + 1.0) + beta * beta).sqrt();
    let q = [-alpha / root, 1.0 / root, beta / root];
    let back = transpose(&m);
    let u = times(&back, q);
    let g = times(&back, [q[0] - 0.0, q[1] - 2.0 / root, q[2] - 0.0]);
    let h = unit(cross(d1, g));
    let along = dot(u, v);
    let turn = cross(u, v);
    let mut l = len(turn);
    if dot(turn, a0) < 0.0 {
        l = -l;
    }
    let candidate = [
        g[0] * along + l * h[0],
        g[1] * along + l * h[1],
        g[2] * along + l * h[2],
    ];
    if KEEP > dot(candidate, plain) {
        Ok(plain)
    } else {
        Ok(candidate)
    }
}

/// The ends of the range a MINROT's samples span.
fn ends(p: &mut dyn Problems, subs: &[Option<Law>]) -> Result<(f64, f64)> {
    let at = |i: usize| {
        subs.get(i)
            .and_then(Option::as_ref)
            .ok_or(LawError::Crash("a MINROT is missing a law"))
    };
    let t0 = eval1(p, at(2)?, 1.0)?;
    let t1 = eval1(p, at(3)?, 1.0)?;
    Ok((t0, t1))
}

/// The frames a MINROT over `subs` (curve, starting vector, start, end) keeps when it is made.
pub(crate) fn frames(
    p: &mut dyn Problems,
    subs: &[Option<Law>],
    corrected: bool,
) -> Result<Vec<[f64; 3]>> {
    let missing = LawError::Crash("a MINROT is missing a law");
    let curve = subs
        .first()
        .and_then(Option::as_ref)
        .ok_or(missing.clone())?;
    let start = subs.get(1).and_then(Option::as_ref).ok_or(missing)?;
    let v0 = three(&eval_p(p, start, &[0.0], None)?)?;
    let (t0, t1) = ends(p, subs)?;
    let n = SAMPLES;
    let mut out = Vec::with_capacity(usize::try_from(n).unwrap_or(0));
    out.push(v0);
    let span = f64::from(n - 1);
    for i in 1..n {
        let a = (f64::from(i - 1) / span) * (t1 - t0) + t0;
        let b = (f64::from(i) / span) * (t1 - t0) + t0;
        let prev = out[out.len() - 1];
        out.push(step(p, curve, prev, a, b, corrected, None)?);
    }
    Ok(out)
}

/// A MINROT's value at `x`: the frame stepped from the nearest sample below.
pub(crate) fn evaluate(
    p: &mut dyn Problems,
    law: &Law,
    subs: &[Option<Law>],
    x: &[f64],
    side: Option<i32>,
) -> Result<Vec<f64>> {
    let (frames, corrected) = match &*law.state() {
        State::MinRotation { frames, corrected } => (frames.clone(), *corrected),
        _ => return Err(LawError::Crash("a MINROT kept no frames")),
    };
    let curve = subs
        .first()
        .and_then(Option::as_ref)
        .ok_or(LawError::Crash("a MINROT is missing a law"))?;
    let (t0, t1) = ends(p, subs)?;
    let x0 = *x
        .first()
        .ok_or(LawError::Crash("a MINROT is evaluated with no input"))?;
    let n = i32::try_from(frames.len()).unwrap_or(i32::MAX);
    let span = t1 - t0;
    let mut i = truncate((x0 - t0) / (span / f64::from(n - 1)));
    if i < 0 {
        i = 0;
    }
    if n <= i {
        i = n - 1;
    }
    let from = frames[usize::try_from(i).unwrap_or(0)];
    let at = (f64::from(i) * span) / f64::from(n - 1) + t0;
    Ok(step(p, curve, from, at, x0, corrected, side)?.to_vec())
}

impl Law {
    /// For a MINROT, switches the rotation-minimising correction on or off and works out its
    /// frames again, as the kernel's `set_alt_eval` does; any other law is left as it is.
    ///
    /// # Errors
    ///
    /// What stepping the frames raises.
    pub fn set_alt_eval(&self, p: &mut dyn Problems, on: bool) -> Result<()> {
        let crate::law::Kind::Multiple {
            class: crate::registry::Class::MinRotation,
            subs: Some(subs),
        } = self.kind()
        else {
            return Ok(());
        };
        let frames = frames(p, subs, on)?;
        self.set_state(State::MinRotation {
            frames,
            corrected: on,
        });
        Ok(())
    }
}
