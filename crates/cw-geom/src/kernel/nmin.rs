//! The kernel's general minimiser: a compass search with a gradient-like trial step.
//!
//! It minimises `f` over the points where `feasible` is positive, starting from a point and
//! one step length per coordinate. Each round probes one step either way along every
//! coordinate; when every probe is feasible it also tries a step along the unit difference
//! of the probe values, scaled coordinate by coordinate by the steps. The best strictly
//! smaller probe moves the point. A round that finds nothing better halves the steps; three
//! rounds in a row that move, or a move along the same probe as the round before, double
//! them.

// The negated comparisons keep the kernel's outcome for NaN.
#![allow(clippy::neg_cmp_op_on_partial_ord)]

use super::cvec::RESNOR;

/// The kernel's search limits, as its law context holds them by default.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct NminLimits {
    /// The search stops once no step is longer than this.
    pub step_tol: f64,
    /// The most evaluations of `f` before the search stops.
    pub max_evals: i32,
}

impl Default for NminLimits {
    fn default() -> Self {
        Self {
            step_tol: 1e-14,
            max_evals: 10_000,
        }
    }
}

/// What the search ends with.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct NminResult {
    /// The best point found.
    pub x: Vec<f64>,
    /// `f` there.
    pub value: f64,
    /// The final steps, doubled.
    pub steps: Vec<f64>,
}

/// The largest absolute coordinate, `0` for none.
fn max_coord(v: &[f64]) -> f64 {
    let mut m = 0.0;
    for c in v {
        let a = c.abs();
        if !(a <= m) {
            m = a;
        }
    }
    m
}

/// `v` divided by its length; zero when the length is at most `10⁻¹⁴`.
fn unit(v: &[f64]) -> Vec<f64> {
    let l = v.iter().map(|c| c * c).sum::<f64>().sqrt();
    v.iter()
        .map(|c| if l <= 1e-14 { 0.0 } else { c / l })
        .collect()
}

/// The kernel's minimiser of `f` from `start` with the per-coordinate `steps`, keeping to
/// points where `feasible` is positive (or NaN). It stops when `f` falls under `target`,
/// when the steps shrink to the limit, after the limit of evaluations, or when the steps
/// have flipped between growing and shrinking more than `10·n` times and more than a tenth
/// of `evaluations·n`.
pub(crate) fn nmin(
    f: impl Fn(&[f64]) -> f64,
    feasible: impl Fn(&[f64]) -> f64,
    start: &[f64],
    steps: &[f64],
    target: f64,
    limits: NminLimits,
) -> NminResult {
    let n = start.len();
    let mut x = start.to_vec();
    let mut best = f(&x);
    let mut steps = steps.to_vec();
    let mut evals: i32 = 1;
    let mut fails = 0;
    let mut dir = 0;
    let mut flips: i32 = 0;
    let mut prev_last: i32 = 0;
    let ok = |c: f64| !(0.0 >= c);
    // The search runs only while a step is longer than the limit.
    let longer = |s: &[f64]| limits.step_tol < max_coord(s);
    if longer(&steps) {
        loop {
            let mut last: i32 = 0;
            let mut xp = vec![x.clone(); n];
            let mut xm = vec![x.clone(); n];
            for i in 0..n {
                xp[i][i] += steps[i];
                xm[i][i] -= steps[i];
            }
            let mut all = true;
            let (mut fp, mut fm) = (vec![0.0; n], vec![0.0; n]);
            for i in 0..n {
                fp[i] = if ok(feasible(&xp[i])) {
                    if prev_last == !(i as i32) {
                        best
                    } else {
                        evals += 1;
                        f(&xp[i])
                    }
                } else {
                    all = false;
                    f64::MAX
                };
                fm[i] = if ok(feasible(&xm[i])) {
                    if prev_last == i as i32 + 1 {
                        best
                    } else {
                        evals += 1;
                        f(&xm[i])
                    }
                } else {
                    all = false;
                    f64::MAX
                };
            }
            let mut trial = f64::MAX;
            let mut xt = Vec::new();
            if all {
                let d: Vec<f64> = (0..n).map(|i| fm[i] - fp[i]).collect();
                let d: Vec<f64> = unit(&d).iter().zip(&steps).map(|(c, s)| s * c).collect();
                if !(max_coord(&d) <= RESNOR) {
                    xt = x.iter().zip(&d).map(|(a, b)| a + b).collect();
                    let c = feasible(&xt);
                    if !(c <= 0.0) {
                        trial = f(&xt);
                        evals += 1;
                    }
                }
            }
            for i in 0..n {
                if fp[i] < best {
                    x = xp[i].clone();
                    best = fp[i];
                    last = i as i32 + 1;
                }
                if fm[i] < best {
                    x = xm[i].clone();
                    best = fm[i];
                    last = !(i as i32);
                }
            }
            let check_grow = if best <= trial {
                fails += 1;
                if last == 0 {
                    steps.iter_mut().for_each(|s| *s *= 0.5);
                    fails = 0;
                    if dir == 1 {
                        flips += 1;
                    }
                    dir = -1;
                    false
                } else {
                    true
                }
            } else {
                x = xt;
                last = 0x7fff_ffff;
                best = trial;
                fails += 1;
                true
            };
            if check_grow && (fails == 3 || (last != 0 && last == prev_last)) {
                steps.iter_mut().for_each(|s| *s *= 2.0);
                fails = 0;
                if dir == -1 {
                    flips += 1;
                }
                dir = 1;
            }
            if evals > limits.max_evals || max_coord(&steps) < 1e-14 || best < target {
                break;
            }
            let n32 = n as i32;
            if flips > n32 * 10 && f64::from(flips) > f64::from(evals * n32) * 0.1 {
                break;
            }
            if !longer(&steps) {
                break;
            }
            prev_last = last;
        }
    }
    NminResult {
        x,
        value: best,
        steps: steps.iter().map(|s| s * 2.0).collect(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn finds_the_bottom_of_a_parabola_inside_the_bounds() {
        let r = nmin(
            |x| (x[0] - 0.3) * (x[0] - 0.3),
            |x| f64::from(u8::from(0.0 <= x[0] && x[0] <= 1.0)),
            &[0.5],
            &[0.1],
            0.0,
            NminLimits::default(),
        );
        assert!((r.x[0] - 0.3).abs() < 1e-7);
    }

    #[test]
    fn stays_inside_the_bounds() {
        let r = nmin(
            |x| (x[0] + 1.0) * (x[0] + 1.0),
            |x| f64::from(u8::from(0.0 <= x[0] && x[0] <= 1.0)),
            &[0.5],
            &[0.1],
            0.0,
            NminLimits::default(),
        );
        assert!(r.x[0] >= 0.0 && r.x[0] < 1e-7);
    }
}
