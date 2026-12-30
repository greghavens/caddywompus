//! A spline turned into a polyline the way the reference drawing library converts a spline
//! entity: the vertices are the curve's adaptive samples, made to a tolerance set by the
//! curve's bending and length.
//!
//! **Bending.** The curve is first sampled at `20 × (control points − 2)` equally spaced
//! parameters; the largest second derivative there, cut to `10000 / length`, is the bending
//! `k`.
//!
//! **Samples.** With precision `p`, the curve is sampled adaptively to `1 / ((p + 1) · k ·
//! (p + 1))`. When that gives fewer than `⌊(p + 2) / 2⌋ × (control points − 2)` samples, it is
//! sampled at that many equally spaced parameters instead. The 2D export converts only open
//! curves, always at precision 5.
//!
//! **Length.** The curve's length is the integral of its speed by a four-point Gauss rule on
//! each half of an interval, halving where the estimate still moves, with the reference
//! library's error bookkeeping and its correction added at the end.

use crate::span_eval::{Curve, Evaluator, Sample, sample};

/// The length of a vector, its squares summed in the reference library's order.
fn length(v: [f64; 3]) -> f64 {
    (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt()
}

/// The curve's points at `n` equally spaced parameters over its domain, the last dropped
/// when the curve is closed and its ends meet with the same tangent.
#[must_use]
pub fn uniform(curve: &Curve, n: usize) -> Vec<Sample> {
    let mut ev = Evaluator::new(curve);
    let (s, e) = (ev.start_param(), ev.end_param());
    let mut out = Vec::with_capacity(n);
    if n < 2 {
        out.push((s, ev.position(s)));
    } else {
        let last = (n - 1) as i32;
        let d = f64::from(last);
        for i in 0..n as i32 {
            let t = (f64::from(last - i) * s + f64::from(i) * e) / d;
            out.push((t, ev.position(t)));
        }
    }
    if closed_smooth(&mut ev, s, e) && !out.is_empty() {
        out.pop();
    }
    out
}

/// Closed within the point tolerance, with the same first derivative at both ends within the
/// vector tolerance.
fn closed_smooth(ev: &mut Evaluator, s: f64, e: f64) -> bool {
    let (a, b) = (ev.point(s), ev.point(e));
    let gap = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    if length(gap) > 1e-10 {
        return false;
    }
    let (da, db) = (ev.derivative(s), ev.derivative(e));
    let d = [db[0] - da[0], db[1] - da[1], db[2] - da[2]];
    d[1] * d[1] + d[0] * d[0] + d[2] * d[2] <= 1e-12 * 1e-12
}

/// The second derivative at `u`, from the span's power form, by the quotient rule in the
/// reference library's order for a rational curve.
fn second(ev: &mut Evaluator, u: f64) -> [f64; 3] {
    let h = ev.homogeneous(u, 0);
    let h1 = ev.homogeneous(u, 1);
    let h2 = ev.homogeneous(u, 2);
    if !ev.is_rational() {
        return [h2[0], h2[1], h2[2]];
    }
    let r = 1.0 / h[3];
    let p: [f64; 3] = std::array::from_fn(|c| r * h[c]);
    let d1: [f64; 3] = std::array::from_fn(|c| r * h1[c] - h1[3] * r * p[c]);
    let t = h1[3] * r;
    std::array::from_fn(|c| (r * h2[c] - (t + t) * d1[c]) - h2[3] * r * p[c])
}

/// The adaptive Gauss integration's state.
struct Quad {
    depth: i32,
    max_depth: i32,
    evals: i32,
    max_evals: i32,
    count: i32,
    tolerance: f64,
    width: f64,
    correction: f64,
    total: f64,
    step: f64,
    failed: bool,
}

impl Quad {
    fn run(&mut self, f: &mut dyn FnMut(f64) -> f64, a: f64, m: f64, b: f64, prev: f64) -> f64 {
        if self.depth >= 31 {
            self.failed = true;
            return prev;
        }
        let m2 = (m + b) * 0.5;
        self.depth += 1;
        let c = self.count;
        self.count = c * 2;
        let m1 = (a + m) * 0.5;
        let h = self.width / f64::from(c * 2);
        let o = h * 0.169990521792428;
        let f6 = f(m1 - o);
        let f7 = f(o + m1);
        let f8 = f(m2 - o);
        let f9 = f(o + m2);
        let o = h * 0.4305681557970265;
        let f10 = f(m1 - o);
        let f11 = f(o + m1);
        let f12 = f(m2 - o);
        let f13 = f(o + m2);
        let ev = self.evals;
        self.evals = ev + 8;
        let right = ((f9 + f8) * 0.326072577431273 + 0.0 + (f13 + f12) * 0.173927422568727) * h;
        let left = ((f7 + f6) * 0.326072577431273 + 0.0 + (f11 + f10) * 0.173927422568727) * h;
        let sum = right + left;
        self.step = (sum - prev) * 0.00390625;
        self.total += sum - prev;
        let mut result = sum;
        if (self.total.abs() * self.tolerance) / f64::from(self.count) < self.step.abs() {
            if self.depth < self.max_depth {
                if ev + 8 < self.max_evals {
                    let r = self.run(f, m, m2, b, right);
                    let l = self.run(f, a, m1, m, left);
                    result = r + l;
                } else {
                    self.max_evals *= 2;
                    self.max_depth = 7;
                }
            } else {
                self.failed = true;
            }
        }
        if !self.failed {
            self.depth -= 1;
            self.count /= 2;
            self.correction += self.step;
        }
        result
    }
}

/// The curve's length from `s` to `e`, to relative tolerance `tolerance`.
#[must_use]
pub fn curve_length(curve: &Curve, s: f64, e: f64, tolerance: f64) -> f64 {
    let mut ev = Evaluator::new(curve);
    let mut speed = |t: f64| length(ev.derivative(t));
    let mut q = Quad {
        depth: 0,
        max_depth: 31,
        evals: 0,
        max_evals: 500_000,
        count: 1,
        tolerance,
        width: e - s,
        correction: 0.0,
        total: 0.0,
        step: 0.0,
        failed: false,
    };
    let v = q.run(&mut speed, s, (e + s) * 0.5, e, 0.0);
    v + q.correction
}

/// The conversion's precision as the 2D export calls it.
const PRECISION: u32 = 5;

/// The polyline vertices of the open curve as the reference conversion makes them at the
/// 2D export's precision (5): when every control point lies within `1e-10` of the first
/// one's height, the samples kept at that height (the vertices of a flat polyline at that
/// elevation); otherwise every sample, as the vertices of a 3D polyline. The export hands
/// only open curves to it.
#[must_use]
pub fn vertices(curve: &Curve) -> Vec<[f64; 3]> {
    let precision = PRECISION;
    let points: Vec<[f64; 3]> = (0..curve.stored.len())
        .map(|i| curve.control_point(i))
        .collect();
    let inner = points.len().saturating_sub(2);
    let n = inner * 20;
    let probe = uniform(curve, n);
    let mut ev = Evaluator::new(curve);
    let mut bend = 0.0_f64;
    for &(t, _) in probe.iter().take(n) {
        let d = length(second(&mut ev, t));
        if d.abs() > bend {
            bend = d;
        }
    }
    let (s, e) = (ev.start_param(), ev.end_param());
    let len = curve_length(curve, s, e, 1e-10);
    let k = if bend <= 10000.0 / len {
        bend
    } else {
        10000.0 / len
    };
    let p = f64::from(precision + 1);
    let mut samples = sample(curve, s, e, 1.0 / (p * k * p));
    let least = ((precision + 2) >> 1) as usize * inner;
    let mut used = samples.len();
    if samples.len() < least {
        samples = uniform(curve, least);
        used = least;
    }
    let flat = points
        .iter()
        .skip(1)
        .all(|q| (q[2] - points[0][2]).abs() <= 1e-10);
    if !flat {
        return samples.iter().map(|&(_, q)| q).collect();
    }
    let height = points.first().map_or(0.0, |q| q[2]);
    samples
        .iter()
        .take(used)
        .map(|&(_, q)| [q[0], q[1], height])
        .collect()
}

#[cfg(test)]
mod tests {
    use super::vertices;
    use crate::span_eval::Curve;

    /// Recorded conversions of rational quadratic splines whose control points were lifted
    /// off their plane by less than (and by more than) `1e-10`: per line, the spline (`D`
    /// degree, `C` control points, `W` weights, `K` knots, as hex bits) and after `CL` the
    /// polyline's vertices.
    const VECTORS: &str = include_str!("spline_polyline_vectors.txt");

    fn parse(l: &str) -> (Curve, Vec<[f64; 3]>) {
        let h = |s: &str| f64::from_bits(u64::from_str_radix(s, 16).unwrap());
        let mut parts = l.split(" CL ").nth(1).unwrap().split('|');
        parts.next();
        let want = parts
            .map(|g| {
                let v: Vec<f64> = g.split_whitespace().map(h).collect();
                [v[0], v[1], v[2]]
            })
            .collect();
        let t: Vec<&str> = l
            .split(" SPL ")
            .nth(1)
            .unwrap()
            .split_whitespace()
            .collect();
        let n: usize = t[6].parse().unwrap();
        let points: Vec<[f64; 3]> = (0..n)
            .map(|i| [h(t[7 + 3 * i]), h(t[8 + 3 * i]), h(t[9 + 3 * i])])
            .collect();
        let weights: Vec<f64> = (0..n).map(|i| h(t[8 + 3 * n + i])).collect();
        let nk: usize = t[9 + 4 * n].parse().unwrap();
        let knots = (0..nk).map(|i| h(&t[10 + 4 * n + i][..16])).collect();
        let stored = points
            .iter()
            .zip(&weights)
            .map(|(p, &w)| p.map(|v| v * w))
            .collect();
        let curve = Curve {
            degree: t[2].parse().unwrap(),
            knots,
            knot_tolerance: 1e-9,
            stored,
            weights,
            rational: true,
            periodic: false,
        };
        (curve, want)
    }

    #[test]
    fn nearly_flat_splines_convert_as_recorded() {
        let mut count = 0;
        for l in VECTORS.lines() {
            let (curve, want) = parse(l);
            let got = vertices(&curve);
            assert_eq!(got.len(), want.len(), "{}", &l[..8]);
            for (g, w) in got.iter().zip(&want) {
                assert_eq!(g.map(f64::to_bits), w.map(f64::to_bits), "{}", &l[..8]);
            }
            count += 1;
        }
        assert_eq!(count, 27);
    }
}
