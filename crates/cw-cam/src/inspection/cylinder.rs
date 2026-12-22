//! Metrology cylinder fitting: the seven-parameter model (axis point, axis direction, radius),
//! the validity test against the outer-material directions, the starting axes and the
//! per-point results.

use super::fitting::{
    Lcg, MeasuredPoint, MeasuredPoints, Model, PointDeviation, V, add, arr, cross, dot, len, scale,
    sub, unit,
};

/// Cylinder model: `|(cᵢ − p) × â| + σ·rᵢ − R` (σ = 0 for the centre fit).
pub(crate) struct CylinderModel<'a> {
    pub centres: &'a [V],
    pub radii: &'a [f64],
    pub sigma: f64,
}

impl Model for CylinderModel<'_> {
    fn residual_count(&self) -> usize {
        self.centres.len()
    }
    fn residuals(&self, p: &[f64], out: &mut Vec<f64>) {
        out.clear();
        let (q, a) = ([p[0], p[1], p[2]], unit([p[3], p[4], p[5]]));
        for (c, r) in self.centres.iter().zip(self.radii) {
            out.push(len(cross(sub(*c, q), a)) + self.sigma * r - p[6]);
        }
    }
    fn jacobian(&self, p: &[f64], out: &mut Vec<Vec<f64>>) {
        out.clear();
        let (q, a) = ([p[0], p[1], p[2]], unit([p[3], p[4], p[5]]));
        for c in self.centres {
            let w = sub(*c, q);
            let along = dot(w, a);
            let radial = sub(w, scale(a, along));
            let l = len(radial);
            let u = if l == 0.0 {
                [0.0; 3]
            } else {
                scale(radial, 1.0 / l)
            };
            out.push(vec![
                -u[0],
                -u[1],
                -u[2],
                -along * u[0],
                -along * u[1],
                -along * u[2],
                -1.0,
            ]);
        }
    }
    fn normalise(&self, p: &mut [f64]) {
        let l = len([p[3], p[4], p[5]]);
        let a = if l == 0.0 {
            [1.0, 0.0, 0.0]
        } else {
            scale([p[3], p[4], p[5]], 1.0 / l)
        };
        let q = [p[0], p[1], p[2]];
        let q = sub(q, scale(a, dot(q, a)));
        p[..3].copy_from_slice(&q);
        p[3..6].copy_from_slice(&a);
    }
}

/// The foot of `c` on the axis through `p` along unit `a`.
pub(crate) fn foot(c: V, p: V, a: V) -> V {
    add(p, scale(a, dot(sub(c, p), a)))
}

/// Whether an axis agrees with the outer-material directions: every point's radial direction
/// from the axis lies within `limit_deg` of its direction (all outward), or every one lies
/// within it of the reversed direction (all inward). Without directions every axis is valid.
pub(crate) fn axis_is_valid(points: &[MeasuredPoint], p: V, a: V, limit_deg: f64) -> bool {
    if points.iter().all(|m| m.direction == [0.0; 3]) {
        return true;
    }
    let cos_limit = limit_deg.to_radians().cos();
    let mut outward = true;
    let mut inward = true;
    for m in points {
        let c = arr(m.centre);
        let radial = unit(sub(c, foot(c, p, a)));
        let d = dot(radial, m.direction);
        outward &= d >= cos_limit;
        inward &= -d >= cos_limit;
    }
    outward || inward
}

/// The starting axis between the two most distant points: A is the centre farthest from
/// centre 0, B the centre farthest from A, and the axis is A − B.
pub(crate) fn farthest_points_axis(centres: &[V]) -> V {
    let farthest = |from: V| {
        let mut best = 0;
        let mut d = -1.0;
        for (i, c) in centres.iter().enumerate() {
            let e = len(sub(*c, from));
            if e > d {
                d = e;
                best = i;
            }
        }
        centres[best]
    };
    let a = farthest(centres[0]);
    let b = farthest(a);
    sub(a, b)
}

/// The axis hints of the random rounds 1..7: X, Y, Z, then the four cube diagonals with
/// positive Z, normalised.
pub(crate) fn random_round_hints() -> [V; 7] {
    [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        unit([1.0, 1.0, 1.0]),
        unit([-1.0, 1.0, 1.0]),
        unit([1.0, -1.0, 1.0]),
        unit([-1.0, -1.0, 1.0]),
    ]
}

/// One random axis of the random phase: `(2u − 1, 2u − 1, 0.9999999·u + 1e-7)` normalised,
/// drawn in that order.
pub(crate) fn random_axis(rng: &mut Lcg) -> V {
    let x = 2.0 * rng.next() - 1.0;
    let y = 2.0 * rng.next() - 1.0;
    let z = rng.next() * 0.999_999_9 + 1e-7;
    unit([x, y, z])
}

/// Turns the axis so that the centres extend farther along it than against it, measured
/// from centre 0.
pub(crate) fn orient_axis(centres: &[V], a: V) -> V {
    let (mut lo, mut hi) = (0.0_f64, 0.0_f64);
    for c in centres {
        let t = dot(sub(*c, centres[0]), a);
        lo = lo.min(t);
        hi = hi.max(t);
    }
    if hi < lo.abs() { scale(a, -1.0) } else { a }
}

/// The side inferred from point 0: 1 when its direction, with the axial part removed, points
/// back toward the axis.
pub(crate) fn infer_side(p0: &MeasuredPoint, p: V, a: V) -> i32 {
    let c = arr(p0.centre);
    let v = sub(c, foot(c, p, a));
    let d = sub(p0.direction, scale(a, dot(p0.direction, a)));
    i32::from(dot(d, v) < 0.0)
}

/// A cylinder fit result.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FittedCylinder {
    /// A point of the axis.
    pub point: V,
    /// Unit axis.
    pub axis: V,
    /// Surface radius.
    pub radius: f64,
    /// RMS of the fit.
    pub rms: f64,
    /// Material side used.
    pub material_side: i32,
}

/// Per-point results of a cylinder fit, measured radially from each point's foot on the axis.
#[must_use]
pub fn cylinder_deviations(points: &MeasuredPoints, cyl: &FittedCylinder) -> Vec<PointDeviation> {
    points
        .points()
        .iter()
        .map(|m| {
            let c = arr(m.centre);
            let f = foot(c, cyl.point, cyl.axis);
            super::fitting::radial_deviation(f, sub(c, f), m.radius, cyl.radius, cyl.material_side)
        })
        .collect()
}
