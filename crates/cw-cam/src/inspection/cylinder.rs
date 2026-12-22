//! Metrology cylinder fitting: the seven-parameter model (axis point, axis direction, radius),
//! the search for a starting axis (a cone search, the two most distant points, the plane of
//! the outer-material directions, then rounds of random axes), the validity test against the
//! outer-material directions, the side and orientation rules and the per-point results.
//!
//! The probed (mixed probe radius) fit runs the same search once per material side with the
//! probe radii signed by the side: side 0 subtracts them, side 1 adds them.

use super::fitting::{
    Lcg, MeasuredPoint, MeasuredPoints, Model, PointDeviation, V, add, arr, basic_plane,
    centre_circle_fit, cross, dist2, dot, len, levenberg_marquardt, probed_circle_fit, scale, sub,
    unit,
};
use super::metrology::{FailureReason, has_distinct_centres};

/// An angle as the product keeps it: its sine and cosine.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Angle {
    pub s: f64,
    pub c: f64,
}

fn modulo(x: f64, m: f64) -> f64 {
    #[allow(clippy::cast_possible_truncation)]
    let k = (x / m).floor() as i32;
    let r = x - f64::from(k) * m;
    if r < 0.0 { r + m } else { r }
}

impl Angle {
    /// An angle from degrees.
    pub(crate) fn degrees(deg: f64) -> Angle {
        let full = modulo(deg, 360.0);
        let half = modulo(deg, 180.0) * std::f64::consts::PI / 180.0;
        let (s, c) = (half.sin(), half.cos());
        if full >= 180.0 {
            Angle { s: -s, c: -c }
        } else {
            Angle { s, c }
        }
    }

    /// The angle between two unit vectors: from the dot product, or, when it is above 0.99 in
    /// size, from the cross product's length and the dot product together.
    pub(crate) fn between(a: V, b: V) -> Angle {
        let d = b[0] * a[0] + b[1] * a[1] + b[2] * a[2];
        if d.abs() > 0.99 {
            let x = [
                b[2] * a[1] - a[2] * b[1],
                a[2] * b[0] - b[2] * a[0],
                a[0] * b[1] - b[0] * a[1],
            ];
            let l = len(x);
            let h = (l * l + d * d).sqrt();
            if h == 0.0 {
                Angle { s: 0.0, c: 1.0 }
            } else {
                Angle { s: l / h, c: d / h }
            }
        } else {
            Angle {
                s: (1.0 - d * d).sqrt(),
                c: d,
            }
        }
    }

    /// Whether this angle is greater than `o`.
    pub(crate) fn greater_than(self, o: Angle) -> bool {
        let (s1, c1, s2, c2) = (self.s, self.c, o.s, o.c);
        if s1 >= 0.0 && s2 < 0.0 {
            return false;
        }
        if s2 >= 0.0 && s1 < 0.0 {
            return true;
        }
        if c1 >= 0.0 && c2 < 0.0 {
            return s1 < 0.0;
        }
        if c2 >= 0.0 && c1 < 0.0 {
            return s1 >= 0.0;
        }
        if (c1 - c2).abs() <= (s1 - s2).abs() {
            if c1 >= 0.0 {
                return s2 < s1;
            }
            return s1 < s2;
        }
        if s1 < 0.0 {
            return c2 < c1;
        }
        c1 < c2
    }
}

/// The cylinder model: `|(cᵢ − p) × â| + sᵢ − R`, `sᵢ` being the signed probe radius (0 for
/// the centre fit).
pub(crate) struct CylinderModel<'a> {
    pub centres: &'a [V],
    pub signed_radii: Option<&'a [f64]>,
}

impl Model for CylinderModel<'_> {
    fn residual_count(&self) -> usize {
        self.centres.len()
    }
    fn residuals(&self, p: &[f64], out: &mut Vec<f64>) {
        out.clear();
        let (q, a) = ([p[0], p[1], p[2]], unit([p[3], p[4], p[5]]));
        for (i, c) in self.centres.iter().enumerate() {
            let d = len(cross(sub(*c, q), a));
            out.push(match self.signed_radii {
                Some(r) => d + r[i] - p[6],
                None => d - p[6],
            });
        }
    }
    fn jacobian(&self, p: &[f64], out: &mut Vec<Vec<f64>>) {
        out.clear();
        let (q, a) = ([p[0], p[1], p[2]], unit([p[3], p[4], p[5]]));
        for c in self.centres {
            let w = sub(*c, q);
            let t = dot(w, a);
            let d = len(cross(w, a));
            let g = if d.abs() <= 1e-7 {
                a.map(|x| (1.0 - x * x).max(0.0).sqrt())
            } else {
                let k = 1.0 / d;
                [
                    (a[0] * t - w[0]) * k,
                    (a[1] * t - w[1]) * k,
                    (a[2] * t - w[2]) * k,
                ]
            };
            out.push(vec![g[0], g[1], g[2], t * g[0], t * g[1], t * g[2], -1.0]);
        }
    }
    fn normalise(&self, p: &mut [f64]) {
        normalise_params(p);
    }
}

/// The normalising step: the axis becomes a unit vector ((1, 0, 0) when it is zero) and the
/// axis point moves to the axis point nearest the origin.
fn normalise_params(p: &mut [f64]) {
    let l = len([p[3], p[4], p[5]]);
    let a = if l == 0.0 {
        [1.0, 0.0, 0.0]
    } else {
        unit([p[3], p[4], p[5]])
    };
    let q = [p[0], p[1], p[2]];
    let q = sub(q, scale(a, dot(q, a)));
    p[..3].copy_from_slice(&q);
    p[3..6].copy_from_slice(&a);
}

/// The 2D frame of the plane through the origin across `n`: X is `h × n` with `h` the world X
/// axis (the world Y axis when |n.y| < |n.x|), Y is `n × X`.
fn axis_frame(n: V) -> (V, V) {
    let n = unit(n);
    let h = if n[1].abs() < n[0].abs() {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    let x = unit(cross(h, n));
    let y = unit(cross(n, x));
    (x, y)
}

/// The circle of the centres projected across `axis`: its 3D centre and radius. With probe
/// radii signed by a side, the probed circle fit is used.
fn circle_across(centres: &[V], axis: V, probed: Option<(&[f64], f64)>) -> (V, f64) {
    let (x, y) = axis_frame(axis);
    let p2: Vec<[f64; 2]> = centres.iter().map(|c| [dot(x, *c), dot(y, *c)]).collect();
    let (c, r) = match probed {
        Some((radii, sigma)) => {
            let (c, r, _) = probed_circle_fit(&p2, radii, sigma);
            (c, r)
        }
        None => {
            let (c, r, _) = centre_circle_fit(&p2);
            (c, r)
        }
    };
    (add(scale(x, c[0]), scale(y, c[1])), r)
}

/// The probed circle on three probed points (a circle tangent to the three probe circles on
/// the given side), in 2D.
fn probed_three_point_circle_2d(
    q: [[f64; 2]; 3],
    r: [f64; 3],
    side: i32,
) -> Option<([f64; 2], f64)> {
    let sigma = if side == 0 { -1.0 } else { 1.0 };
    let far = |a: [f64; 2], b: [f64; 2]| dist2(a[0] - b[0], a[1] - b[1]) >= 1e-7;
    if !(far(q[0], q[1]) && far(q[0], q[2]) && far(q[1], q[2])) {
        return None;
    }
    let (mut p0, mut p1, mut p2) = (q[0], q[1], q[2]);
    let (mut r1, mut r2) = (r[1], r[2]);
    let mut rmin = r[0];
    if rmin > r1 {
        std::mem::swap(&mut p0, &mut p1);
        std::mem::swap(&mut rmin, &mut r1);
    }
    if r2 < rmin {
        std::mem::swap(&mut p0, &mut p2);
        std::mem::swap(&mut rmin, &mut r2);
    }
    let d1 = r1 - rmin;
    let d2 = r2 - rmin;
    let w1 = [p1[0] - p0[0], p1[1] - p0[1]];
    let s1 = (w1[0] * w1[0] + w1[1] * w1[1]) - d1 * d1;
    let i1 = [(p1[0] - p0[0]) / s1, (p0[1] - p1[1]) / s1];
    let e1 = d1 / s1.abs();
    let w2 = [p2[0] - p0[0], p2[1] - p0[1]];
    let s2 = (w2[0] * w2[0] + w2[1] * w2[1]) - d2 * d2;
    let i2 = [(p2[0] - p0[0]) / s2, (p0[1] - p2[1]) / s2];
    let dd = [i2[0] - i1[0], i2[1] - i1[1]];
    let l = dist2(dd[0], dd[1]);
    if l < 1e-7 {
        return None;
    }
    let t = (d2 / s2.abs() - e1) / l;
    if t.abs() > 0.999_999_9 {
        return None;
    }
    let c = (1.0 - t * t).sqrt();
    let unit2 = |v: [f64; 2]| {
        let n = dist2(v[0], v[1]);
        if n == 1.0 { v } else { [v[0] / n, v[1] / n] }
    };
    let mut m = unit2([dd[0] * c - dd[1] * t, dd[0] * t + dd[1] * c]);
    let mut n = [-m[1], m[0]];
    let mut qq = [n[0] * e1 + i1[0], n[1] * e1 + i1[1]];
    if (qq[1] * n[1] + qq[0] * n[0]) * sigma > 0.0 {
        m = unit2([dd[0] * c - dd[1] * -t, dd[0] * -t + dd[1] * c]);
        n = [m[1], -m[0]];
        qq = [n[0] * e1 + i1[0], n[1] * e1 + i1[1]];
        if (qq[1] * n[1] + qq[0] * n[0]) * sigma > 0.0 {
            return None;
        }
    }
    let k = m[0] * qq[1] - m[1] * qq[0];
    if k.abs() < 1e-7 {
        return None;
    }
    let a = m[1] / k;
    let b = -m[0] / k;
    let centre = [p0[0] - a * 0.5, b * 0.5 + p0[1]];
    Some((centre, (b * b + a * a).sqrt() * 0.5 + sigma * rmin))
}

/// The circle through three points: its unit normal (`u × v` of the two edges), centre and
/// radius. `None` when an edge is shorter than 1e-7 or the points are collinear within 1e-5.
fn three_point_circle(p: [V; 3]) -> Option<(V, V, f64)> {
    let u = sub(p[0], p[1]);
    let v = sub(p[1], p[2]);
    if len(u) < 1e-7 || len(v) < 1e-7 {
        return None;
    }
    let (u, v) = (unit(u), unit(v));
    let n = cross(u, v);
    if len(n) < 1e-5 {
        return None;
    }
    let n = unit(n);
    let m1 = scale(add(p[0], p[1]), 0.5);
    let m2 = scale(add(p[1], p[2]), 0.5);
    let d1 = unit(cross(u, n));
    let d2 = unit(cross(v, n));
    let b = dot(d1, d2);
    let denom = 1.0 - b * b;
    if denom == 0.0 {
        return None;
    }
    let w = sub(m1, m2);
    let (dw1, dw2) = (dot(d1, w), dot(d2, w));
    let t1 = (b * dw2 - dw1) / denom;
    let t2 = (dw2 - b * dw1) / denom;
    let c = scale(add(add(m1, scale(d1, t1)), add(m2, scale(d2, t2))), 0.5);
    Some((n, c, len(sub(c, p[0]))))
}

/// The probed three-point circle: the probe centres are put in the plane of their triangle and
/// the tangent circle is solved there. Returns the plane normal, the 3D centre and the radius.
fn probed_three_point_circle(p: [V; 3], r: [f64; 3], side: i32) -> Option<(V, V, f64)> {
    let n = cross(sub(p[1], p[0]), sub(p[2], p[1]));
    if len(n) < 1e-7 {
        return None;
    }
    let n = unit(n);
    let mut u = if n[1].abs() <= n[0].abs() {
        [0.0, 1.0, 0.0]
    } else {
        [1.0, 0.0, 0.0]
    };
    u = unit(sub(u, scale(n, dot(u, n))));
    let v = cross(u, n);
    let to2 = |q: V| {
        [
            (q[2] * u[2] + q[0] * u[0]) + q[1] * u[1],
            (q[0] * v[0] + q[1] * v[1]) + q[2] * v[2],
        ]
    };
    let (c, radius) = probed_three_point_circle_2d([to2(p[0]), to2(p[1]), to2(p[2])], r, side)?;
    let h = dot(p[0], n);
    let centre = add(add(scale(u, c[0]), scale(v, c[1])), scale(n, h));
    Some((n, centre, radius))
}

/// How a cylinder search treats the probe radii.
#[derive(Clone, Copy)]
enum Probe<'a> {
    /// Fit the probe centres.
    Centres,
    /// Fit the surface on one side: raw radii and the side.
    Side(&'a [f64], i32),
}

impl Probe<'_> {
    fn sigma(self) -> f64 {
        match self {
            Probe::Side(_, 0) => -1.0,
            _ => 1.0,
        }
    }
}

/// The cone search for a starting axis.
fn cone_search(centres: &[V], probe: Probe<'_>) -> V {
    let mut shortcut = None;
    if centres.len() == 6 {
        let tri = |k: usize| [centres[k], centres[k + 1], centres[k + 2]];
        let (a, b) = match probe {
            Probe::Centres => (three_point_circle(tri(0)), three_point_circle(tri(3))),
            Probe::Side(r, s) => (
                probed_three_point_circle(tri(0), [r[0], r[1], r[2]], s),
                probed_three_point_circle(tri(3), [r[3], r[4], r[5]], s),
            ),
        };
        if let (Some(a), Some(b)) = (a, b)
            && (dot(a.0, b.0).abs() - 1.0).abs() <= 0.1
            && (a.2 - b.2).abs() <= 1.0
        {
            if let Probe::Side(..) = probe {
                return a.0;
            }
            shortcut = Some(a.0);
        }
    }
    let mut axis = sub(centres[0], centres[1]);
    if len(axis) < 1e-7 {
        axis = [1.0, 0.0, 0.0];
    }
    let mut best = f64::MAX;
    let mut theta = std::f64::consts::PI;
    let mut improved = false;
    let mut rings: usize = 20;
    for _ in 0..3 {
        if !improved {
            theta = std::f64::consts::PI;
        }
        let z = unit(axis);
        let previous = axis;
        improved = false;
        #[allow(clippy::cast_precision_loss)]
        let nm1 = rings as f64 - 1.0;
        let step = theta / (nm1 + nm1);
        let h = if z[1].abs() < z[0].abs() {
            [0.0, 1.0, 0.0]
        } else {
            [1.0, 0.0, 0.0]
        };
        let x = unit(cross(h, z));
        let y = unit(cross(z, x));
        'rings: for i in 0..rings {
            #[allow(clippy::cast_precision_loss)]
            let phi = i as f64 * step;
            #[allow(clippy::cast_possible_truncation)]
            let count = if i == 0 {
                1
            } else {
                (std::f64::consts::PI / (step * 0.5).tan().atan2(phi.sin())).ceil() as i32
            };
            let (sp, cp) = (phi.sin(), phi.cos());
            for j in 0..count {
                let alpha = ((f64::from(j) + 1.0) * std::f64::consts::TAU) / f64::from(count);
                let (sa, ca) = (alpha.sin(), alpha.cos());
                let cand = add(add(scale(y, ca * sp), scale(x, sa * sp)), scale(z, cp));
                let score = cone_score(centres, cand, probe);
                if score < best {
                    best = score;
                    axis = cand;
                    theta = step * 1.5;
                    improved = true;
                }
                if best < 0.1 {
                    break 'rings;
                }
            }
        }
        if dot(unit(previous), unit(axis)) > 0.99 {
            break;
        }
        #[allow(
            clippy::cast_precision_loss,
            clippy::cast_possible_truncation,
            clippy::cast_sign_loss
        )]
        {
            rings = (rings as f64).sqrt().max(2.0) as usize;
        }
    }
    shortcut.unwrap_or(axis)
}

/// The score of a cone-search candidate: the largest radial misfit of the circle fitted to the
/// centres projected across it.
fn cone_score(centres: &[V], axis: V, probe: Probe<'_>) -> f64 {
    let (x, y) = axis_frame(axis);
    let p2: Vec<[f64; 2]> = centres.iter().map(|c| [dot(x, *c), dot(y, *c)]).collect();
    let mut worst = 0.0_f64;
    match probe {
        Probe::Centres => {
            let (c, r, _) = centre_circle_fit(&p2);
            for q in &p2 {
                worst = worst.max((dist2(c[0] - q[0], c[1] - q[1]) - r).abs());
            }
        }
        Probe::Side(radii, _) => {
            let sigma = probe.sigma();
            let signed: Vec<f64> = radii.iter().map(|r| sigma * r).collect();
            let (c, r, _) = probed_circle_fit(&p2, &signed, 1.0);
            for (q, ri) in p2.iter().zip(radii) {
                worst = worst.max((sigma * ri + (dist2(c[0] - q[0], c[1] - q[1]) - r)).abs());
            }
        }
    }
    worst
}

/// Whether an axis agrees with the outer-material directions (and with `hint`, when given): the
/// angle between every point's radial direction and its direction is within `limit` (all
/// outward), or within it of the reversed direction (all inward). Without directions every
/// axis is valid.
pub(crate) fn axis_is_valid(
    centres: &[V],
    directions: &[V],
    p: &[f64],
    limit: Angle,
    hint: Option<V>,
) -> bool {
    let a = unit([p[3], p[4], p[5]]);
    if let Some(h) = hint
        && limit.c > dot(a, h).abs()
    {
        return false;
    }
    if directions.is_empty() {
        return true;
    }
    let q = [p[0], p[1], p[2]];
    for pass in 0..2 {
        let ok = centres.iter().zip(directions).all(|(c, d)| {
            let w = sub(*c, q);
            let t = dot(w, a);
            let mut radial = unit(sub(w, scale(a, t)));
            if pass == 1 {
                radial = scale(radial, -1.0);
            }
            !Angle::between(radial, *d).greater_than(limit)
        });
        if ok {
            return true;
        }
    }
    false
}

/// The axis hints of the random rounds 1..7: X, Y, Z, then the four cube diagonals with
/// positive Z, normalised.
fn random_round_hints() -> [V; 7] {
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

/// The diagonal of the centres' bounding box.
fn bounding_diagonal(centres: &[V]) -> f64 {
    let mut lo = [f64::MAX; 3];
    let mut hi = [-f64::MAX; 3];
    for c in centres {
        for k in 0..3 {
            lo[k] = lo[k].min(c[k]);
            hi[k] = hi[k].max(c[k]);
        }
    }
    len(sub(hi, lo))
}

/// One search result: parameters and mean square cost.
type Found = (Vec<f64>, f64);

/// The cylinder search. Returns the parameters and the RMS, or `None` when nothing was found.
#[allow(clippy::too_many_lines)]
fn search(centres: &[V], directions: &[V], probe: Probe<'_>) -> Option<(Vec<f64>, f64)> {
    if centres.len() < 5 {
        return None;
    }
    let signed: Vec<f64>;
    let model = match probe {
        Probe::Centres => CylinderModel {
            centres,
            signed_radii: None,
        },
        Probe::Side(radii, _) => {
            let sigma = probe.sigma();
            signed = radii.iter().map(|r| sigma * r).collect();
            CylinderModel {
                centres,
                signed_radii: Some(&signed),
            }
        }
    };
    let cost = |p: &[f64]| {
        let mut r = Vec::new();
        model.residuals(p, &mut r);
        r.iter().fold(0.0, |s, x| s + x * x)
    };
    let fit_circle = |axis: V| match probe {
        Probe::Centres => circle_across(centres, axis, None),
        Probe::Side(radii, _) => circle_across(centres, axis, Some((radii, probe.sigma()))),
    };
    let diag = bounding_diagonal(centres);
    let limit = Angle::degrees(45.0);
    let start_limit = Angle::degrees(10.0);
    let mut best_valid: Option<Found> = None;
    let mut best_any: Option<Found> = None;
    let bv = |b: &Option<Found>| b.as_ref().map_or(f64::MAX, |f| f.1);
    for k in 0..3 {
        let axis = match k {
            0 => Some(cone_search(centres, probe)),
            1 => {
                let farthest = |from: V| {
                    let mut best = centres[0];
                    let mut d = 0.0;
                    for c in &centres[1..] {
                        let e = len(sub(*c, from));
                        if d < e {
                            d = e;
                            best = *c;
                        }
                    }
                    best
                };
                let a = farthest(centres[0]);
                let b = farthest(a);
                let ax = sub(a, b);
                (len(ax) > 0.0).then_some(ax)
            }
            _ => (directions.len() > 2).then(|| basic_plane(directions).1),
        };
        let Some(axis) = axis else { continue };
        let axis = unit(axis);
        let (centre, radius) = match probe {
            Probe::Centres => circle_across(centres, axis, None),
            Probe::Side(radii, _) => {
                let (c, r) = circle_across(centres, axis, None);
                #[allow(clippy::cast_precision_loss)]
                let mean = radii.iter().fold(0.0, |s, x| s + x) / radii.len() as f64;
                (c, r - mean)
            }
        };
        let start = [
            centre[0], centre[1], centre[2], axis[0], axis[1], axis[2], radius,
        ];
        let (p, ms) = levenberg_marquardt(&model, &start);
        let valid = axis_is_valid(centres, directions, &p, start_limit, None);
        if valid && ms < bv(&best_valid) {
            best_valid = Some((p.clone(), ms));
        }
        if ms < bv(&best_any) {
            best_any = Some((p, ms));
        }
    }
    let hints = random_round_hints();
    let mut start = vec![0.0; 7];
    for round in 0..8 {
        let (hint, cone) = if round == 0 {
            (None, limit)
        } else {
            if bv(&best_valid) < diag * 0.001 || directions.is_empty() {
                break;
            }
            (Some(hints[round - 1]), Angle::degrees(25.0))
        };
        let mut rng = Lcg::new();
        for _ in 0..20 {
            let mut batch_best = f64::MAX;
            for _ in 0..100 {
                let x = 2.0 * rng.next() - 1.0;
                let y = 2.0 * rng.next() - 1.0;
                let z = rng.next() * 0.999_999_9 + 1e-7;
                let au = unit([x, y, z]);
                if let Some(h) = hint
                    && cone.c > dot(h, au).abs()
                {
                    continue;
                }
                let (centre, radius) = fit_circle(au);
                let mut p = vec![centre[0], centre[1], centre[2], x, y, z, radius];
                normalise_params(&mut p);
                let c = cost(&p);
                if c < batch_best {
                    batch_best = c;
                    start.clone_from(&p);
                }
            }
            let (p, ms) = levenberg_marquardt(&model, &start);
            if ms < bv(&best_valid) && axis_is_valid(centres, directions, &p, limit, None) {
                best_valid = Some((p.clone(), ms));
            }
            if ms < bv(&best_any) {
                best_any = Some((p, ms));
            }
        }
    }
    let any = best_any?;
    let chosen = match best_valid {
        Some(v) if v.1.sqrt() - any.1.sqrt() <= diag * 0.001 => v,
        _ => any,
    };
    Some((chosen.0, chosen.1.sqrt()))
}

/// The foot of `c` on the axis through `p` along unit `a`.
pub(crate) fn foot(c: V, p: V, a: V) -> V {
    add(p, scale(a, dot(sub(c, p), a)))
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
    if hi < -lo { unit(scale(a, -1.0)) } else { a }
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

/// Fits a cylinder to measured points. `side` is the requested material side: 0, 1, or 2 to
/// infer it from the first point.
///
/// # Errors
/// [`FailureReason::TooFewPoints`] with fewer than 6 distinct centres;
/// [`FailureReason::SolverFailed`] when no axis was found.
pub fn fit_cylinder(points: &MeasuredPoints, side: i32) -> Result<FittedCylinder, FailureReason> {
    let pts = points.points();
    let centre_points: Vec<cw_math::Point3> = pts.iter().map(|p| p.centre).collect();
    if !has_distinct_centres(&centre_points, 6) {
        return Err(FailureReason::TooFewPoints);
    }
    let centres: Vec<V> = pts.iter().map(|p| arr(p.centre)).collect();
    let directions: Vec<V> = pts.iter().map(|p| p.direction).collect();
    let make = |p: &[f64], rms: f64, radius: f64, s: i32| FittedCylinder {
        point: [p[0], p[1], p[2]],
        axis: orient_axis(&centres, unit([p[3], p[4], p[5]])),
        radius,
        rms,
        material_side: s,
    };
    if points.uses_uniform_probe_radius() {
        let (p, rms) =
            search(&centres, &directions, Probe::Centres).ok_or(FailureReason::SolverFailed)?;
        let a = unit([p[3], p[4], p[5]]);
        let s = if side == 2 {
            infer_side(&pts[0], [p[0], p[1], p[2]], a)
        } else {
            side
        };
        let r0 = pts[0].radius;
        let radius = p[6] + if s == 1 { r0 } else { -r0 };
        return Ok(make(&p, rms, radius, s));
    }
    let radii: Vec<f64> = pts.iter().map(|p| p.radius).collect();
    let s0 = (side != 1)
        .then(|| search(&centres, &directions, Probe::Side(&radii, 0)))
        .flatten();
    let s1 = (side != 0)
        .then(|| search(&centres, &directions, Probe::Side(&radii, 1)))
        .flatten();
    if s0.is_none() && s1.is_none() {
        return Err(FailureReason::SolverFailed);
    }
    let s = if side == 2 {
        let rms = |x: &Option<(Vec<f64>, f64)>| x.as_ref().map_or(f64::MAX, |f| f.1);
        let chosen = if rms(&s1) <= rms(&s0) { &s1 } else { &s0 };
        let p = &chosen.as_ref().ok_or(FailureReason::SolverFailed)?.0;
        infer_side(&pts[0], [p[0], p[1], p[2]], unit([p[3], p[4], p[5]]))
    } else {
        side
    };
    let (p, rms) = if s == 1 { s1 } else { s0 }.ok_or(FailureReason::SolverFailed)?;
    Ok(make(&p, rms, p[6], s))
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

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;

    #[test]
    fn angles_compare_like_the_product() {
        let ten = Angle::degrees(10.0);
        let small = Angle::between([1.0, 0.0, 0.0], unit([1.0, 0.1, 0.0]));
        let big = Angle::between([1.0, 0.0, 0.0], unit([1.0, 1.0, 0.0]));
        assert!(!small.greater_than(ten));
        assert!(big.greater_than(ten));
        let back = Angle::degrees(200.0);
        assert!(back.s < 0.0 && back.c > 0.0);
    }

    #[test]
    fn three_point_circles() {
        let (n, c, r) =
            three_point_circle([[1.0, 0.0, 2.0], [0.0, 1.0, 2.0], [-1.0, 0.0, 2.0]]).unwrap();
        assert!((n[2].abs() - 1.0).abs() < 1e-12);
        assert!(len(sub(c, [0.0, 0.0, 2.0])) < 1e-12);
        assert!((r - 1.0).abs() < 1e-12);
        // Probe circles of radius 1 centred on radius 4 touch a radius-5 circle from inside
        // (side 1) and a radius-3 circle from outside (side 0).
        let q = [[4.0, 0.0], [0.0, 4.0], [-4.0, 0.0]];
        let (c1, r1) = probed_three_point_circle_2d(q, [1.0; 3], 1).unwrap();
        assert!(dist2(c1[0], c1[1]) < 1e-9 && (r1 - 5.0).abs() < 1e-9);
        let (_, r0) = probed_three_point_circle_2d(q, [1.0; 3], 0).unwrap();
        assert!((r0 - 3.0).abs() < 1e-9);
    }

    #[test]
    fn a_probed_bore_is_fitted_on_its_surface() {
        // A bore of radius 5 along Z probed from inside with a 1 mm probe: centres on radius
        // 4, directions toward the axis.
        let mut m = MeasuredPoints::new();
        for k in 0..8 {
            let a = f64::from(k) * std::f64::consts::FRAC_PI_4;
            let z = f64::from(k % 3);
            m.add(
                Point3::new(4.0 * a.cos(), 4.0 * a.sin(), z),
                [-a.cos(), -a.sin(), 0.0],
                1.0,
            )
            .unwrap();
        }
        let c = fit_cylinder(&m, 2).unwrap();
        assert_eq!(c.material_side, 1);
        assert!((c.radius - 5.0).abs() < 1e-6);
        assert!((c.axis[2].abs() - 1.0).abs() < 1e-6);
        assert!(c.rms < 1e-6);
        let d = cylinder_deviations(&m, &c);
        assert!(d.iter().all(|x| x.deviation.abs() < 1e-6));
    }
}
