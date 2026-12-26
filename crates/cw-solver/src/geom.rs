//! The 2D geometry the constraints act on, stored in the frame of the body that carries it.
//!
//! Every kind is body-local data: a constraint holds its own copy of the geometry it
//! constrains and evaluates it in global coordinates through the body pose. Lines are
//! infinite (a point and a unit direction); circles carry a reference axis (the zero-angle
//! direction of the parametric point-on-circle constraint); ellipses carry unit major and
//! minor directions and two radii; B-splines are a degree, a knot vector, control points
//! and optional weights; polylines are vertices with a normalised arc-length parameter per
//! vertex; host-evaluated curves are supplied by the caller through [`HostCurve`].

use crate::real::Real;

/// Knot comparisons of the B-spline span search use this tolerance.
pub const KNOT_TOL: f64 = 1e-10;

/// A curve whose parameter range reaches this bound counts as unbounded.
pub const UNBOUNDED: f64 = 999_999_999.0;

/// A 2D vector over a [`Real`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct V2<R> {
    pub x: R,
    pub y: R,
}

impl<R: Real> V2<R> {
    #[must_use]
    pub fn new(x: R, y: R) -> Self {
        Self { x, y }
    }
    #[must_use]
    pub fn c(x: f64, y: f64) -> Self {
        Self {
            x: R::c(x),
            y: R::c(y),
        }
    }
    #[must_use]
    pub fn plus(self, o: Self) -> Self {
        Self::new(self.x + o.x, self.y + o.y)
    }
    #[must_use]
    pub fn minus(self, o: Self) -> Self {
        Self::new(self.x - o.x, self.y - o.y)
    }
    #[must_use]
    pub fn scale(self, k: R) -> Self {
        Self::new(self.x * k, self.y * k)
    }
    #[must_use]
    pub fn dot(self, o: Self) -> R {
        self.x * o.x + self.y * o.y
    }
    /// The z component of the cross product.
    #[must_use]
    pub fn cross(self, o: Self) -> R {
        self.x * o.y - self.y * o.x
    }
    /// The length: the square root of the sum of the squared coordinates, as the
    /// reference computes it (not `hypot`, which rounds differently).
    #[must_use]
    pub fn len(self) -> R {
        (self.x * self.x + self.y * self.y).sqrt()
    }
    /// The vector turned +90°.
    #[must_use]
    pub fn perp(self) -> Self {
        Self::new(-self.y, self.x)
    }
    /// The unit vector (a zero vector stays zero).
    #[must_use]
    pub fn unit(self) -> Self {
        let l = self.len();
        if l.v() == 0.0 {
            self
        } else {
            // Each coordinate times the reciprocal length (rounded once).
            let k = R::c(1.0) / l;
            Self::new(self.x * k, self.y * k)
        }
    }
    /// The plain values.
    #[must_use]
    pub fn val(self) -> V2<f64> {
        V2::new(self.x.v(), self.y.v())
    }
}

impl V2<f64> {
    /// Lifts plain values into any [`Real`].
    #[must_use]
    pub fn lift<R: Real>(self) -> V2<R> {
        V2::c(self.x, self.y)
    }
}

/// An ellipse in its body frame: `E(t) = C + a·cos t·U + b·sin t·V`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ellipse {
    pub center: V2<f64>,
    /// Unit major direction.
    pub major: V2<f64>,
    /// Unit minor direction.
    pub minor: V2<f64>,
    pub a: f64,
    pub b: f64,
}

impl Ellipse {
    /// The short form: the minor direction is the major direction turned +90°.
    #[must_use]
    pub fn new(center: V2<f64>, major: V2<f64>, a: f64, b: f64) -> Self {
        let major = major.unit();
        Self {
            center,
            major,
            minor: major.perp(),
            a,
            b,
        }
    }

    /// The point at parameter `t`.
    #[must_use]
    pub fn point<R: Real>(&self, t: R) -> V2<R> {
        let (c, s) = (t.cos(), t.sin());
        V2::new(
            R::c(self.center.x) + c * (self.a * self.major.x) + s * (self.b * self.minor.x),
            R::c(self.center.y) + c * (self.a * self.major.y) + s * (self.b * self.minor.y),
        )
    }

    /// The parameter of the point closest to `q` (same frame as the ellipse), starting
    /// from parameter `t0`. In the ellipse's own frame the point is reduced to the first
    /// quadrant and the parameter mirrored back (`π − t`, `π + t`, `2π − t`); only the
    /// first quadrant starts from `t0`, the others from zero.
    #[must_use]
    pub fn closest_param(&self, q: V2<f64>, t0: f64) -> f64 {
        let d = q.minus(self.center);
        let (x, y) = (d.dot(self.major), d.dot(self.minor));
        let pi = std::f64::consts::PI;
        let q1 = |x: f64, y: f64, t: f64| quadrant_param(self.a, self.b, x, y, t);
        if x >= 0.0 && y >= 0.0 {
            q1(x, y, t0)
        } else if x <= 0.0 && y >= 0.0 {
            pi - q1(-x, y, 0.0)
        } else if x <= 0.0 && y <= 0.0 {
            q1(-x, -y, 0.0) + pi
        } else {
            2.0 * pi - q1(x, -y, 0.0)
        }
    }

    /// The tangent `dE/dt = −a·sin t·U + b·cos t·V`.
    #[must_use]
    pub fn tangent<R: Real>(&self, t: R) -> V2<R> {
        let (c, s) = (t.cos(), t.sin());
        V2::new(
            s * (-self.a * self.major.x) + c * (self.b * self.minor.x),
            s * (-self.a * self.major.y) + c * (self.b * self.minor.y),
        )
    }

    /// The outward normal `b·cos t·U + a·sin t·V` (not unit).
    #[must_use]
    pub fn normal<R: Real>(&self, t: R) -> V2<R> {
        let (c, s) = (t.cos(), t.sin());
        V2::new(
            c * (self.b * self.major.x) + s * (self.a * self.minor.x),
            c * (self.b * self.major.y) + s * (self.a * self.minor.y),
        )
    }

    /// The parameter of the ellipse point whose tangent is parallel to the line through
    /// `p` along `d` (same frame as the ellipse) and that lies nearer the line, of the two
    /// such points. In the ellipse's own frame, with `d = (dx, dy)`: both components at
    /// least 1e-9 in size give the points `±(−a²·dy/(b²·dx)·y, y)` with
    /// `y = b²·√(dx²/(dy²a² + dx²b²))`, each parameter found by the closest-point search
    /// from zero; a horizontal line picks `π/2` or `3π/2`, a vertical one `0` or `π`. A tie
    /// keeps the first.
    #[must_use]
    pub fn closest_param_to_line(&self, p: V2<f64>, d: V2<f64>) -> f64 {
        let (a, b) = (self.a, self.b);
        let rel = p.minus(self.center);
        let lp = V2::new(rel.dot(self.major), rel.dot(self.minor));
        let (dx, dy) = (d.dot(self.major), d.dot(self.minor));
        // Distance of an ellipse-frame point from the line.
        let dist = |x: f64, y: f64| {
            let len = dx.hypot(dy);
            ((x - lp.x) * dy - (y - lp.y) * dx).abs() / len
        };
        let pi = std::f64::consts::PI;
        if dx.abs() < 1e-9 {
            return if dist(-a, 0.0) < dist(a, 0.0) {
                pi
            } else {
                0.0
            };
        }
        if dy.abs() < 1e-9 {
            return if dist(0.0, -b) < dist(0.0, b) {
                4.712_388_980_384_69
            } else {
                std::f64::consts::FRAC_PI_2
            };
        }
        let y = b * b * (dx * dx / (dy * dy * a * a + dx * dx * b * b)).sqrt();
        let x = -(a * a) * dy / (b * b * dx) * y;
        let at = |x: f64, y: f64| {
            let q = self
                .center
                .plus(self.major.scale(x))
                .plus(self.minor.scale(y));
            self.closest_param(q, 0.0)
        };
        if dist(-x, -y) < dist(x, y) {
            at(-x, -y)
        } else {
            at(x, y)
        }
    }
}

impl Ellipse {
    /// The point, first and second derivatives at `t`.
    fn derivs(&self, t: f64) -> [V2<f64>; 3] {
        let (c, s) = (t.cos(), t.sin());
        let (u, v) = (self.major, self.minor);
        [
            V2::new(
                u.x * c * self.a + self.center.x + v.x * s * self.b,
                u.y * c * self.a + self.center.y + v.y * s * self.b,
            ),
            V2::new(
                -self.a * s * u.x + self.b * c * v.x,
                -self.a * s * u.y + self.b * c * v.y,
            ),
            V2::new(
                -self.a * c * u.x - v.x * s * self.b,
                -self.a * c * u.y - v.y * s * self.b,
            ),
        ]
    }

    /// The parameter of the ellipse point nearest the circle of centre `c` and radius `r`
    /// (same frame). Fifty samples `t = i·2π/49` pick the point whose distance to its
    /// closest circle point is smallest (strictly below the previous best, from 1e5);
    /// then Newton steps on `f(t) = (|E − C| − r)²`, each halved up to ten times until `f`
    /// drops, at most twenty: it stops when `f`, `f''` or the step falls below 1e-9, or
    /// the ellipse point comes within `√1e-9` of the centre.
    #[must_use]
    pub fn closest_param_to_circle(&self, c: V2<f64>, r: f64) -> f64 {
        let mut best = 100_000.0;
        let mut t = 0.0;
        for i in 0..50 {
            let ti = f64::from(i) * 0.128_228_271_575_093_6;
            let e = self.derivs(ti)[0];
            // The circle point closest to the sample (along the x axis from a sample at
            // the centre).
            let d = e.minus(c);
            let dir = if d.x == 0.0 && d.y == 0.0 {
                V2::new(1.0, 0.0)
            } else {
                d.unit()
            };
            let on = V2::new(r * dir.x + c.x, r * dir.y + c.y);
            let (dx, dy) = (e.x - on.x, e.y - on.y);
            let dist = (dy * dy + dx * dx).sqrt();
            if dist < best {
                best = dist;
                t = ti;
            }
        }
        let [e, d1, d2] = self.derivs(t);
        let (dx, dy) = (e.x - c.x, e.y - c.y);
        let q = dy * dy + dx * dx;
        if q < 1e-9 {
            return t;
        }
        let terms = |d1: V2<f64>, d2: V2<f64>, dx: f64, dy: f64| {
            let g = d1.y * dy + d1.x * dx;
            let g = g + g;
            let l1 = d1.y * d1.y + d1.x * d1.x;
            let h = d2.y * dy + d2.x * dx;
            (g, h + h + l1 + l1)
        };
        let (mut g, mut h) = terms(d1, d2, dx, dy);
        let mut s = q.sqrt();
        let mut fp = g - g * r / s;
        let mut fpp = g * 0.5 * g / (q * s) + (h - h * r / s);
        let mut f = (q - (r + r) * s) + r * r;
        let mut iter = 0;
        loop {
            if f < 1e-9 || fpp.abs() < 1e-9 {
                break;
            }
            let dt = -fp / fpp;
            if dt.abs() < 1e-9 {
                break;
            }
            let mut k = 1.0;
            let mut tries = 0;
            let accepted = loop {
                let tn = k * dt + t;
                let [e, d1, d2] = self.derivs(tn);
                let (dx, dy) = (e.x - c.x, e.y - c.y);
                let qn = dy * dy + dx * dx;
                let sn = qn.sqrt();
                let fnew = (qn - (r + r) * sn) + r * r;
                if fnew < f {
                    break Some((tn, d1, d2, dx, dy, qn, sn, fnew));
                }
                tries += 1;
                k *= 0.5;
                if tries > 9 {
                    break None;
                }
            };
            let Some((tn, d1, d2, dx, dy, qn, sn, fnew)) = accepted else {
                break;
            };
            (g, h) = terms(d1, d2, dx, dy);
            t = tn;
            if qn < 1e-9 {
                break;
            }
            iter += 1;
            s = sn;
            fp = g - r * g / s;
            fpp = g * 0.5 * g / (s * qn) + (h - r * h / s);
            f = fnew;
            if iter > 19 {
                break;
            }
        }
        t
    }

    /// The parameter near `t` (within half a radian) where the ellipse point is a foot of
    /// `c` (same frame): the root of `(E − C)·E'` by [`rtsafe`] at accuracy `acc`, on the
    /// ellipse rebuilt from its centre, major direction and radii (minor direction the
    /// major turned +90°).
    #[must_use]
    pub fn foot_param_near(&self, c: V2<f64>, t: f64, acc: f64) -> f64 {
        let e = Self::new(self.center, self.major, self.a, self.b);
        let f = |x: f64| {
            let [p, d1, d2] = e.derivs(x);
            let (dx, dy) = (p.x - c.x, p.y - c.y);
            (
                dy * d1.y + dx * d1.x,
                d2.y * dy + d2.x * dx + d1.y * d1.y + d1.x * d1.x,
            )
        };
        rtsafe(f, t - 0.5, t + 0.5, acc)
    }
}

impl Ellipse {
    /// The parameters `(t1, t2)` of the nearest points of this ellipse and `other` (same
    /// frame), starting from `(t1, t2)`. Fifty-one samples `s = i·2π/50` on this ellipse
    /// pair each with its closest point on `other` (searched from zero); a pair closer than
    /// the best so far (the start first) is taken. Then Newton steps on `½·|E₂ − E₁|²` in
    /// both parameters, the 2 × 2 step solved by the dense linear solve (tolerances 1e-15),
    /// each halved up to ten times until the half distance `√(|D|²/2)` drops: at most
    /// thirty, ending when that distance falls below 1e-12, the solve fails, the step's
    /// length falls below 1e-9, or a halved step's size does. The second-derivative term of
    /// `other` enters as `−a·cos t·U + b·sin t·V`.
    #[must_use]
    pub fn closest_params_to_ellipse(&self, other: &Ellipse, t1: f64, t2: f64) -> (f64, f64) {
        let e1 = |t: f64| self.derivs(t);
        let mut best = e1(t1)[0].minus(other.derivs(t2)[0]).len();
        let (mut s1, mut s2) = (t1, t2);
        for i in 0..51 {
            let s = f64::from(i) * 0.125_663_706_143_591_74;
            let p = e1(s)[0];
            let q = other.closest_param(p, 0.0);
            let d = p.minus(other.derivs(q)[0]).len();
            if d < best {
                best = d;
                s1 = s;
                s2 = q;
            }
        }
        // The system at (u1, u2): matrix, right-hand side and half distance.
        let system = |u1: f64, u2: f64| {
            let [p1, t1v, a1] = e1(u1);
            let [p2, t2v, _] = other.derivs(u2);
            let (c2, sn2) = (u2.cos(), u2.sin());
            let b2 = V2::new(
                -other.a * c2 * other.major.x + sn2 * other.b * other.minor.x,
                -other.a * c2 * other.major.y + sn2 * other.b * other.minor.y,
            );
            let (dx, dy) = (p2.x - p1.x, p2.y - p1.y);
            let h00 = -(-t1v.x * t1v.x + t1v.y * -t1v.y) - (a1.y * dy + a1.x * dx);
            let h01 = -(t2v.x * t1v.x + t2v.y * t1v.y);
            let h10 = -t1v.x * t2v.x + -t1v.y * t2v.y;
            let h11 = t2v.x * t2v.x + t2v.y * t2v.y + b2.y * dy + b2.x * dx;
            let r0 = dx * t1v.x + t1v.y * dy;
            let r1 = -(dx * t2v.x + t2v.y * dy);
            let half = ((dy * dy + dx * dx) * 0.5).sqrt();
            ([h00, h01, h10, h11], [r0, r1], half)
        };
        let (mut a, mut b, mut norm) = system(s1, s2);
        let mut iter = 0;
        while norm >= 1e-12 {
            let Ok(step) = crate::system::linsolve::solve_with(&a, &b, 2, 2, 1e-15, 1e-15) else {
                break;
            };
            if (step[0] * step[0] + step[1] * step[1]).sqrt() < 1e-9 {
                break;
            }
            let mut k = 1.0;
            let mut tries = 0;
            let accepted = loop {
                let (n1, n2) = (k * step[0] + s1, k * step[1] + s2);
                let (na, nb, nn) = system(n1, n2);
                if nn < norm {
                    break Some((n1, n2, na, nb, nn));
                }
                k *= 0.5;
                tries += 1;
                if (k * step[1]).abs() + (k * step[0]).abs() < 1e-9 || tries > 9 {
                    break None;
                }
            };
            let Some((n1, n2, na, nb, nn)) = accepted else {
                break;
            };
            (s1, s2, a, b, norm) = (n1, n2, na, nb, nn);
            iter += 1;
            if iter > 29 {
                break;
            }
        }
        (s1, s2)
    }
}

/// A root of `f` (giving the value and the derivative) in `[x1, x2]` by Newton steps
/// safeguarded by bisection, at most a hundred: the end whose value is below `acc` in
/// size when one is; `x1 − 1` when the ends have the same strict sign or the steps run
/// out. A step stays a Newton step while it lands inside the bracket and halves the
/// step before last; it ends when the step or the move is below `acc`.
pub fn rtsafe(f: impl Fn(f64) -> (f64, f64), x1: f64, x2: f64, acc: f64) -> f64 {
    let (fl, _) = f(x1);
    let (fh, _) = f(x2);
    if !((fl <= 0.0 || fh <= 0.0) && (0.0 <= fl || 0.0 <= fh)) {
        return x1 - 1.0;
    }
    if fl.abs() < acc {
        return x1;
    }
    if fh.abs() < acc {
        return x2;
    }
    let (mut xl, mut xh) = if fl < 0.0 { (x1, x2) } else { (x2, x1) };
    let mut rts = (x1 + x2) * 0.5;
    let mut dxold = (x2 - x1).abs();
    let mut dx = dxold;
    let (mut fv, mut df) = f(rts);
    for _ in 0..100 {
        let prev = dx;
        let temp;
        if ((rts - xh) * df - fv) * ((rts - xl) * df - fv) > 0.0
            || (dxold * df).abs() < (fv * 2.0).abs()
        {
            dx = (xh - xl) * 0.5;
            rts = dx + xl;
            temp = xl;
        } else {
            dx = fv / df;
            temp = rts;
            rts -= dx;
        }
        if (temp - rts).abs() < acc || dx.abs() < acc {
            return rts;
        }
        (fv, df) = f(rts);
        if fv < 0.0 {
            xl = rts;
        } else {
            xh = rts;
        }
        dxold = prev;
    }
    x1 - 1.0
}

/// The closest-point parameter on the first quadrant of the axis-aligned ellipse with
/// radii `a`, `b` for the point `(x, y)` (both non-negative), starting from `t`.
fn quadrant_param(a: f64, b: f64, x: f64, y: f64, t: f64) -> f64 {
    if (a - b).abs() < 1e-9 {
        // A circle.
        let r = x.hypot(y);
        return if r >= 1e-9 { (x / r).acos() } else { 0.0 };
    }
    if x < 1e-9 {
        return std::f64::consts::FRAC_PI_2;
    }
    if y >= 1e-9 {
        // The start's distance competes with the samples' squared distances.
        let mut t = t;
        let mut best = (t.cos() * a - x).hypot(t.sin() * b - y);
        for i in 0..=50 {
            let ti = f64::from(i) * 0.031_415_926_535_897_934;
            let (dx, dy) = (ti.cos() * a - x, ti.sin() * b - y);
            let d2 = dy * dy + dx * dx;
            if d2 < best {
                t = ti;
                best = d2;
            }
        }
        return ellipse_newton(a, b, x, y, t);
    }
    if x <= a - b * b / a {
        let k = a * a * x / (a * a - b * b);
        return (k / a).acos();
    }
    0.0
}

/// Newton on the foot condition `E'(t)·(E(t) − p) = 0` from `t`: at most 40 steps, each
/// halved up to ten times until the condition's magnitude drops; it stops when the
/// condition or its derivative falls below `1e-12`, or a halved step does.
fn ellipse_newton(a: f64, b: f64, x: f64, y: f64, t0: f64) -> f64 {
    let g_at = |t: f64| {
        let (c, s) = (t.cos(), t.sin());
        let (ex, ey) = (c * a - x, s * b - y);
        let g = c * b * ey - s * a * ex;
        let gp = (-a * c * ex - ey * s * b) + s * a * a * s + c * b * b * c;
        (g, gp)
    };
    let mut t = t0;
    let (mut g, mut gp) = g_at(t);
    let mut steps = 0;
    while g.abs() >= 1e-12 && gp.abs() >= 1e-12 {
        let full = -g / gp;
        let mut scale = 1.0;
        let mut dt = full;
        let mut halvings = 0;
        let accepted = loop {
            let trial = t + dt;
            let (gn, gpn) = g_at(trial);
            if gn.abs() < g.abs() {
                break Some((trial, gn, gpn));
            }
            scale *= 0.5;
            dt = scale * full;
            halvings += 1;
            if dt.abs() < 1e-12 || halvings >= 10 {
                break None;
            }
        };
        let Some((trial, gn, gpn)) = accepted else {
            break;
        };
        steps += 1;
        t = trial;
        g = gn;
        gp = gpn;
        if steps >= 40 {
            break;
        }
    }
    t
}

/// A B-spline (optionally rational) curve in its body frame.
#[derive(Clone, Debug, PartialEq)]
pub struct BSpline {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub points: Vec<V2<f64>>,
    /// One weight per control point, or empty for a polynomial curve.
    pub weights: Vec<f64>,
    pub periodic: bool,
}

impl BSpline {
    /// The control point indices of the curve end nearer `bias`, the end point first and its
    /// neighbour second: `[0, 1]` when the first control point is strictly nearer than the
    /// last, else `[n − 1, n − 2]`.
    #[must_use]
    pub fn end_pair(&self, bias: V2<f64>) -> [usize; 2] {
        let n = self.points.len();
        if n < 2 {
            return [0, 0];
        }
        let first = self.points[0].minus(bias).len();
        let last = self.points[n - 1].minus(bias).len();
        if first < last { [0, 1] } else { [n - 1, n - 2] }
    }

    /// The parameter range `[knot[p], knot[m − 1 − p]]`.
    #[must_use]
    pub fn range(&self) -> (f64, f64) {
        let p = self.degree;
        let m = self.knots.len();
        (self.knots[p], self.knots[m - 1 - p])
    }

    /// Whether the curve is rational: one weight per control point and some weight differs
    /// from 1 by at least 1e-12.
    #[must_use]
    pub fn is_rational(&self) -> bool {
        self.weights.len() == self.points.len()
            && self.weights.iter().any(|w| (w - 1.0).abs() >= 1e-12)
    }

    /// The knot span holding `t`: the index `k` with `knot[k] <= t < knot[k+1]`, searched
    /// within `[p, n − 1]` (n control points) with the knot tolerance; a parameter at or
    /// beyond either end of the range snaps to the end span.
    #[must_use]
    pub fn span(&self, t: f64) -> usize {
        let p = self.degree;
        let n = self.points.len();
        let last = n - 1;
        if t >= self.knots[last + 1] - KNOT_TOL {
            return last;
        }
        if t <= self.knots[p] + KNOT_TOL {
            return p;
        }
        let mut k = p;
        while k < last && t >= self.knots[k + 1] - KNOT_TOL {
            k += 1;
        }
        k
    }

    /// The point and its first two derivatives at `t`. The evaluator never clamps: a
    /// parameter outside the range evaluates the polynomial of the end span. A rational
    /// weight sum smaller than `lin_tol` in size is taken as one.
    #[must_use]
    pub fn eval<R: Real>(&self, t: R, lin_tol: f64) -> [V2<R>; 3] {
        let p = self.degree;
        let k = self.span(t.v());
        let ders = basis_ders(&self.knots, p, k, t);
        let rational = self.is_rational();
        let mut a = [V2::<R>::c(0.0, 0.0); 3];
        let mut w = [R::c(0.0); 3];
        for (j, der) in ders.iter().enumerate() {
            let i = k - p + j;
            let wi = if rational { self.weights[i] } else { 1.0 };
            let pt = self.points[i];
            for d in 0..3 {
                let f = der[d] * wi;
                a[d] = a[d].plus(V2::new(f * pt.x, f * pt.y));
                w[d] = w[d] + f;
            }
        }
        if !rational {
            return a;
        }
        let mut w0 = w[0];
        if w0.v().abs() < lin_tol {
            w0 = R::c(1.0);
        }
        let c = a[0].scale(R::c(1.0) / w0);
        let c1 = a[1]
            .scale(w0)
            .minus(a[0].scale(w[1]))
            .scale(R::c(1.0) / (w0 * w0));
        let c2 = a[2]
            .scale(w0 * w0)
            .minus(a[1].scale(w0 * w[1] * 2.0))
            .minus(a[0].scale(w0 * w[2]))
            .plus(a[0].scale(w[1] * w[1] * 2.0))
            .scale(R::c(1.0) / (w0 * w0 * w0));
        [c, c1, c2]
    }

    /// The parameter of the curve point closest to `q`. Fifty samples spread evenly over
    /// the range (the first strictly closer than every earlier one and than 1e5 wins; with
    /// none, the search starts from `start` and the origin); then Newton steps on the
    /// squared distance, each step halved up to ten times while it leaves the range or
    /// does not get strictly closer, stopping when the point is within 1e-9, the
    /// curvature term is at most 1e-12, a halved step is below 1e-9 or fifty steps were
    /// taken. The result is kept only if the point evaluated last is closer to `q` than
    /// the best sample.
    #[must_use]
    pub fn closest_param(&self, q: V2<f64>, start: f64, lin_tol: f64) -> f64 {
        let (lo, hi) = self.range();
        let mut best = 1e5;
        let mut t0 = start;
        let mut p0 = V2::c(0.0, 0.0);
        for i in 0..50 {
            let t = f64::from(i) * ((hi - lo) / 49.0) + lo;
            let p = self.eval(t, lin_tol)[0];
            let d = p.minus(q).len();
            if d < best {
                best = d;
                t0 = t;
                p0 = p;
            }
        }
        let base = q.minus(p0).len();
        let mut best = base;
        let mut t = t0;
        let mut iterations = 0;
        let last = loop {
            let [c, d1, d2] = self.eval(t, lin_tol);
            let e = c.minus(q);
            if e.len() < 1e-9 {
                break c;
            }
            let den = d1.dot(d1) + d2.dot(e);
            if den.abs() <= 1e-12 {
                break c;
            }
            let dt = -d1.dot(e) / den;
            let mut k = 1.0;
            let mut halvings = 0;
            let mut accepted = false;
            loop {
                let tn = k * dt + t;
                if tn <= hi && lo <= tn {
                    let d = self.eval(tn, lin_tol)[0].minus(q).len();
                    if d < best {
                        best = d;
                        t = tn;
                        accepted = true;
                        break;
                    }
                }
                k *= 0.5;
                if (k * dt).abs() < 1e-9 {
                    break;
                }
                halvings += 1;
                if halvings > 9 {
                    break;
                }
            }
            if !accepted {
                break c;
            }
            iterations += 1;
            if iterations > 49 {
                break c;
            }
        };
        if q.minus(last).len() < base { t } else { t0 }
    }
}

/// The non-zero basis functions of span `k` and their first two derivatives at `t`:
/// `out[j][d]` is the `d`-th derivative of basis function `k − p + j`.
fn basis_ders<R: Real>(knots: &[f64], p: usize, k: usize, t: R) -> Vec<[R; 3]> {
    // Triangular table of basis functions of every degree up to p, with the knot
    // differences kept for the derivatives.
    let mut ndu = vec![vec![R::c(0.0); p + 1]; p + 1];
    let mut left = vec![R::c(0.0); p + 1];
    let mut right = vec![R::c(0.0); p + 1];
    ndu[0][0] = R::c(1.0);
    for j in 1..=p {
        left[j] = t - knots[k + 1 - j];
        right[j] = R::c(knots[k + j]) - t;
        let mut saved = R::c(0.0);
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }
    let mut out = vec![[R::c(0.0); 3]; p + 1];
    for (j, o) in out.iter_mut().enumerate() {
        o[0] = ndu[j][p];
    }
    let nd = p.min(2);
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        let mut a = [vec![R::c(0.0); p + 1], vec![R::c(0.0); p + 1]];
        a[0][0] = R::c(1.0);
        for kk in 1..=nd {
            let mut d = R::c(0.0);
            let rk = r as isize - kk as isize;
            let pk = p - kk;
            if r >= kk {
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk as usize];
                d = a[s2][0] * ndu[rk as usize][pk];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if r as isize - 1 <= pk as isize {
                kk - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let idx = (rk + j as isize) as usize;
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][idx];
                d = d + a[s2][j] * ndu[idx][pk];
            }
            if r <= pk {
                a[s2][kk] = -a[s1][kk - 1] / ndu[pk + 1][r];
                d = d + a[s2][kk] * ndu[r][pk];
            }
            out[r][kk] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }
    let mut f = p as f64;
    for kk in 1..=nd {
        for o in out.iter_mut() {
            o[kk] = o[kk] * f;
        }
        f *= (p - kk) as f64;
    }
    out
}

/// A polyline in its body frame: vertices, one normalised arc-length parameter per vertex,
/// and whether it is closed (an implicit closing segment back to the first vertex).
#[derive(Clone, Debug, PartialEq)]
pub struct Polyline {
    pub vertices: Vec<V2<f64>>,
    /// The parameter of each vertex (and, when closed, a final 1 for the closing vertex).
    pub params: Vec<f64>,
    pub closed: bool,
}

impl Polyline {
    /// Builds the polyline and its parameters: the cumulative length to each vertex over the
    /// total length (closing segment included when closed), left unnormalised when the total
    /// length is at most 1e-9.
    #[must_use]
    pub fn new(vertices: Vec<V2<f64>>, closed: bool) -> Self {
        let mut params = Vec::with_capacity(vertices.len() + 1);
        if !vertices.is_empty() {
            params.push(0.0);
        }
        let mut acc = 0.0;
        for w in vertices.windows(2) {
            acc += w[1].minus(w[0]).len();
            params.push(acc);
        }
        if closed && vertices.len() > 1 {
            acc += vertices[0].minus(vertices[vertices.len() - 1]).len();
            params.push(acc);
        }
        if acc > 1e-9 {
            params.iter_mut().for_each(|p| *p /= acc);
        }
        Self {
            vertices,
            params,
            closed,
        }
    }

    /// Whether the polyline is empty: open with fewer than 2 vertices, or closed with
    /// fewer than 3.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.vertices.len() < if self.closed { 3 } else { 2 }
    }

    /// The segment endpoints in parameter order (the closing segment last when closed).
    fn segment(&self, i: usize) -> (V2<f64>, V2<f64>) {
        let n = self.vertices.len();
        (self.vertices[i], self.vertices[(i + 1) % n])
    }

    fn segment_count(&self) -> usize {
        self.params.len().saturating_sub(1)
    }

    /// The point at parameter `t`. Open: below 0 is the first vertex, above 1 the last.
    /// Closed: above 1 drops the whole turns (`t − trunc(t)`), below 0 is mirrored
    /// (`trunc(t) − t`). The segment is the first one with `t_i <= t <= t_{i+1}`, so a
    /// shared vertex belongs to the lower segment; the point blends its ends linearly.
    #[must_use]
    pub fn point_at<R: Real>(&self, t: R) -> V2<R> {
        let mut t = t;
        if self.closed {
            if t.v() > 1.0 {
                t = t - t.v().trunc();
            } else if t.v() < 0.0 {
                t = R::c(t.v().trunc()) - t;
            }
        } else if t.v() < 0.0 {
            return self.vertices[0].lift();
        } else if t.v() > 1.0 {
            return self.vertices[self.vertices.len() - 1].lift();
        }
        for i in 0..self.segment_count() {
            let (t0, t1) = (self.params[i], self.params[i + 1]);
            if t0 <= t.v() && t.v() <= t1 {
                let (p0, p1) = self.segment(i);
                let span = t1 - t0;
                if span == 0.0 {
                    return p0.lift();
                }
                let u = (t - t0) / span;
                return p0.lift().plus(p1.minus(p0).lift().scale(u));
            }
        }
        self.vertices[self.vertices.len() - 1].lift()
    }

    /// The parameter of the closest point to `q`: the vertices first (best distance
    /// starting at 1e5, strictly smaller wins), then the segment interiors (foot strictly
    /// inside the segment). Never extrapolates past an end.
    #[must_use]
    pub fn closest_param(&self, q: V2<f64>) -> f64 {
        let mut best = 1e5;
        let mut best_t = 0.0;
        let nv = if self.closed {
            self.vertices.len()
        } else {
            self.vertices.len().min(self.params.len())
        };
        for i in 0..nv {
            let d = q.minus(self.vertices[i]).len();
            if d < best {
                best = d;
                best_t = self.params[i];
            }
        }
        for i in 0..self.segment_count() {
            let (p0, p1) = self.segment(i);
            let e = p1.minus(p0);
            let ll = e.dot(e);
            if ll == 0.0 {
                continue;
            }
            let u = q.minus(p0).dot(e) / ll;
            if u > 0.0 && u < 1.0 {
                let foot = p0.plus(e.scale(u));
                let d = q.minus(foot).len();
                if d < best {
                    best = d;
                    best_t = (1.0 - u) * self.params[i] + u * self.params[i + 1];
                }
            }
        }
        best_t
    }
}

/// A curve the caller evaluates (a host-evaluated curve). Values are in the body frame of
/// the body that carries the curve.
pub trait HostCurve: std::fmt::Debug {
    /// The point and its first two derivatives at `t` (no clamping).
    fn eval(&self, t: f64) -> [V2<f64>; 3];
    /// The parameter range `(lo, hi)`; an unbounded end reports [`UNBOUNDED`].
    fn range(&self) -> (f64, f64);
    /// The parameter of the point of the curve closest to `q`. The default is the built-in
    /// search ([`builtin_closest_param`]); a host normally supplies its own.
    fn closest_param(&self, q: V2<f64>, start: f64) -> f64 {
        builtin_closest_param(self, q, start)
    }
    /// A clone behind a box (constraints hold their own copy of the curve).
    fn box_clone(&self) -> Box<dyn HostCurve>;

    /// Whether the curve is closed: its two ends lie within 1e-9 of each other.
    fn is_closed(&self) -> bool {
        let (lo, hi) = self.range();
        self.eval(lo)[0].minus(self.eval(hi)[0]).len() < 1e-9
    }
}

impl Clone for Box<dyn HostCurve> {
    fn clone(&self) -> Self {
        self.box_clone()
    }
}

impl PartialEq for Box<dyn HostCurve> {
    fn eq(&self, other: &Self) -> bool {
        std::ptr::eq(
            std::ptr::from_ref(&**self).cast::<u8>(),
            std::ptr::from_ref(&**other).cast::<u8>(),
        )
    }
}

/// The built-in closest-point search on a host curve. With both range ends bounded, the
/// start is the best of 20 samples at `lo + i·(hi − lo)/19` (a tie goes to the later
/// sample); otherwise it is `start`. Newton on `g = (P − q)·P'` with slope
/// `(P − q)·P'' + |P'|²` then takes at most 20 accepted steps, stopping when the slope is
/// below 1e-9 in size or the step below 1e-9; a trial is accepted only when `|g|` strictly
/// drops, halving the step up to 10 times. No wrap, no clamp; on failure the last
/// accepted parameter is returned.
pub fn builtin_closest_param<C: HostCurve + ?Sized>(c: &C, q: V2<f64>, start: f64) -> f64 {
    let (lo, hi) = c.range();
    let mut t = start;
    if lo.abs() < UNBOUNDED && hi.abs() < UNBOUNDED {
        let mut best = f64::INFINITY;
        for i in 0..20 {
            let s = lo + f64::from(i) * (hi - lo) / 19.0;
            let d = c.eval(s)[0].minus(q).len();
            if d <= best {
                best = d;
                t = s;
            }
        }
    }
    let g_at = |t: f64| {
        let [p, d1, d2] = c.eval(t);
        let r = p.minus(q);
        (r.dot(d1), r.dot(d2) + d1.dot(d1))
    };
    let (mut g, mut slope) = g_at(t);
    for _ in 0..20 {
        if slope.abs() < 1e-9 {
            break;
        }
        let mut dt = -g / slope;
        if dt.abs() < 1e-9 {
            break;
        }
        let mut accepted = false;
        for _ in 0..=10 {
            let (g_new, s_new) = g_at(t + dt);
            if g_new.abs() < g.abs() {
                t += dt;
                g = g_new;
                slope = s_new;
                accepted = true;
                break;
            }
            dt *= 0.5;
        }
        if !accepted {
            break;
        }
    }
    t
}

/// Wraps a host-curve parameter after a Newton step: on a closed curve whose period
/// `hi − lo` is at least `lin_tol`, a parameter below `lo` moves up by whole periods
/// (`trunc((lo − t)/p)` of them, then one more if still below) and one above `hi` down
/// likewise; on an open curve the parameter is left alone.
#[must_use]
pub fn wrap_host_param(t: f64, lo: f64, hi: f64, closed: bool, lin_tol: f64) -> f64 {
    let p = hi - lo;
    if !closed || p < lin_tol {
        return t;
    }
    let mut t = t;
    if t < lo {
        t += ((lo - t) / p).trunc() * p;
        if t < lo {
            t += p;
        }
    } else if t > hi {
        t -= ((t - hi) / p).trunc() * p;
        if t > hi {
            t -= p;
        }
    }
    t
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::real::Dual;
    use std::f64::consts::PI;

    fn v(x: f64, y: f64) -> V2<f64> {
        V2::new(x, y)
    }

    #[test]
    fn polyline_parameters_are_normalised_arc_length() {
        let p = Polyline::new(vec![v(0.0, 0.0), v(10.0, 0.0), v(10.0, 10.0)], false);
        assert_eq!(p.params, vec![0.0, 0.5, 1.0]);
        assert!((p.closest_param(v(4.0, 3.0)) - 0.2).abs() < 1e-15);
        // Past the end the closest point snaps to a vertex: (10, 0) at 0.5.
        assert_eq!(p.closest_param(v(15.0, -2.0)), 0.5);
        let sq = Polyline::new(
            vec![v(0.0, 0.0), v(10.0, 0.0), v(10.0, 10.0), v(0.0, 10.0)],
            true,
        );
        assert_eq!(sq.params, vec![0.0, 0.25, 0.5, 0.75, 1.0]);
        assert!((sq.closest_param(v(-1.0, 5.0)) - 0.875).abs() < 1e-15);
    }

    #[test]
    fn polyline_evaluation_ends_and_mirror() {
        let p = Polyline::new(vec![v(0.0, 0.0), v(10.0, 0.0), v(10.0, 10.0)], false);
        assert_eq!(p.point_at(-0.5), v(0.0, 0.0));
        assert_eq!(p.point_at(1.5), v(10.0, 10.0));
        assert_eq!(p.point_at(0.25), v(5.0, 0.0));
        let sq = Polyline::new(
            vec![v(0.0, 0.0), v(10.0, 0.0), v(10.0, 10.0), v(0.0, 10.0)],
            true,
        );
        // Closed: -0.3 mirrors to 0.3, 1.25 drops the whole turn to 0.25.
        assert_eq!(sq.point_at(-0.3), sq.point_at(0.3));
        assert_eq!(sq.point_at(1.25), v(10.0, 0.0));
        // The closing segment: 0.875 is halfway from (0, 10) back to (0, 0).
        assert_eq!(sq.point_at(0.875), v(0.0, 5.0));
        assert!(Polyline::new(vec![v(0.0, 0.0), v(1.0, 0.0)], true).is_empty());
        assert!(!Polyline::new(vec![v(0.0, 0.0), v(1.0, 0.0)], false).is_empty());
    }

    fn quad() -> BSpline {
        BSpline {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            points: vec![v(0.0, 0.0), v(1.0, 2.0), v(2.0, 0.0)],
            weights: Vec::new(),
            periodic: false,
        }
    }

    #[test]
    fn bspline_evaluates_points_and_derivatives() {
        let c = quad();
        assert_eq!(c.range(), (0.0, 1.0));
        let [p, d1, d2] = c.eval(0.5, 1e-5);
        assert!((p.x - 1.0).abs() < 1e-15 && (p.y - 1.0).abs() < 1e-15);
        // Bezier: C' = 2[(P1 − P0)(1 − t) + (P2 − P1)t], C'' = 2(P2 − 2P1 + P0).
        assert!((d1.x - 2.0).abs() < 1e-14 && d1.y.abs() < 1e-14);
        assert!(d2.x.abs() < 1e-14 && (d2.y + 8.0).abs() < 1e-14);
        // Outside the range the end-span polynomial continues: t = 1.5.
        let [p, ..] = c.eval(1.5, 1e-5);
        assert!((p.x - 3.0).abs() < 1e-14 && (p.y + 3.0).abs() < 1e-14);
        // The dual evaluation differentiates through the basis functions.
        let [pd, ..] = c.eval(Dual::var(0.25), 1e-5);
        let [_, d1, _] = c.eval(0.25, 1e-5);
        assert!((pd.x.d - d1.x).abs() < 1e-14 && (pd.y.d - d1.y).abs() < 1e-14);
    }

    #[test]
    fn rational_bspline_quarter_circle() {
        let w = std::f64::consts::FRAC_1_SQRT_2;
        let c = BSpline {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
            points: vec![v(1.0, 0.0), v(1.0, 1.0), v(0.0, 1.0)],
            weights: vec![1.0, w, 1.0],
            periodic: false,
        };
        assert!(c.is_rational());
        for t in [0.0, 0.2, 0.5, 0.9, 1.0] {
            let [p, d1, d2] = c.eval(t, 1e-5);
            assert!((p.len() - 1.0).abs() < 1e-14, "t {t}");
            // The tangent is perpendicular to the radius.
            assert!(p.dot(d1).abs() < 1e-13, "t {t}");
            // Second derivative by differentiating the first.
            let [_, d1p, _] = c.eval(t + 1e-6, 1e-5);
            let [_, d1m, _] = c.eval(t - 1e-6, 1e-5);
            assert!(((d1p.x - d1m.x) / 2e-6 - d2.x).abs() < 1e-5, "t {t}");
        }
    }

    #[test]
    fn bspline_span_snaps_to_the_ends() {
        let c = BSpline {
            degree: 1,
            knots: vec![0.0, 0.0, 0.5, 1.0, 1.0],
            points: vec![v(0.0, 0.0), v(1.0, 0.0), v(1.0, 1.0)],
            weights: Vec::new(),
            periodic: false,
        };
        assert_eq!(c.span(-1.0), 1);
        assert_eq!(c.span(0.25), 1);
        assert_eq!(c.span(0.5), 2);
        assert_eq!(c.span(0.5 - 1e-11), 2);
        assert_eq!(c.span(1.0), 2);
        assert_eq!(c.span(7.0), 2);
    }

    #[derive(Debug, Clone)]
    struct UnitCircle;

    impl HostCurve for UnitCircle {
        fn eval(&self, t: f64) -> [V2<f64>; 3] {
            [
                v(t.cos(), t.sin()),
                v(-t.sin(), t.cos()),
                v(-t.cos(), -t.sin()),
            ]
        }
        fn range(&self) -> (f64, f64) {
            (0.0, 2.0 * PI)
        }
        fn box_clone(&self) -> Box<dyn HostCurve> {
            Box::new(self.clone())
        }
    }

    #[test]
    fn host_parameter_wraps_only_on_closed_curves() {
        let tp = 2.0 * PI;
        assert!((wrap_host_param(7.0, 0.0, tp, true, 1e-6) - (7.0 - tp)).abs() < 1e-12);
        assert!((wrap_host_param(-1.0, 0.0, tp, true, 1e-6) - (tp - 1.0)).abs() < 1e-12);
        assert_eq!(wrap_host_param(7.0, 0.0, tp, false, 1e-6), 7.0);
        assert!(UnitCircle.is_closed());
    }

    #[test]
    fn builtin_search_prefers_the_later_tied_sample() {
        // (1, 0) is both t = 0 and t = 2π; the later sample wins and Newton stays there.
        let t = UnitCircle.closest_param(v(2.0, 0.0), 0.0);
        assert!((t - 2.0 * PI).abs() < 1e-12, "t {t}");
        let t = UnitCircle.closest_param(v(0.0, 3.0), 0.0);
        assert!((t - PI / 2.0).abs() < 1e-9, "t {t}");
    }
}

#[cfg(test)]
mod ellipse_tests {
    use super::*;

    #[test]
    fn the_closest_parameter_finds_the_foot_in_every_quadrant() {
        let e = Ellipse::new(V2::new(1.0, -1.0), V2::new(0.0, 1.0), 3.0, 1.5);
        for q in [
            V2::new(4.0, 3.0),
            V2::new(-2.0, 2.0),
            V2::new(-1.0, -4.0),
            V2::new(3.5, -2.5),
        ] {
            let t = e.closest_param(q, 0.0);
            let p = e.point(t);
            // At the foot the tangent is perpendicular to the offset.
            let tangent = V2::new(
                -t.sin() * e.a * e.major.x + t.cos() * e.b * e.minor.x,
                -t.sin() * e.a * e.major.y + t.cos() * e.b * e.minor.y,
            );
            assert!(tangent.dot(q.minus(p)).abs() < 1e-9, "{q:?} {t}");
        }
    }
}
