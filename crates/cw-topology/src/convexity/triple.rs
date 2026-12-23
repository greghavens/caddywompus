//! The triple-product convexity function of an edge: at each point of the
//! edge, the unit tangent dotted with the cross product of the two faces'
//! outward normals, with its first and second derivatives along the edge.
//! Positive is convex, negative concave, and near zero the faces meet
//! tangentially (or fold back, when the normals point opposite ways).

use cw_geom::{Curve3D, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Interval, Point2, Vector3};

use super::point::PointCvty;
use crate::topology::Topology;
use crate::traversal::coedge_ring;
use crate::{CoEdgeId, EdgeId};

/// The null value: what the function holds where it could not be evaluated.
pub const NULL: f64 = 1e37;

/// One evaluation of the function.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FunctionValue {
    /// The edge parameter (running along the edge).
    pub s: f64,
    /// The function, its first and second derivatives (`NULL` where they
    /// could not be evaluated).
    pub f: f64,
    /// The first derivative.
    pub df: f64,
    /// The second derivative.
    pub d2f: f64,
    /// The length of the curve's first derivative there.
    pub speed: f64,
    /// The curve point and its first two derivatives along the edge (zero
    /// where the curve could not be evaluated).
    pub curve: [Vector3; 3],
    /// The convexity information at the point.
    pub point: PointCvty,
}

/// A face of the edge: its surface, turned so its normal leaves the face's
/// material.
#[derive(Clone, Debug)]
struct Side {
    surface: Surface,
    negate: bool,
}

/// The function of one manifold edge between two faces.
#[derive(Clone, Debug)]
pub struct TripleProduct {
    curve: Curve3D,
    /// The edge runs against the curve: edge parameter `s` is curve
    /// parameter `-s`.
    reversed: bool,
    /// The edge's range of edge parameters.
    range: Interval,
    sides: [Side; 2],
    /// Negate the function (the convexity seen from the other side).
    invert: bool,
}

impl TripleProduct {
    /// The function of `edge`, or `None` when it has no curve or is not
    /// used exactly once by each of two faces. The first side is the face
    /// of the edge's co-edge running along it (the stored co-edge, or its
    /// partner when that runs against the edge), the second side its
    /// partner's face.
    #[must_use]
    pub fn of_edge(topo: &Topology, edge: EdgeId) -> Option<Self> {
        let e = topo.edge(edge)?;
        let curve = e.curve.clone()?;
        let ring = coedge_ring(topo, edge);
        let [first, second] = ring.as_slice() else {
            return None;
        };
        let face_of = |c: CoEdgeId| {
            let coedge = topo.coedge(c)?;
            let face = topo.loop_(coedge.in_loop()?)?.face;
            Some((coedge.forward, topo.face(face)?))
        };
        let (a, b) = (face_of(*first)?, face_of(*second)?);
        let (one, two) = if a.0 { (a, b) } else { (b, a) };
        let same_sense = one.0 == two.0;
        let range = e.parameter_range()?;
        let range = if e.reversed {
            Interval::new(-range.end, -range.start)
        } else {
            range
        };
        Some(Self {
            curve,
            reversed: e.reversed,
            range,
            sides: [
                Side {
                    surface: one.1.surface.clone(),
                    negate: one.1.reversed,
                },
                Side {
                    surface: two.1.surface.clone(),
                    negate: two.1.reversed != same_sense,
                },
            ],
            invert: false,
        })
    }

    /// The edge's range of edge parameters.
    #[must_use]
    pub const fn range(&self) -> Interval {
        self.range
    }

    /// Negates the function from now on (or back).
    pub fn invert(&mut self) {
        self.invert = !self.invert;
    }

    /// The curve point and its first three derivatives at edge parameter
    /// `s`, along the edge.
    fn curve_at(&self, s: f64) -> Option<[Vector3; 4]> {
        let t = if self.reversed { -s } else { s };
        let d = self.curve.evaluate(t, 3).ok()?;
        let sign = if self.reversed { -1.0 } else { 1.0 };
        let p = Vector3::new(d.point.x, d.point.y, d.point.z);
        Some([p, d.d1 * sign, d.d2, d.d3 * sign])
    }

    /// The function at edge parameter `s`.
    #[must_use]
    pub fn evaluate(&self, s: f64) -> FunctionValue {
        let unset = FunctionValue {
            s,
            f: NULL,
            df: NULL,
            d2f: NULL,
            speed: 0.0,
            curve: [Vector3::ZERO; 3],
            point: PointCvty::marker(false),
        };
        let Some([p, c1, c2, c3]) = self.curve_at(s) else {
            return unset;
        };
        let speed = c1.length();
        let unset = FunctionValue {
            speed,
            curve: [p, c1, c2],
            ..unset
        };
        let Some(t) = unit_derivatives(c1, c2, c3) else {
            return unset;
        };
        let point = cw_math::Point3::new(p.x, p.y, p.z);
        let (Some(n1), Some(n2)) = (
            side_normals(&self.sides[0], point, c1, c2),
            side_normals(&self.sides[1], point, c1, c2),
        ) else {
            return unset;
        };
        let [na, na1, na2] = n1;
        let [nb, nb1, nb2] = n2;
        let [tt, t1, t2] = t;
        let m = na.cross(nb);
        let m1 = na1.cross(nb) + na.cross(nb1);
        let m2 = na2.cross(nb) + na1.cross(nb1) * 2.0 + na.cross(nb2);
        let mut f = tt.dot(m);
        let mut df = t1.dot(m) + tt.dot(m1);
        let mut d2f = t2.dot(m) + t1.dot(m1) * 2.0 + tt.dot(m2);
        let aligned = 0.0 < na.dot(nb);
        let pt = PointCvty::evaluated(f, aligned, None);
        if self.invert {
            f = -f;
            df = -df;
            d2f = -d2f;
        }
        FunctionValue {
            s,
            f,
            df,
            d2f,
            speed,
            curve: [p, c1, c2],
            point: pt,
        }
    }
}

/// The unit vector along `d1` and its first two derivatives, given the
/// derivatives `d1`, `d2`, `d3` of the unnormalised vector; `None` where it
/// vanishes.
fn unit_derivatives(d1: Vector3, d2: Vector3, d3: Vector3) -> Option<[Vector3; 3]> {
    let s = d1.length();
    if s <= 0.0 || !s.is_finite() {
        return None;
    }
    let u = d1 * (1.0 / s);
    let s1 = u.dot(d2);
    let u1 = (d2 - u * s1) * (1.0 / s);
    let s2 = u1.dot(d2) + u.dot(d3);
    let u2 = (d3 - u1 * (2.0 * s1) - u * s2) * (1.0 / s);
    Some([u, u1, u2])
}

/// A side's outward unit normal at the curve point `p` and its first two
/// derivatives along the curve (whose first two derivatives are `c1`,
/// `c2`): the foot parameters follow the curve on the surface, and the
/// normal follows them.
fn side_normals(side: &Side, p: cw_math::Point3, c1: Vector3, c2: Vector3) -> Option<[Vector3; 3]> {
    let surface = &side.surface;
    let uv = crate::loops::project_uv(surface, p)?;
    let d = surface.evaluate(uv, 3).ok()?;
    let (su, sv) = (d.du, d.dv);
    let (e, f, g) = (su.dot(su), su.dot(sv), sv.dot(sv));
    let det = e * g - f * f;
    if det <= 0.0 || !det.is_finite() {
        return None;
    }
    let solve = |r: Vector3| -> Point2 {
        let (a, b) = (su.dot(r), sv.dot(r));
        Point2::new((g * a - f * b) / det, (e * b - f * a) / det)
    };
    let w1 = solve(c1);
    let (u1, v1) = (w1.x, w1.y);
    let w2 = solve(c2 - (d.duu * (u1 * u1) + d.duv * (2.0 * u1 * v1) + d.dvv * (v1 * v1)));
    let (u2, v2) = (w2.x, w2.y);
    let su1 = d.duu * u1 + d.duv * v1;
    let sv1 = d.duv * u1 + d.dvv * v1;
    let su2 = d.duuu * (u1 * u1)
        + d.duuv * (2.0 * u1 * v1)
        + d.duvv * (v1 * v1)
        + d.duu * u2
        + d.duv * v2;
    let sv2 = d.duuv * (u1 * u1)
        + d.duvv * (2.0 * u1 * v1)
        + d.dvvv * (v1 * v1)
        + d.duv * u2
        + d.dvv * v2;
    let n = su.cross(sv);
    let n1 = su1.cross(sv) + su.cross(sv1);
    let n2 = su2.cross(sv) + su1.cross(sv1) * 2.0 + su.cross(sv2);
    let [a, b, c] = unit_derivatives(n, n1, n2)?;
    // The surface's own normal, turned for a reversed face.
    let natural = surface.normal_at_parameter(uv).ok()?;
    let sign = if natural.dot(a) < 0.0 { -1.0 } else { 1.0 };
    let sign = if side.negate { -sign } else { sign };
    Some([a * sign, b * sign, c * sign])
}
