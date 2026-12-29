//! The values the 2D exporter writes for a line, an arc or an ellipse.
//!
//! The exporter does not write a document curve as it is stored. Each curve is rebuilt
//! as a modeler edge, read back, made into a drawing entity and then, for any unit other
//! than centimetres, scaled by the entity's own transform. Every step rounds, so the
//! written numbers differ from the stored ones in the last bits. The functions here
//! repeat those steps in the same order with the same operations, so the written values
//! come out the same to the bit.
//!
//! An arc goes in by its centre, radius and angles alone: the exporter makes it about +Z
//! with its reference direction along +X whatever its own normal and reference
//! direction are.

use cw_math::libm::{atan2, cos, sin};
use cw_math::{Point3, Vector3};

/// A whole turn as the exporter's constants hold it.
const TURN: f64 = std::f64::consts::TAU;

/// Half a turn.
const HALF_TURN: f64 = std::f64::consts::PI;

/// The margin an angle range is widened by when a parameter is mapped into it.
const PARAM_MARGIN: f64 = 1e-10;

/// The distance within which two points are the same point.
const POINT_TOLERANCE: f64 = 1e-10;

/// The smallest gap the modeler keeps between the two ends of an open edge.
const MODELER_TOLERANCE: f64 = 1e-6;

/// The sweep beyond which an arc whose ends meet counts as closed.
const CLOSING_SWEEP: f64 = 4.71238898038469;

/// The scale from centimetres to the written unit, or `None` in centimetres, where the
/// exporter applies no transform at all.
pub(crate) type Scale = Option<f64>;

/// A point through the unit transform.
pub(crate) fn point(p: Point3, k: Scale) -> Point3 {
    match k {
        None => p,
        Some(k) => Point3::new(
            ((p.y * 0.0 + p.x * k) + p.z * 0.0) + 0.0,
            ((p.y * k + p.x * 0.0) + p.z * 0.0) + 0.0,
            ((p.y * 0.0 + p.x * 0.0) + p.z * k) + 0.0,
        ),
    }
}

/// A point of a chain through the unit transform. A chain is turned into a modeler wire
/// body, and the body is scaled by the modeler's own transform: the point is multiplied
/// by the scale and then by the transform's rotation part, the scale times the reciprocal
/// of its own length, which is one unit in the last place under 1 for some scales.
pub(crate) fn body_point(p: Point3, k: Scale) -> Point3 {
    match k {
        None => p,
        Some(k) => {
            let r = k * (1.0 / (k * k).sqrt());
            Point3::new((p.x * k) * r, (p.y * k) * r, (p.z * k) * r)
        }
    }
}

/// A direction through the unit transform (no translation).
fn vector(v: [f64; 3], k: f64) -> [f64; 3] {
    [
        (v[1] * 0.0 + v[0] * k) + v[2] * 0.0,
        (v[1] * k + v[0] * 0.0) + v[2] * 0.0,
        (v[1] * 0.0 + v[0] * 0.0) + v[2] * k,
    ]
}

/// The two ends of a line as written. The modeler keeps the line as its start, the unit
/// direction and a parameter range; the end is evaluated back from them.
pub(crate) fn line(p: Point3, q: Point3, k: Scale) -> (Point3, Point3) {
    let v = [q.x - p.x, q.y - p.y, q.z - p.z];
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    let d = [v[0] / l, v[1] / l, v[2] / l];
    let q2 = [l * d[0] + p.x, l * d[1] + p.y, l * d[2] + p.z];
    let r = ((q2[1] - p.y) * d[1] + (q2[0] - p.x) * d[0] + (q2[2] - p.z) * d[2]) / l;
    let end = Point3::new(
        (r * l) * d[0] + p.x,
        (r * l) * d[1] + p.y,
        (r * l) * d[2] + p.z,
    );
    (point(p, k), point(end, k))
}

/// What an arc is written as.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum WrittenArc {
    /// A circle.
    Circle { center: Point3, radius: f64 },
    /// An arc about +Z, angles in radians in `[0, 2π)`.
    Arc {
        center: Point3,
        radius: f64,
        start: f64,
        end: f64,
    },
    /// Nothing: the modeler refuses an edge whose ends are closer than its tolerance
    /// without meeting.
    Dropped,
}

/// The modeler's point on the circle of major axis `m` about +Z at `u`.
fn circle_point(c: [f64; 3], m: [f64; 3], u: f64) -> [f64; 3] {
    let n = [0.0, 0.0, 1.0];
    let r = 1.0;
    let p8 = (m[2] * n[1] - m[1] * n[2]) * r;
    let p7 = (m[0] * n[2] - n[0] * m[2]) * r;
    let p1 = (n[0] * m[1] - m[0] * n[1]) * r;
    let (s, co) = (sin(u), cos(u));
    [
        m[0] * co + c[0] + p8 * s,
        m[1] * co + c[1] + p7 * s,
        m[2] * co + c[2] + p1 * s,
    ]
}

/// `v` moved up by whole periods to at least `lo`.
fn lift_to(lo: f64, mut v: f64, p: f64) -> f64 {
    if lo <= v {
        return v;
    }
    v += p;
    if v < lo {
        let k = ((lo - v) / p).ceil();
        v += k * p;
    }
    v
}

/// `v` moved down by whole periods to at most `hi`.
fn drop_to(hi: f64, mut v: f64, p: f64) -> f64 {
    if v <= hi {
        return v;
    }
    v -= p;
    if hi < v {
        let k = ((v - hi) / p).ceil();
        v += -k * p;
    }
    v
}

/// `v` moved by whole periods into `[lo, hi)`.
fn into_range(lo: f64, hi: f64, v: f64, p: f64) -> f64 {
    if v < lo {
        return lift_to(lo, v, p);
    }
    if v < hi {
        return v;
    }
    let mut v = drop_to(hi, v, p);
    if v == hi {
        v -= p;
    }
    v
}

/// The modeler's parameter of `p` on the circle of major axis `m` about +Z, in the
/// half-turn either side of the middle of `range` (or of 0).
fn circle_param(c: [f64; 3], m: [f64; 3], p: [f64; 3], range: Option<(f64, f64)>) -> f64 {
    let n = [0.0, 0.0, 1.0];
    let (mut a1, mut a0, mut a2) = (p[1] - c[1], p[0] - c[0], p[2] - c[2]);
    let d = n[1] * a1 + n[0] * a0 + n[2] * a2;
    a0 -= n[0] * d;
    a1 -= n[1] * d;
    a2 -= n[2] * d;
    let x = m[1] * a1 + m[0] * a0 + m[2] * a2;
    let y = ((n[1] * m[2] - n[2] * m[1]) * a0
        + (n[2] * m[0] - n[0] * m[2]) * a1
        + (n[0] * m[1] - n[1] * m[0]) * a2)
        / 1.0;
    let v = atan2(y, x);
    match range {
        None => into_range(-HALF_TURN - PARAM_MARGIN, HALF_TURN - PARAM_MARGIN, v, TURN),
        Some((s, e)) => {
            let mid = (s + e) / 2.0;
            into_range(
                mid - HALF_TURN - PARAM_MARGIN,
                mid + HALF_TURN - PARAM_MARGIN,
                v,
                TURN,
            )
        }
    }
}

/// `v` mapped by whole periods into `[lo, hi]`, as the modeler's interval mapping does
/// (it picks the nearer end when `v` falls outside after the shift).
fn map_into_interval(lo: f64, hi: f64, v: &mut f64, p: f64) -> bool {
    let orig = *v;
    if lo <= orig && orig <= hi {
        return true;
    }
    let k: f64;
    if lo <= orig {
        let mut w = orig;
        if w <= hi {
            k = 0.0;
        } else {
            w -= p;
            if hi < w {
                let c = ((w - hi) / p).ceil();
                w += -c * p;
                k = -c - 1.0;
            } else {
                k = -1.0;
            }
        }
        *v = w;
    } else {
        let mut w = orig + p;
        if w < lo {
            let c = ((lo - w) / p).ceil();
            w += c * p;
            k = c + 1.0;
        } else {
            k = 1.0;
        }
        *v = w;
    }
    if k == 0.0 {
        *v = orig;
    }
    if 0.0 < k {
        let w = *v;
        if w - hi <= (lo - w) + p {
            return w <= hi;
        }
        *v = if k != 1.0 { w - p } else { orig };
        return false;
    }
    if 0.0 <= k {
        return true;
    }
    let w = *v;
    if lo - w <= (w + p) - hi {
        return lo <= w;
    }
    *v = if k != -1.0 { w + p } else { orig };
    false
}

/// The modeler's foot point of `p` on the circle, as a parameter near `guess`.
fn foot_param(c: [f64; 3], m: [f64; 3], p: [f64; 3], guess: f64) -> f64 {
    let n = [0.0, 0.0, 1.0];
    let (mut a1, mut a0, mut a2) = (p[1] - c[1], p[0] - c[0], p[2] - c[2]);
    let d = n[1] * a1 + n[0] * a0 + n[2] * a2;
    a0 -= n[0] * d;
    a1 -= n[1] * d;
    a2 -= d * n[2];
    let k = ((m[0] * m[0] + m[1] * m[1] + m[2] * m[2]) / (a1 * a1 + a0 * a0 + a2 * a2)).sqrt();
    let f = [a0 * k + c[0], a1 * k + c[1], a2 * k + c[2]];
    let mut v = circle_param(c, m, f, None);
    map_into_interval(guess - TURN * 0.5, TURN * 0.5 + guess, &mut v, TURN);
    v
}

/// An angle as the drawing entity stores it: reduced to `[0, 2π)`, with a remainder
/// within 1e-15 below zero taken as zero.
fn entity_angle(a: f64) -> f64 {
    let t = if a - 1.0 != a { a / TURN } else { 0.0 };
    let f = t.trunc();
    let mut r = (t - f) * TURN;
    if r < 0.0 {
        if r < 1e-15 && -1e-15 < r {
            r = 0.0;
        }
        if r < 0.0 {
            r += TURN;
        }
    }
    if TURN <= r {
        r -= TURN;
    }
    r
}

/// An arc's angle after the unit transform: the direction at the angle mapped and its
/// angle taken again.
fn scaled_angle(a: f64, k: f64) -> f64 {
    let (co, si) = (cos(a), sin(a));
    let x = (si * 0.0 + co * k) + 0.0 * 0.0 + 0.0;
    let y = (si * k + co * 0.0) + 0.0 * 0.0 + 0.0;
    entity_angle(atan2(y - 0.0, x - 0.0))
}

/// What the arc of `center`, `radius` and angles `start` to `end` (the end lifted by
/// whole turns to at least the start) is written as.
///
/// It is a circle when it sweeps a whole turn, or when it sweeps more than three
/// quarters of one and its ends meet within 1e-10. A shorter arc whose ends are closer
/// than the modeler's 1e-6 is dropped. An arc of more than three quarters of a turn whose
/// ends are between 1e-10 and 1e-6 apart is rebuilt by the modeler's repair pass, which
/// moves its centre and radius in the last bits and leaves its end angle past a turn;
/// such an arc is written here with its own values (that pass is not repeated).
pub(crate) fn arc(center: Point3, radius: f64, start: f64, end: f64, k: Scale) -> WrittenArc {
    let c = [center.x, center.y, center.z];
    let s = start;
    let mut e = end;
    while e < s {
        e += TURN;
    }
    let m = [radius, 0.0, 0.0];
    let rad = (m[1] * m[1] + m[0] * m[0] + m[2] * m[2]).sqrt();
    let (ps, pe) = (circle_point(c, m, s), circle_point(c, m, e));
    let gap2 = (ps[1] - pe[1]) * (ps[1] - pe[1])
        + (ps[0] - pe[0]) * (ps[0] - pe[0])
        + (ps[2] - pe[2]) * (ps[2] - pe[2]);
    let closed =
        e - s >= TURN || (CLOSING_SWEEP < e - s && gap2 <= POINT_TOLERANCE * POINT_TOLERANCE);
    let scaled_radius = |r: f64| k.map_or(r, |k| r * k);
    if closed {
        return WrittenArc::Circle {
            center: point(center, k),
            radius: scaled_radius(rad),
        };
    }
    if gap2.sqrt() < MODELER_TOLERANCE && e - s <= CLOSING_SWEEP {
        return WrittenArc::Dropped;
    }
    let s2 = foot_param(c, m, ps, s);
    let e2 = foot_param(c, m, pe, e);
    let mut st = (0.0 + s2) % TURN;
    if st < 0.0 {
        st += TURN;
    }
    let en = (e2 - s2) + st;
    let (mut st, mut en) = (entity_angle(st), entity_angle(en));
    if let Some(k) = k {
        st = scaled_angle(st, k);
        en = scaled_angle(en, k);
    }
    WrittenArc::Arc {
        center: point(center, k),
        radius: scaled_radius(rad),
        start: st,
        end: en,
    }
}

/// An ellipse as written.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct WrittenEllipse {
    pub center: Point3,
    pub major_axis: Vector3,
    pub normal: Vector3,
    pub ratio: f64,
    pub start: f64,
    pub end: f64,
}

fn mul(v: [f64; 3], k: f64) -> [f64; 3] {
    [v[0] * k, v[1] * k, v[2] * k]
}

fn length(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

/// The geometry library's unit vector when an axis is set: the length summed y, x, z,
/// and the vector scaled by its reciprocal when longer than 1e-12.
fn set_unit(v: [f64; 3]) -> [f64; 3] {
    let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
    if l > 1e-12 { mul(v, 1.0 / l) } else { v }
}

/// The geometry library's `normal()`: scaled by the reciprocal of the length.
fn normal_of(v: [f64; 3]) -> [f64; 3] {
    mul(v, 1.0 / length(v))
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        b[2] * a[1] - b[1] * a[2],
        b[0] * a[2] - a[0] * b[2],
        a[0] * b[1] - b[0] * a[1],
    ]
}

/// The frame an ellipse is stored with when a curve is added to a document: each axis
/// times its radius, the lengths of those as the radii, and their unit vectors as the
/// axes, as the document's own ellipse call takes them.
pub(crate) fn document_ellipse(
    x: Vector3,
    y: Vector3,
    major_radius: f64,
    minor_radius: f64,
) -> (Vector3, Vector3, f64, f64) {
    let (x, y) = ([x.x, x.y, x.z], [y.x, y.y, y.z]);
    let (mjv, mnv) = (mul(x, major_radius.abs()), mul(y, minor_radius.abs()));
    let (ra, rb) = (length(mjv), length(mnv));
    let (mju, mnu) = (set_unit(normal_of(mjv)), set_unit(normal_of(mnv)));
    let v = |a: [f64; 3]| Vector3::new(a[0], a[1], a[2]);
    (v(mju), v(mnu), ra, rb)
}

/// The document ellipse of `center`, unit axes `x` (major) and `y` (minor), radii and
/// angles `start` to `end` (the end at least the start) as written, or `None` when the
/// modeler refuses it. A sweep of a whole turn or more is written as the whole ellipse,
/// from −π to π; a shorter one whose ends are closer than the modeler's 1e-6 is refused
/// (as an arc is; the recordings show it for a sweep of zero).
#[allow(clippy::too_many_arguments)]
pub(crate) fn ellipse(
    center: Point3,
    x: Vector3,
    y: Vector3,
    major_radius: f64,
    minor_radius: f64,
    start: f64,
    end: f64,
    k: Scale,
) -> Option<WrittenEllipse> {
    let (mju, mnu) = ([x.x, x.y, x.z], [y.x, y.y, y.z]);
    let (ra1, rb1) = (major_radius, minor_radius);
    let (s1, e1) = (0.0 + start, 0.0 + end);
    if e1 - s1 < TURN {
        let at = |t: f64| {
            let (co, si) = (cos(t), sin(t));
            [
                mju[0] * ra1 * co + mnu[0] * rb1 * si,
                mju[1] * ra1 * co + mnu[1] * rb1 * si,
                mju[2] * ra1 * co + mnu[2] * rb1 * si,
            ]
        };
        let (a, b) = (at(s1), at(e1));
        let gap = ((a[0] - b[0]) * (a[0] - b[0])
            + (a[1] - b[1]) * (a[1] - b[1])
            + (a[2] - b[2]) * (a[2] - b[2]))
            .sqrt();
        if gap < MODELER_TOLERANCE {
            return None;
        }
    }
    // The modeler's ellipse: the major vector, the ratio and the normal.
    let m = mul(mju, ra1);
    let r = rb1 / ra1;
    let n = set_unit(cross(mju, mnu));
    let (ps, pe) = if e1 - s1 >= TURN {
        (-HALF_TURN, HALF_TURN)
    } else {
        (s1, e1)
    };
    // The drawing ellipse made from centre, normal, major vector and ratio.
    let ram = length(m);
    let rbm = ram * r.min(1.0);
    let (gmj, gmn) = (set_unit(m), set_unit(cross(n, m)));
    let (gmj, gmn, ram, rbm) = match k {
        None => (gmj, gmn, ram, rbm),
        Some(k) => {
            let (a, b) = (vector(gmj, k), vector(gmn, k));
            let d = length(a);
            (
                [a[0] / d, a[1] / d, a[2] / d],
                [b[0] / d, b[1] / d, b[2] / d],
                ram * d,
                rbm * d,
            )
        }
    };
    let nv = cross(gmj, gmn);
    Some(WrittenEllipse {
        center: point(center, k),
        major_axis: Vector3::new(ram * gmj[0], ram * gmj[1], ram * gmj[2]),
        // The written normal carries no negative zero.
        normal: Vector3::new(nv[0] + 0.0, nv[1] + 0.0, nv[2] + 0.0),
        ratio: rbm / ram,
        start: ps,
        end: pe,
    })
}
