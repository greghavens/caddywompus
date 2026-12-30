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

use cw_math::libm::{acos, atan2, cos, sin};

use super::export2d_closed_arc::{DrawingArc, closed_edge};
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

/// The modeler's angle resolution: limiting a periodic curve to a range at least a
/// period plus this long leaves the whole curve.
const ANGLE_RESOLUTION: f64 = 1e-10;

/// How close to a whole period an edge's range must be for the modeler to keep it a
/// whole period when one of its vertices moves.
const WHOLE_PERIOD_GAP: f64 = 1e-11;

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

/// +Z, the normal of every circle the exporter makes from a document arc.
const Z: [f64; 3] = [0.0, 0.0, 1.0];

/// The modeler's point on the circle of major axis `m` about +Z at `u`.
pub(crate) fn circle_point(c: [f64; 3], m: [f64; 3], u: f64) -> [f64; 3] {
    circle_point_about(c, Z, m, u)
}

/// The modeler's point on the circle of unit normal `n` and major axis `m` at `u`.
pub(crate) fn circle_point_about(c: [f64; 3], n: [f64; 3], m: [f64; 3], u: f64) -> [f64; 3] {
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

/// The modeler's parameter of `p` on the circle of major axis `m` of unit normal `n`, in the
/// half-turn either side of the middle of `range` (or of 0).
fn circle_param_about(
    c: [f64; 3],
    n: [f64; 3],
    m: [f64; 3],
    p: [f64; 3],
    range: Option<(f64, f64)>,
) -> f64 {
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

/// The modeler's parameter of `p` on the circle limited to `start..end`, given the
/// parameter `guess` it is expected near: the angle in the half turn either side of the
/// range's middle, then [`toward_guess`].
fn bounded_param(c: [f64; 3], m: [f64; 3], p: [f64; 3], start: f64, end: f64, guess: f64) -> f64 {
    bounded_param_about(c, Z, m, p, start, end, guess)
}

/// [`bounded_param`] on the circle of unit normal `n`.
#[allow(clippy::too_many_arguments)]
fn bounded_param_about(
    c: [f64; 3],
    n: [f64; 3],
    m: [f64; 3],
    p: [f64; 3],
    start: f64,
    end: f64,
    guess: f64,
) -> f64 {
    toward_guess(
        circle_param_about(c, n, m, p, Some((start, end))),
        start,
        end,
        guess,
    )
}

/// The parameter `v`, found in the half turn either side of the middle of `start..end`,
/// moved a period towards `guess` when the range is within the parameter resolution of
/// a whole turn and `v` sits within it of that end of the window: up when `v` is at the
/// low end and the guess is past the middle less the resolution, down when it is at the
/// high end and the guess is below that.
fn toward_guess(v: f64, start: f64, end: f64, guess: f64) -> f64 {
    let mid = (end + start) * 0.5;
    let (lo, hi) = (mid - HALF_TURN, mid + HALF_TURN);
    let length = if start <= end { end - start } else { -1.0 };
    let off = (length - TURN).abs();
    if off.is_nan() || PARAM_MARGIN <= off {
        return v;
    }
    if (v - lo).abs() < PARAM_MARGIN && mid - PARAM_MARGIN < guess {
        return v + TURN;
    }
    if PARAM_MARGIN <= (v - hi).abs() || mid - PARAM_MARGIN <= guess {
        return v;
    }
    v - TURN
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
pub(crate) fn foot_param(c: [f64; 3], m: [f64; 3], p: [f64; 3], guess: f64) -> f64 {
    foot_param_about(c, Z, m, p, guess)
}

/// [`foot_param`] on the circle of unit normal `n`.
pub(crate) fn foot_param_about(
    c: [f64; 3],
    n: [f64; 3],
    m: [f64; 3],
    p: [f64; 3],
    guess: f64,
) -> f64 {
    let (mut a1, mut a0, mut a2) = (p[1] - c[1], p[0] - c[0], p[2] - c[2]);
    let d = n[1] * a1 + n[0] * a0 + n[2] * a2;
    a0 -= n[0] * d;
    a1 -= n[1] * d;
    a2 -= d * n[2];
    let k = ((m[0] * m[0] + m[1] * m[1] + m[2] * m[2]) / (a1 * a1 + a0 * a0 + a2 * a2)).sqrt();
    let f = [a0 * k + c[0], a1 * k + c[1], a2 * k + c[2]];
    let mut v = circle_param_about(c, n, m, f, None);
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

/// An arc's angle after the unit transform, for an arc whose normal was `before` and is
/// `after` once transformed: the direction at the angle taken from the arc's plane to the
/// world, mapped, less the mapped origin, taken into the plane of the new normal, and its
/// angle taken again.
fn scaled_angle_about(a: f64, k: f64, before: [f64; 3], after: [f64; 3]) -> f64 {
    let w = plane_to_world(before, [cos(a), sin(a), 0.0]);
    let q = point(Point3::new(w[0], w[1], w[2]), Some(k));
    let o = point(Point3::new(0.0, 0.0, 0.0), Some(k));
    let e = world_to_plane(after, [q.x - o.x, q.y - o.y, q.z - o.z]);
    entity_angle(atan2(e[1], e[0]))
}

/// What the arc of `center`, `radius` and angles `start` to `end` (the end lifted by
/// whole turns to at least the start) is written as.
///
/// It is a circle when it sweeps a whole turn, or when it sweeps more than three
/// quarters of one and its ends meet within 1e-10. A shorter arc whose ends are closer
/// than the modeler's 1e-6 is dropped. An arc of more than three quarters of a turn whose
/// ends are between 1e-10 and 1e-6 apart becomes a closed edge in the modeler's repair
/// pass and is written as that edge reads back (see `export2d_closed_arc`).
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
    // The modeler limits its periodic circle to the range only when the range is shorter
    // than a period and its angle resolution; otherwise the edge is the whole circle.
    let whole = TURN + ANGLE_RESOLUTION <= e - s;
    let closed = whole || (CLOSING_SWEEP < e - s && gap2 <= POINT_TOLERANCE * POINT_TOLERANCE);
    let scaled_radius = |r: f64| k.map_or(r, |k| r * k);
    if closed {
        return WrittenArc::Circle {
            center: point(center, k),
            radius: scaled_radius(rad),
        };
    }
    if gap2.sqrt() < MODELER_TOLERANCE {
        if e - s <= CLOSING_SWEEP {
            return WrittenArc::Dropped;
        }
        // The repair pass closes the edge: one vertex, the start moved onto the circle.
        let lo = foot_param(c, m, ps, s);
        let hi = moved_start_range_end(s, e, lo);
        return closed_arc(c, m, lo, hi, k);
    }
    // The repair pass moves each vertex to its foot point on the circle, the start first.
    // When the end vertex's parameter on the edge falls below the start's, the edge runs
    // from the end vertex's foot point, taken near the start, to the old end.
    let (s2, e2) = if bounded_param(c, m, pe, s, e, e) < bounded_param(c, m, ps, s, e, s) {
        (foot_param(c, m, pe, s), e)
    } else {
        let lo = foot_param(c, m, ps, s);
        let hi = moved_start_range_end(s, e, lo);
        let moved = foot_param(c, m, pe, e);
        (
            moved_end_range_start(lo, hi, moved),
            if hi == moved { hi } else { moved },
        )
    };
    if e2 - s2 == TURN {
        // A whole turn: the edge is read back as a closed one.
        return closed_arc(c, m, s2, e2, k);
    }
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

/// What the exporter writes for a closed edge on the circle over `lo..hi`.
fn closed_arc(c: [f64; 3], m: [f64; 3], lo: f64, hi: f64, k: Scale) -> WrittenArc {
    let scaled_radius = |r: f64| k.map_or(r, |k| r * k);
    match closed_edge(c, m, lo, hi, |u| circle_point(c, m, u)) {
        DrawingArc::Circle { center, radius } => WrittenArc::Circle {
            center: point(Point3::new(center[0], center[1], center[2]), k),
            radius: scaled_radius(radius),
        },
        DrawingArc::Arc {
            center,
            radius,
            start,
            end,
        } => {
            let (start, end) = match k {
                Some(k) => (scaled_angle(start, k), scaled_angle(end, k)),
                None => (start, end),
            };
            WrittenArc::Arc {
                center: point(Point3::new(center[0], center[1], center[2]), k),
                radius: scaled_radius(radius),
                start,
                end,
            }
        }
    }
}

/// The start of the range `start..end` once the edge's end vertex moves to parameter
/// `moved`: the mirror of [`moved_start_range_end`]. The range then ends at `moved`, and
/// it starts a period before it when the range was within 1e-11 of a period or when
/// keeping the start would make it longer than a period.
fn moved_end_range_start(start: f64, end: f64, moved: f64) -> f64 {
    if end == moved {
        return start;
    }
    let whole = WHOLE_PERIOD_GAP > TURN - (end - start);
    if whole || TURN < moved - start {
        moved - TURN
    } else {
        start
    }
}

/// The end of the range `start..end` of an edge on the modeler circle once the edge's
/// start vertex moves to parameter `moved`: the range then starts at `moved`, and it ends
/// a period after it when the old range was within 1e-11 of a period or when keeping the
/// old end would make it longer than a period. A vertex that does not move leaves the
/// range as it was.
fn moved_start_range_end(start: f64, end: f64, moved: f64) -> f64 {
    if start == moved {
        return end;
    }
    let whole = WHOLE_PERIOD_GAP > TURN - (end - start);
    if whole || TURN < end - moved {
        TURN + moved
    } else {
        end
    }
}

/// The kernel's unit vector: the length summed x, y, z, each component divided by it.
fn kernel_unit(v: [f64; 3]) -> [f64; 3] {
    let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    [v[0] / l, v[1] / l, v[2] / l]
}

/// The arbitrary axis of the unit normal `n`: `W × n` with `W` +Z, or +Y when `n` lies
/// within 1/64 of ±Z in both x and y, made a unit vector.
pub(crate) fn arbitrary_axis(n: [f64; 3]) -> [f64; 3] {
    let w = if 0.015625 <= n[0].abs() || 0.015625 <= n[1].abs() {
        [0.0, 0.0, 1.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    set_unit([
        w[1] * n[2] - w[2] * n[1],
        w[2] * n[0] - w[0] * n[2],
        w[0] * n[1] - w[1] * n[0],
    ])
}

/// The angle about the unit normal `n` from the reference direction `r` to the unit
/// major direction `m`, in `[0, 2π]`: the angle between `r × n` and `m × n` (each made a
/// unit vector), negated when `(r × m)·n` is negative.
fn angle_about(n: [f64; 3], r: [f64; 3], m: [f64; 3]) -> f64 {
    let a = kernel_unit([
        r[1] * n[2] - r[2] * n[1],
        n[0] * r[2] - r[0] * n[2],
        r[0] * n[1] - n[0] * r[1],
    ]);
    let b = kernel_unit([
        m[1] * n[2] - m[2] * n[1],
        n[0] * m[2] - m[0] * n[2],
        m[0] * n[1] - n[0] * m[1],
    ]);
    let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let mut v = if d <= 1.0 {
        if -1.0 <= d { acos(d) } else { HALF_TURN }
    } else {
        0.0
    };
    if (m[0] * r[2] - r[0] * m[2]) * n[1]
        + (m[2] * r[1] - m[1] * r[2]) * n[0]
        + (r[0] * m[1] - m[0] * r[1]) * n[2]
        < 0.0
    {
        v = -v;
    }
    if v < 0.0 {
        v += TURN;
    }
    if TURN < v {
        v -= TURN;
    }
    v
}

/// The two ends of a spline written as a line: the modeler's straight from `root` along
/// the unit vector `d` (scale 1), each end vertex moved to its foot on it.
pub(crate) fn simplified_line(
    root: [f64; 3],
    d: [f64; 3],
    ps: [f64; 3],
    pe: [f64; 3],
    k: Scale,
) -> (Point3, Point3) {
    let at = |p: [f64; 3]| {
        let t = ((p[1] - root[1]) * d[1] + (p[0] - root[0]) * d[0] + (p[2] - root[2]) * d[2]) / 1.0;
        let t = t * 1.0;
        Point3::new(t * d[0] + root[0], t * d[1] + root[1], t * d[2] + root[2])
    };
    (point(at(ps), k), point(at(pe), k))
}

/// What a spline the modeler made into the circle of centre `c`, unit normal `n` and
/// major axis `m` over `start..end` is written as, its end vertices at `ps` and `pe`. A
/// closed one is a circle. Otherwise, when `repaired`, the repair pass moves each vertex
/// to its foot on the circle, as for a document arc ([`arc`]); a piece of a spline cut at
/// its corners is made after that pass and keeps the range the modeler gave it. The
/// angles are measured from the
/// reference direction of the normal's arbitrary axis: the major axis's angle from it
/// plus the start, reduced to a turn, and the sweep added for the end. In a scaled unit
/// the angles are then taken again as the arc's transform takes them, from the stored
/// normal before and the normal after the transform (`frame`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn simplified_circle(
    c: [f64; 3],
    n: [f64; 3],
    m: [f64; 3],
    start: f64,
    end: f64,
    ps: [f64; 3],
    pe: [f64; 3],
    closed: bool,
    repaired: bool,
    k: Scale,
    frame: ([f64; 3], [f64; 3]),
) -> WrittenArc {
    let center = Point3::new(c[0], c[1], c[2]);
    let rad = (m[1] * m[1] + m[0] * m[0] + m[2] * m[2]).sqrt();
    let scaled_radius = |r: f64| k.map_or(r, |k| r * k);
    if closed {
        return WrittenArc::Circle {
            center: point(center, k),
            radius: scaled_radius(rad),
        };
    }
    let (s, e) = (start, end);
    let (s2, e2) = if !repaired {
        (s, e)
    } else if bounded_param_about(c, n, m, pe, s, e, e) < bounded_param_about(c, n, m, ps, s, e, s)
    {
        (foot_param_about(c, n, m, pe, s), e)
    } else {
        let lo = foot_param_about(c, n, m, ps, s);
        let hi = moved_start_range_end(s, e, lo);
        let moved = foot_param_about(c, n, m, pe, e);
        (
            moved_end_range_start(lo, hi, moved),
            if hi == moved { hi } else { moved },
        )
    };
    // The bridge reads the angles about the normal made a unit vector once more.
    let nu = cw_geom::spline_out::normalize(n);
    let offset = angle_about(nu, kernel_unit(arbitrary_axis(nu)), kernel_unit(m));
    let mut st = (offset + s2) % TURN;
    if st < 0.0 {
        st += TURN;
    }
    let en = (e2 - s2) + st;
    let (mut st, mut en) = (entity_angle(st), entity_angle(en));
    if let Some(k) = k {
        let (before, after) = frame;
        st = scaled_angle_about(st, k, before, after);
        en = scaled_angle_about(en, k, before, after);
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
    Some(modeler_ellipse(center, n, m, r, ps, pe, k))
}

/// The drawing ellipse the modeler's ellipse of centre `center`, unit normal `n`, major
/// axis `m` and radius ratio `r` over `ps..pe` is written as: the minor axis the normal,
/// made a unit vector by the geometry library, across the major axis; the axes made unit
/// vectors, scaled by `k`, and the normal their cross product.
fn modeler_ellipse(
    center: Point3,
    n: [f64; 3],
    m: [f64; 3],
    r: f64,
    ps: f64,
    pe: f64,
    k: Scale,
) -> WrittenEllipse {
    let ram = length(m);
    let rbm = ram * r.min(1.0);
    let (gmj, gmn) = (set_unit(m), set_unit(cross(set_unit(n), m)));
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
    WrittenEllipse {
        center: point(center, k),
        major_axis: Vector3::new(ram * gmj[0], ram * gmj[1], ram * gmj[2]),
        // The written normal carries no negative zero.
        normal: Vector3::new(nv[0] + 0.0, nv[1] + 0.0, nv[2] + 0.0),
        ratio: rbm / ram,
        start: ps,
        end: pe,
    }
}

/// What a spline the modeler made into the ellipse of centre `c`, unit normal `n`, major
/// axis `m` and radius ratio `r` over `start..end` is written as: a closed one as the
/// whole ellipse, from −π to π.
#[allow(clippy::too_many_arguments)]
pub(crate) fn simplified_ellipse(
    c: [f64; 3],
    n: [f64; 3],
    m: [f64; 3],
    r: f64,
    start: f64,
    end: f64,
    closed: bool,
    k: Scale,
) -> WrittenEllipse {
    let (s, e) = if closed {
        (-HALF_TURN, HALF_TURN)
    } else {
        (start, end)
    };
    modeler_ellipse(Point3::new(c[0], c[1], c[2]), n, m, r, s, e, k)
}

/// The normal a drawing circle or arc keeps for the modeler's normal `n`: made a unit
/// vector by the bridge and again by the arc as it is set, then +Z itself when within the
/// vector tolerance of it, and otherwise made a unit vector a third time as it is stored.
pub(crate) fn stored_normal(n: [f64; 3]) -> [f64; 3] {
    use cw_geom::spline_out::{normalize, vectors_equal};
    let n = normalize(normalize(n));
    if vectors_equal(n, Z) { Z } else { normalize(n) }
}

/// The normal a closed circle the modeler made from a spline is written with. The bridge
/// reads a closed edge back as the geometry library's arc, set from the circle's centre,
/// its normal and its major axis, each made a unit vector by multiplying by the
/// reciprocal of its length; the drawing circle takes that arc's normal, the major axis
/// across the minor.
pub(crate) fn closed_circle_normal(n: [f64; 3], m: [f64; 3]) -> [f64; 3] {
    let unit = |v: [f64; 3]| {
        let l = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        if 1e-12 < l {
            let r = 1.0 / l;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let reference = unit(m);
    let arc =
        super::export2d_closed_arc::GeArc::from_frame([0.0; 3], unit(n), reference, 1.0, 0.0, TURN);
    arc.normal()
}

/// The world point `p` in the world from the coordinate system of the plane of normal
/// `n`: the transpose of [`world_to_plane`], each column's product summed in the
/// library's order.
fn plane_to_world(n: [f64; 3], q: [f64; 3]) -> [f64; 3] {
    use cw_geom::spline_out::{cross as gcross, normalize, perpendicular};
    if codirectional_with_z(n) {
        return [q[0] + 0.0, q[1] + 0.0, q[2] + 0.0];
    }
    let a = normalize(n);
    let x = normalize(perpendicular(a));
    let y = gcross(a, x);
    [
        (y[0] * q[1] + x[0] * q[0]) + a[0] * q[2] + 0.0,
        (x[1] * q[0] + y[1] * q[1]) + a[1] * q[2] + 0.0,
        (x[2] * q[0] + y[2] * q[1]) + a[2] * q[2] + 0.0,
    ]
}

/// Whether `n` is codirectional with +Z as the geometry library tests it.
fn codirectional_with_z(n: [f64; 3]) -> bool {
    let unit_or = |v: [f64; 3]| {
        let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if 1e-12 < l {
            let r = 1.0 / l;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let (a, z) = (unit_or(n), unit_or(Z));
    let (dx, dy, dz) = (a[0] - z[0], a[1] - z[1], a[2] - z[2]);
    (dy * dy + dx * dx + dz * dz).sqrt() <= 1e-12
}

/// The centre, in the coordinate system of its plane, and the normal of a drawing circle
/// or arc of world centre `c` and kept normal `kept` once the unit transform is applied.
/// Without a scale the centre is converted as it is set. With one, the entity is
/// transformed as a drawing circle is: its centre read back into the world, scaled, its
/// normal scaled and made a unit vector, kept as a set normal is, and the centre set
/// again in the new normal's plane.
pub(crate) fn transformed_circle(c: [f64; 3], kept: [f64; 3], k: Scale) -> ([f64; 3], [f64; 3]) {
    use cw_geom::spline_out::{normalize, vectors_equal};
    let q = world_to_plane(kept, c);
    let Some(k) = k else {
        return (q, kept);
    };
    let w = plane_to_world(kept, q);
    let w = point(Point3::new(w[0], w[1], w[2]), Some(k));
    let v = vector(kept, k);
    let v = if vectors_equal(v, [0.0; 3]) {
        kept
    } else {
        normalize(v)
    };
    let n2 = if vectors_equal(v, Z) { Z } else { normalize(v) };
    (world_to_plane(n2, [w.x, w.y, w.z]), n2)
}

/// The world point `p` in the coordinate system of the plane of normal `n`, as the drawing
/// library converts a centre: the identity when `n` is codirectional with +Z, otherwise
/// the rows `x = perp(n̂)`, `n̂ × x` and `n̂`, each a unit vector; each row's product with
/// `p` summed in the library's order.
pub(crate) fn world_to_plane(n: [f64; 3], p: [f64; 3]) -> [f64; 3] {
    use cw_geom::spline_out::{cross as gcross, normalize, perpendicular};
    let unit_or = |v: [f64; 3]| {
        let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if 1e-12 < l {
            let r = 1.0 / l;
            [v[0] * r, v[1] * r, v[2] * r]
        } else {
            v
        }
    };
    let (a, z) = (unit_or(n), unit_or(Z));
    let (dx, dy, dz) = (a[0] - z[0], a[1] - z[1], a[2] - z[2]);
    let rows = if (dy * dy + dx * dx + dz * dz).sqrt() <= 1e-12 {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    } else {
        let a = normalize(n);
        let x = normalize(perpendicular(a));
        [x, gcross(a, x), a]
    };
    [
        (rows[0][1] * p[1] + rows[0][0] * p[0]) + rows[0][2] * p[2] + 0.0,
        (rows[1][0] * p[0] + rows[1][1] * p[1]) + rows[1][2] * p[2] + 0.0,
        (rows[2][0] * p[0] + rows[2][1] * p[1]) + rows[2][2] * p[2] + 0.0,
    ]
}

#[cfg(test)]
mod tests {
    use super::{
        HALF_TURN, PARAM_MARGIN, TURN, moved_end_range_start, moved_start_range_end, toward_guess,
    };

    /// The full-turn adjustment compares as the modeler does: strictly below the
    /// resolution for the low end and the guess, and the guess at or above the middle
    /// less the resolution keeps the high end.
    #[test]
    fn toward_guess_boundaries() {
        let (start, end) = (0.25, 0.25 + TURN - 5e-11);
        let mid = (end + start) * 0.5;
        let (lo, hi) = (mid - HALF_TURN, mid + HALF_TURN);
        let at = mid - PARAM_MARGIN;
        // At the low end, a guess past the boundary moves up a period; one on it does not.
        assert_eq!(toward_guess(lo, start, end, end), lo + TURN);
        assert_eq!(toward_guess(lo, start, end, at), lo);
        // At the high end, a guess on the boundary keeps the value; one below moves down.
        assert_eq!(toward_guess(hi, start, end, at), hi);
        assert_eq!(toward_guess(hi, start, end, start), hi - TURN);
        // A range not within the resolution of a turn leaves the value alone.
        assert_eq!(toward_guess(lo, start, start + TURN - 2e-10, end), lo);
    }

    /// The last end after a start of zero that leaves more than 1e-11 of a turn. The gap a
    /// range near a turn leaves is a multiple of 2^-50, which 1e-11 is not, so no range
    /// leaves exactly 1e-11 and the next end up leaves less.
    fn last_end_short_of_the_gap() -> f64 {
        let mut end = TURN - 1e-11;
        while TURN - end <= 1e-11 {
            end = f64::from_bits(end.to_bits() - 1);
        }
        while TURN - f64::from_bits(end.to_bits() + 1) > 1e-11 {
            end = f64::from_bits(end.to_bits() + 1);
        }
        end
    }

    /// A range more than 1e-11 short of a turn is not a whole period, so a moved start keeps
    /// the old end; the next longer range is a whole period, ended a turn after the start.
    #[test]
    fn a_range_within_the_gap_of_a_turn_is_a_whole_period() {
        let end = last_end_short_of_the_gap();
        assert_eq!(moved_start_range_end(0.0, end, 1e-13), end);
        let longer = f64::from_bits(end.to_bits() + 1);
        assert_eq!(moved_start_range_end(0.0, longer, 1e-13), TURN + 1e-13);
    }

    /// A range of unknown length is neither a whole period nor too long, so the end is kept.
    #[test]
    fn a_range_of_unknown_length_keeps_its_end() {
        assert!(moved_start_range_end(0.0, f64::NAN, 1e-3).is_nan());
        assert_eq!(moved_start_range_end(f64::NAN, 1.0, 0.5), 1.0);
    }

    /// A vertex that stays where the range starts leaves the range alone, and a moved one
    /// that would make the range longer than a turn ends it a turn after the vertex.
    #[test]
    fn a_moved_start_never_leaves_a_range_longer_than_a_turn() {
        assert_eq!(
            moved_start_range_end(1.0, 1.0 + TURN + 1e-11, 1.0),
            1.0 + TURN + 1e-11
        );
        assert_eq!(moved_start_range_end(0.0, 6.0, -0.5), TURN + -0.5);
        assert_eq!(moved_start_range_end(0.0, 6.0, 0.25), 6.0);
        // Exactly a turn from the moved start is not longer than a turn, so the end stays
        // even where a turn after the start would round to another value.
        let (end, moved) = (2.5152271334485037, -3.767958173731082);
        assert_eq!(end - moved, TURN);
        assert_ne!(TURN + moved, end);
        assert_eq!(moved_start_range_end(0.0, end, moved), end);
    }

    /// The end vertex moves as the start does, mirrored: an unmoved end keeps the range,
    /// a moved one that would leave the range longer than a turn, or one on a range within
    /// the gap of a turn, starts it a turn before the vertex.
    #[test]
    fn a_moved_end_never_leaves_a_range_longer_than_a_turn() {
        assert_eq!(
            moved_end_range_start(1.0, 1.0 + TURN + 1e-11, 1.0 + TURN + 1e-11),
            1.0
        );
        assert_eq!(moved_end_range_start(0.0, 6.0, 6.5), 6.5 - TURN);
        assert_eq!(moved_end_range_start(0.0, 6.0, 5.75), 0.0);
        let end = last_end_short_of_the_gap();
        assert_eq!(moved_end_range_start(0.0, end, end - 1e-13), 0.0);
        let longer = f64::from_bits(end.to_bits() + 1);
        assert_eq!(
            moved_end_range_start(0.0, longer, longer - 1e-13),
            longer - 1e-13 - TURN
        );
        // Exactly a turn from the start is not longer than a turn, so the start stays.
        let (start, moved) = (-3.767958173731082, 2.5152271334485037);
        assert_eq!(moved - start, TURN);
        assert_eq!(moved_end_range_start(start, 2.0, moved), start);
    }
}
