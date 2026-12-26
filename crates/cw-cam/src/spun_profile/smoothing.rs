//! Profile smoothing: merging runs of short pieces of a closed profile into longer lines and
//! arcs that stay within a tolerance of the original corner points.

use super::subdivision::{ProfileEntity, is_improper, normalized2};

type V2 = [f64; 2];

/// True when every start point of `p[first..=last]` lies within `tol` of the chord from the
/// start of `p[first]` to the start of `p[last]`.
#[must_use]
pub fn line_fits_points(p: &[ProfileEntity], first: usize, last: usize, tol: f64) -> bool {
    let a = p[first].start();
    let b = p[last].start();
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let mut i = first;
    loop {
        let q = p[i].start();
        let t = ((q[1] - a[1]) * dy + (q[0] - a[0]) * dx) / (dx * dx + dy * dy);
        let f: V2 = [dx * t + a[0], dy * t + a[1]];
        let (ux, uy) = (a[0] - f[0], a[1] - f[1]);
        let d = if uy * uy + ux * ux <= 0.0
            || (b[1] - f[1]) * (b[1] - f[1]) + (b[0] - f[0]) * (b[0] - f[0]) <= 0.0
            || 0.0 <= (f[1] - b[1]) * uy + (f[0] - b[0]) * ux
        {
            ((f[1] - q[1]) * (f[1] - q[1]) + (f[0] - q[0]) * (f[0] - q[0])).sqrt()
        } else {
            let da = ((a[1] - q[1]) * (a[1] - q[1]) + (a[0] - q[0]) * (a[0] - q[0])).sqrt();
            let db = ((b[1] - q[1]) * (b[1] - q[1]) + (b[0] - q[0]) * (b[0] - q[0])).sqrt();
            if db <= da { db } else { da }
        };
        if tol < d {
            return false;
        }
        if i == last {
            return true;
        }
        i += 1;
    }
}

/// Replace each longest run of straight pieces whose corners stay within `tol` of a single
/// chord by that chord; arcs are kept.
pub fn fit_lines(p: &mut Vec<ProfileEntity>, tol: f64) {
    let n = p.len();
    let mut out = Vec::with_capacity(n);
    let is_arc = |e: &ProfileEntity| matches!(e, ProfileEntity::Arc { .. });
    let mut i = 0;
    while i < n {
        if is_arc(&p[i]) || i + 1 == n {
            out.push(p[i]);
            i += 1;
            continue;
        }
        let mut last = i;
        let mut k = i + 1;
        while !is_arc(&p[last]) {
            if !line_fits_points(p, i, k, tol) {
                break;
            }
            last = k;
            k += 1;
            if k == n {
                break;
            }
        }
        if last == i {
            out.push(p[i]);
            i += 1;
        } else {
            out.push(ProfileEntity::Line {
                start: p[i].start(),
                end: p[last].start(),
            });
            i = last;
        }
    }
    *p = out;
}

/// Below this squared distance from the centre a point counts as being at the centre.
const ARC_CENTRE_DIST_SQ: f64 = 1.0000000000000001e-07 * 1.0000000000000001e-07;

fn is_arc(e: &ProfileEntity) -> bool {
    matches!(e, ProfileEntity::Arc { .. })
}

fn center_of(e: &ProfileEntity) -> V2 {
    match *e {
        ProfileEntity::Arc { center, .. } => center,
        ProfileEntity::Line { .. } => [0.0, 0.0],
    }
}

fn clockwise_of(e: &ProfileEntity) -> bool {
    match *e {
        ProfileEntity::Arc { clockwise, .. } => clockwise,
        ProfileEntity::Line { .. } => false,
    }
}

fn len(a: V2, b: V2) -> f64 {
    ((a[1] - b[1]) * (a[1] - b[1]) + (a[0] - b[0]) * (a[0] - b[0])).sqrt()
}

/// Distance from `p` to the segment `a b`.
fn dist_point_segment(p: V2, a: V2, b: V2) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let t = ((p[1] - a[1]) * dy + (p[0] - a[0]) * dx) / (dy * dy + dx * dx);
    let f: V2 = [t * dx + a[0], t * dy + a[1]];
    let (uy, ux) = (a[1] - f[1], a[0] - f[0]);
    if uy * uy + ux * ux <= 0.0
        || (b[1] - f[1]) * (b[1] - f[1]) + (b[0] - f[0]) * (b[0] - f[0]) <= 0.0
        || 0.0 <= (f[1] - b[1]) * uy + (f[0] - b[0]) * ux
    {
        ((f[1] - p[1]) * (f[1] - p[1]) + (f[0] - p[0]) * (f[0] - p[0])).sqrt()
    } else {
        let da = ((a[1] - p[1]) * (a[1] - p[1]) + (a[0] - p[0]) * (a[0] - p[0])).sqrt();
        let db = ((b[1] - p[1]) * (b[1] - p[1]) + (b[0] - p[0]) * (b[0] - p[0])).sqrt();
        if da < db { da } else { db }
    }
}

/// Distance from `p` to the counter-clockwise arc from `a` to `b` about `c`.
fn dist_point_arc(p: V2, a: V2, b: V2, c: V2) -> f64 {
    let r = ((a[1] - c[1]) * (a[1] - c[1]) + (a[0] - c[0]) * (a[0] - c[0])).sqrt();
    let v = [p[0] - c[0], p[1] - c[1]];
    if ARC_CENTRE_DIST_SQ > v[1] * v[1] + v[0] * v[0] {
        return r;
    }
    let n = normalized2(v);
    let q = [r * n[0] + c[0], r * n[1] + c[1]];
    let on_arc = 0.0 >= (a[1] - q[1]) * (a[1] - q[1]) + (a[0] - q[0]) * (a[0] - q[0])
        || 0.0 >= (b[1] - q[1]) * (b[1] - q[1]) + (b[0] - q[0]) * (b[0] - q[0])
        || (a[0] - b[0]) * (q[1] - a[1]) - (a[1] - b[1]) * (q[0] - a[0]) >= 0.0;
    if on_arc {
        ((q[1] - p[1]) * (q[1] - p[1]) + (q[0] - p[0]) * (q[0] - p[0])).sqrt()
    } else {
        let da = ((a[1] - p[1]) * (a[1] - p[1]) + (a[0] - p[0]) * (a[0] - p[0])).sqrt();
        let db = ((b[1] - p[1]) * (b[1] - p[1]) + (b[0] - p[0]) * (b[0] - p[0])).sqrt();
        if da < db { da } else { db }
    }
}

/// Largest distance of the piece `e` from the arc `a b` about `c`: its ends, and the foot of
/// the centre on it when that foot lies within the piece.
fn piece_arc_deviation(e: &ProfileEntity, a: V2, b: V2, c: V2) -> f64 {
    let (s, t) = (e.start(), e.end());
    let (dx, dy) = (t[0] - s[0], t[1] - s[1]);
    let k = ((c[0] - s[0]) * dx + (c[1] - s[1]) * dy) / (dy * dy + dx * dx);
    let f = [k * dx + s[0], k * dy + s[1]];
    let (uy, ux) = (s[1] - f[1], s[0] - f[0]);
    let mut m = if uy * uy + ux * ux <= 0.0
        || (t[1] - f[1]) * (t[1] - f[1]) + (t[0] - f[0]) * (t[0] - f[0]) <= 0.0
        || 0.0 <= (f[1] - t[1]) * uy + (f[0] - t[0]) * ux
    {
        dist_point_arc(f, a, b, c)
    } else {
        -1.0
    };
    let d1 = dist_point_arc(t, a, b, c);
    let d0 = dist_point_arc(s, a, b, c);
    let d = if d0 <= d1 { d1 } else { d0 };
    if m <= d {
        m = d;
    }
    m
}

/// True when every piece of `p[first..last]` stays within `tol` of the arc `a b` about `c`.
fn arc_contains_chain(
    p: &[ProfileEntity],
    a: V2,
    b: V2,
    c: V2,
    first: usize,
    last: usize,
    tol: f64,
) -> bool {
    p[first..last].iter().all(|e| {
        let m = piece_arc_deviation(e, a, b, c);
        !(tol <= m && m != tol)
    })
}

/// Mean squared deviation of the pieces `p[first..last]` from the arc `a b` about `c`.
fn arc_squared_mean_deviation(
    p: &[ProfileEntity],
    a: V2,
    b: V2,
    c: V2,
    first: usize,
    last: usize,
) -> f64 {
    let mut sum = 0.0;
    let mut n = 0;
    for e in &p[first..last] {
        let m = piece_arc_deviation(e, a, b, c);
        n += 1;
        sum += m * m;
    }
    sum / f64::from(n)
}

/// Mean squared deviation of the pieces `p[first..last]` from the chord between the starts
/// of `p[first]` and `p[last]`.
fn line_squared_mean_deviation(p: &[ProfileEntity], first: usize, last: usize) -> f64 {
    let (a, b) = (p[first].start(), p[last].start());
    let mut sum = 0.0;
    let mut n = 0;
    for e in &p[first..last] {
        let d0 = dist_point_segment(e.start(), a, b);
        let d1 = dist_point_segment(e.end(), a, b);
        let d = if d0 <= d1 { d1 } else { d0 };
        n += 1;
        sum += d * d;
    }
    sum / f64::from(n)
}

/// Length of the polyline through the starts of `p[first..=last]`.
fn chain_length(p: &[ProfileEntity], first: usize, last: usize) -> f64 {
    let mut d = len(p[first].start(), p[first + 1].start()) + 0.0;
    let mut i = first;
    while i + 1 != last {
        d += len(p[i + 1].start(), p[i + 2].start());
        i += 1;
    }
    d
}

/// A candidate arc through the starts of `p[first..=last]` about `center`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct FittingArc {
    first: usize,
    last: usize,
    center: V2,
    counter_clockwise: bool,
}

/// Range of positions along the bisector of `a b` (in units of `|a b|` from the midpoint,
/// positive to the left of `a b`) of the centres of circles through `a` and `b` that pass
/// within `tol` of `s`; `None` when no such circle exists.
fn bisector_range(a: V2, b: V2, s: V2, tol: f64) -> Option<(f64, f64)> {
    let dy = b[1] - a[1];
    let dx = b[0] - a[0];
    let (sx, sy) = (s[0] - a[0], s[1] - a[1]);
    let l2 = dy * dy + dx * dx;
    let u = (sy * dy + sx * dx) / l2;
    let v = (sx * -dy + sy * dx) / (-dy * -dy + dx * dx);
    let r = tol / l2.sqrt();
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    let (u2, v2, r2) = (u * u, v * v, r * r);
    if r2 + 1e-09 >= u2 + v2 || r2 + 1e-09 >= (0.0 - v) * (0.0 - v) + (1.0 - u) * (1.0 - u) {
        return Some((lo, hi));
    }
    let lo_free = if (0.0..=1.0).contains(&u) && r >= v {
        true
    } else {
        if (0.0 >= u || u >= 1.0) && -r >= v {
            return None;
        }
        false
    };
    if (0.0..=1.0).contains(&u) && -r >= v {
        return None;
    }
    let hi_free = (0.0 >= u || u >= 1.0) && r >= v;
    let r4 = r2 * r2;
    let r2x2 = r2 + r2;
    let r4x2 = r4 + r4;
    let disc = ((((((((((r4 * r2 - r4x2 * u2) + r4x2 * u) - r4x2 * v2) - r4) + (u2 * u2) * r2)
        - (u * u2) * r2x2)
        + (r2x2 * u2) * v2)
        + u2 * r2)
        - (u * r2x2) * v2)
        + (v2 * v2) * r2)
        + v2 * r2;
    if 0.0 >= disc {
        return None;
    }
    let den = (r2 - v2) + (r2 - v2);
    let sq = disc.sqrt();
    let p = ((((v * r2 + sq) - v * u2) + v * u) - v * v2) / den;
    let m = ((((v * r2 - sq) - v * u2) + v * u) - v * v2) / den;
    let big = if m > p { m } else { p };
    let small = if m < p { m } else { p };
    if r.partial_cmp(&v.abs())
        .is_none_or(|o| o == std::cmp::Ordering::Less)
    {
        if !lo_free {
            lo = small;
        }
        if !hi_free {
            hi = big;
        }
    } else {
        if !lo_free {
            lo = big;
        }
        if !hi_free {
            hi = small;
        }
    }
    Some((lo, hi))
}

/// The crossing of the lines `a b` and `c e`, if they are not parallel.
fn line_crossing(a: V2, b: V2, c: V2, e: V2) -> Option<V2> {
    let den = (e[1] - c[1]) * (b[0] - a[0]) - (e[0] - c[0]) * (b[1] - a[1]);
    if den == 0.0 {
        return None;
    }
    let s = ((c[0] - a[0]) * (e[1] - c[1]) - (c[1] - a[1]) * (e[0] - c[0])) / den;
    Some(
        if (a[0] == c[0] && a[1] == c[1]) || (a[0] == e[0] && a[1] == e[1]) {
            a
        } else if (b[0] == c[0] && b[1] == c[1]) || (b[0] == e[0] && b[1] == e[1]) {
            b
        } else {
            [s * (b[0] - a[0]) + a[0], s * (b[1] - a[1]) + a[1]]
        },
    )
}

/// The centre of an arc through the starts of `p[first]` and `p[last]` that passes within
/// `tol` of every start between them, preferring one tangent to the neighbouring pieces;
/// `None` when there is none.
fn fitting_arc_center(
    p: &[ProfileEntity],
    first: usize,
    last: usize,
    reversed: bool,
    tol: f64,
) -> Option<V2> {
    let (pp, qq) = if reversed {
        (p[first].start(), p[last].start())
    } else {
        (p[last].start(), p[first].start())
    };
    if is_improper([pp[0] - qq[0], pp[1] - qq[1]]) {
        return None;
    }
    let mut lo = f64::NEG_INFINITY;
    let mut hi = f64::INFINITY;
    for e in &p[first + 1..last] {
        let (l, h) = bisector_range(pp, qq, e.start(), tol)?;
        lo = if lo > l { lo } else { l };
        hi = if hi < h { hi } else { h };
        if lo > hi {
            return None;
        }
    }
    let lim = tol * 100.0 * tol;
    let d = [pp[1] - qq[1], qq[0] - pp[0]];
    let mid = [(qq[0] + pp[0]) * 0.5, (qq[1] + pp[1]) * 0.5];
    let along =
        |h: V2| ((h[1] - mid[1]) * d[1] + (h[0] - mid[0]) * d[0]) / (d[0] * d[0] + d[1] * d[1]);
    let through = [d[0] + mid[0], d[1] + mid[1]];
    let mut t1 = 0.0;
    let mut f1 = false;
    let prev = &p[if first == 0 { p.len() - 1 } else { first - 1 }];
    if !is_arc(prev) {
        let ps = prev.start();
        let (wx, wy) = (pp[0] - ps[0], pp[1] - ps[1]);
        let r1 = [pp[0] - wy, pp[1] + wx];
        if let Some(h) = line_crossing(mid, through, pp, r1) {
            f1 = wy * wy + wx * wx > lim;
            t1 = along(h);
        }
    }
    let mut t2 = 0.0;
    let mut f2 = false;
    if !is_arc(&p[last]) {
        let le = p[last].end();
        let (wy, wx) = (le[1] - qq[1], le[0] - qq[0]);
        let r2 = [qq[0] - wy, qq[1] + wx];
        if let Some(h) = line_crossing(mid, through, qq, r2) {
            f2 = wy * wy + wx * wx > lim;
            t2 = along(h);
        }
    }
    let both = (t2 + t1) * 0.5;
    let t = if f1 && f2 && both >= lo && hi >= both {
        both
    } else if f1 && t1 >= lo && hi >= t1 {
        t1
    } else if f2 && t2 >= lo && hi >= t2 {
        t2
    } else if lo == f64::NEG_INFINITY {
        if hi == f64::INFINITY { 0.0 } else { hi }
    } else if hi == f64::INFINITY {
        lo
    } else {
        (hi + lo) * 0.5
    };
    Some([d[0] * t + mid[0], d[1] * t + mid[1]])
}

/// True when the candidate is worth replacing its pieces with.
fn arc_is_ok(a: &FittingArc, p: &[ProfileEntity], tol: f64) -> bool {
    let c = a.center;
    let ls = p[a.last].start();
    let r = ((ls[1] - c[1]) * (ls[1] - c[1]) + (ls[0] - c[0]) * (ls[0] - c[0])).sqrt();
    let (pa, pb) = if a.counter_clockwise {
        (p[a.first].start(), p[a.last].start())
    } else {
        (p[a.last].start(), p[a.first].start())
    };
    if a.last as i64 - a.first as i64 <= 2 {
        return false;
    }
    let mut sweep = (pb[1] - c[1]).atan2(pb[0] - c[0]) - (pa[1] - c[1]).atan2(pa[0] - c[0]);
    if sweep < 0.0 {
        sweep += std::f64::consts::TAU;
    }
    if sweep <= 0.17453292519943295 {
        return false;
    }
    if (r * sweep)
        .partial_cmp(&(chain_length(p, a.first, a.last) * 1.1))
        .is_none_or(|o| o == std::cmp::Ordering::Greater)
    {
        return false;
    }
    if r < tol * 5.0 || 100000.0 < r {
        return false;
    }
    arc_contains_chain(p, pa, pb, c, a.first, a.last, tol)
        && arc_squared_mean_deviation(p, pa, pb, c, a.first, a.last)
            < line_squared_mean_deviation(p, a.first, a.last)
}

/// The longest arc starting at `p[start]` that fits the starts before index `end`; with
/// `reversed` it runs counter-clockwise from the last start back to the first.
fn find_largest_fitting_arc(
    p: &[ProfileEntity],
    start: usize,
    end: usize,
    reversed: bool,
    tol: f64,
) -> FittingArc {
    let none = FittingArc {
        first: start,
        last: start,
        center: [0.0, 0.0],
        counter_clockwise: !reversed,
    };
    let mut a = none;
    if !is_arc(&p[start]) {
        loop {
            let k = a.last + 1;
            if k == end {
                break;
            }
            let Some(c) = fitting_arc_center(p, start, k, reversed, tol) else {
                break;
            };
            a.center = c;
            a.last = k;
            if is_arc(&p[k]) {
                break;
            }
        }
    }
    if arc_is_ok(&a, p, tol) { a } else { none }
}

/// Copy `p[from..to]` to `out`, merging runs of arcs about the same centre into one.
fn add_entities(out: &mut Vec<ProfileEntity>, p: &[ProfileEntity], from: usize, to: usize) {
    let mut i = from;
    while i < to {
        let mut e = p[i];
        if is_arc(&e) {
            let ci = center_of(&p[i]);
            let mut j = i;
            while j < to {
                if !is_arc(&p[j]) {
                    break;
                }
                let cj = center_of(&p[j]);
                if !is_improper([ci[0] - cj[0], ci[1] - cj[1]]) {
                    break;
                }
                j += 1;
            }
            j -= 1;
            e = ProfileEntity::Arc {
                start: p[i].start(),
                end: p[j].end(),
                center: ci,
                clockwise: clockwise_of(&p[i]),
            };
            i = j;
        }
        out.push(e);
        i += 1;
    }
}

/// Replace runs of straight pieces that follow a circle within `tol` by arcs, largest first.
pub fn fit_arcs(p: &mut Vec<ProfileEntity>, tol: f64) {
    let n = p.len();
    let mut cand: Vec<FittingArc> = Vec::with_capacity(n);
    for i in 0..n {
        if is_arc(&p[i]) {
            cand.push(FittingArc {
                first: i,
                last: i,
                center: [0.0, 0.0],
                counter_clockwise: true,
            });
        } else {
            let a1 = find_largest_fitting_arc(p, i, n, false, tol);
            let a2 = find_largest_fitting_arc(p, i, n, true, tol);
            cand.push(
                if (a1.last as i64 - a1.first as i64) < (a2.last as i64 - a2.first as i64) {
                    a2
                } else {
                    a1
                },
            );
        }
    }
    let mut chosen: std::collections::BTreeMap<usize, FittingArc> =
        std::collections::BTreeMap::new();
    loop {
        let mut best: Option<usize> = None;
        for (i, a) in cand.iter().enumerate() {
            let l = a.last as i64 - a.first as i64;
            if 0 < l && best.is_none_or(|b| (cand[b].last as i64 - cand[b].first as i64) < l) {
                best = Some(i);
            }
        }
        let Some(b) = best else {
            break;
        };
        let bf = cand[b].first;
        if (cand[b].last as i64 - bf as i64) < 3 {
            break;
        }
        chosen.entry(bf).or_insert(cand[b]);
        for j in 0..cand.len() {
            if j == b {
                continue;
            }
            let (jf, jl) = (cand[j].first, cand[j].last);
            if jf >= jl {
                continue;
            }
            if jf < bf {
                if jl < bf {
                    continue;
                }
                cand[j] = find_largest_fitting_arc(p, j, b, !cand[j].counter_clockwise, tol);
            } else if jf < cand[b].last {
                cand[j].last = jf;
            }
        }
        cand[b].last = cand[b].first;
    }
    let mut out = Vec::with_capacity(n);
    let mut idx = 0;
    for a in chosen.values() {
        add_entities(&mut out, p, idx, a.first);
        out.push(ProfileEntity::Arc {
            start: p[a.first].start(),
            end: p[a.last].start(),
            center: a.center,
            clockwise: !a.counter_clockwise,
        });
        idx = a.last;
    }
    add_entities(&mut out, p, idx, n);
    *p = out;
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(a: V2, b: V2) -> ProfileEntity {
        ProfileEntity::Line { start: a, end: b }
    }

    #[test]
    fn nearly_collinear_corners_merge_into_one_chord() {
        let mut p = vec![
            line([0.0, 0.0], [1.0, 0.0005]),
            line([1.0, 0.0005], [2.0, 0.0]),
            line([2.0, 0.0], [2.0, 1.0]),
            line([2.0, 1.0], [0.0, 0.0]),
        ];
        fit_lines(&mut p, 0.001);
        assert_eq!(
            p,
            vec![
                line([0.0, 0.0], [2.0, 0.0]),
                line([2.0, 0.0], [2.0, 1.0]),
                line([2.0, 1.0], [0.0, 0.0]),
            ]
        );
    }
    #[test]
    fn polygon_of_a_half_circle_becomes_one_arc() {
        let n = 24;
        let pt = |i: usize| {
            let a = std::f64::consts::PI * (i as f64) / (n as f64);
            [10.0 * a.cos(), 10.0 * a.sin()]
        };
        let mut p: Vec<ProfileEntity> = (0..n).map(|i| line(pt(i), pt(i + 1))).collect();
        p.push(line(pt(n), pt(0)));
        fit_arcs(&mut p, 0.05);
        assert_eq!(p.len(), 2, "{p:?}");
        let ProfileEntity::Arc {
            start,
            end,
            center,
            clockwise,
        } = p[0]
        else {
            panic!("{p:?}");
        };
        assert!(!clockwise);
        assert_eq!(start, pt(0));
        assert_eq!(end, pt(n));
        assert!(
            center[0].abs() < 1e-3 && center[1].abs() < 1e-3,
            "{center:?}"
        );
        assert_eq!(p[1], line(pt(n), pt(0)));
    }
}
