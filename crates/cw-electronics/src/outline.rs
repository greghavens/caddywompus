//! Object outlines as the design-rule check and copper pours build them.
//!
//! Round shapes are approximated by polygons whose vertex count follows a fixed
//! tolerance table, and every outline is built from contours with a known
//! orientation. Coordinates are internal units (320000 per millimetre).

use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// The polygon tolerance in internal units for a tolerance code: a code of 0 or
/// more stands for itself; -4 is 1600, -3 and -2 are 16000, any other negative
/// code is 320.
fn tolerance(code: i32) -> f64 {
    match code {
        -4 => 1600.0,
        -3 | -2 => 16000.0,
        c if c < 0 => 320.0,
        _ => 1.0,
    }
}

/// `1 / cos(pi / n) - 1` for `n` in 8..=256: the relative gap a regular `n`-gon
/// circumscribing a circle leaves at its corners.
fn gap(n: i32) -> f64 {
    1.0 / (PI / f64::from(n)).cos() - 1.0
}

/// The number of vertices a full circle of `radius` gets: the fewest from 8 to
/// 256 whose corner gap stays within the tolerance.
///
/// A tolerance code of 0 or more replaces the radius by twice the code with a
/// tolerance of 1; a negative code keeps the radius with the tolerance of
/// [`tolerance`]. A radius of 0 or less, or a tolerance coarser than an octagon
/// needs, gives 8. With a sweep angle (radians) the result is instead the number
/// of points an arc of that sweep gets: `floor(n * sweep / 2pi) + 1`.
#[must_use]
pub fn segment_count(radius: f64, code: i32, sweep: Option<f64>) -> i32 {
    let (tol, r) = if code < 0 {
        (tolerance(code), radius)
    } else {
        (1.0, f64::from(code) + f64::from(code))
    };
    let n = if r <= 0.0 || gap(8) < tol / r {
        8
    } else {
        let (mut lo, mut hi) = (8, 256);
        while hi - lo > 1 {
            let mid = (hi + lo) / 2;
            if gap(mid) <= tol / r {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        hi
    };
    match sweep {
        None => n,
        // The original truncates `n * sweep / -2pi` toward zero.
        #[allow(clippy::cast_possible_truncation)]
        Some(a) => 1 - ((f64::from(n) * a) / -TAU) as i32,
    }
}

/// Rounds half away from zero to a whole internal unit; a value outside the 32-bit
/// range (or not a number) gives `i32::MIN`, as the original's conversion does.
#[must_use]
pub fn round(v: f64) -> i32 {
    let r = if v >= 0.0 {
        (v + 0.5).floor()
    } else {
        (v - 0.5).ceil()
    };
    if r.is_nan() || r >= 2_147_483_648.0 || r < -2_147_483_648.0 {
        return i32::MIN;
    }
    #[allow(clippy::cast_possible_truncation)]
    {
        r as i32
    }
}

/// A closed contour: its vertices (the first not repeated at the end) and whether
/// it runs clockwise.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Contour {
    /// The vertices.
    pub points: Vec<(i32, i32)>,
    /// Whether the contour runs clockwise.
    pub clockwise: bool,
}

fn cross_sign(a: (i32, i32), b: (i32, i32), c: (i32, i32)) -> i32 {
    // The differences are taken in 32 bits, as the original does.
    let v = i64::from(c.1.wrapping_sub(b.1)) * i64::from(b.0.wrapping_sub(a.0))
        - i64::from(b.1.wrapping_sub(a.1)) * i64::from(c.0.wrapping_sub(b.0));
    v.signum() as i32
}

impl Contour {
    /// Closes a run of vertices into a contour and finds its orientation.
    ///
    /// The turn at the first vertex of smallest x decides (the first vertex stands
    /// in for itself at the end, so it has a predecessor). Where that turn is
    /// straight, the turning angles along the run are summed instead and a
    /// negative sum means clockwise.
    #[must_use]
    pub fn close(points: Vec<(i32, i32)>) -> Self {
        let n = points.len();
        if n == 0 {
            return Self {
                points,
                clockwise: false,
            };
        }
        let mut ring = points.clone();
        ring.push(points[0]);
        let mut at = 0;
        let mut min = i32::MAX;
        for (i, p) in points.iter().enumerate() {
            if p.0 < min {
                min = p.0;
                at = i;
            }
        }
        let at = if at == 0 { n } else { at };
        let s = cross_sign(ring[at - 1], ring[at], ring[(at + 1) % n]);
        let clockwise = if s == 0 {
            let mut sum = 0.0;
            let mut prev_angle = 0.0;
            for w in ring.windows(2) {
                let a = (f64::from(w[1].1) - f64::from(w[0].1))
                    .atan2(f64::from(w[1].0) - f64::from(w[0].0));
                let mut d = (a - prev_angle) - PI;
                while d < 0.0 {
                    d += TAU;
                }
                if d != 0.0 {
                    sum += d - PI;
                    prev_angle = a;
                }
            }
            sum < 0.0
        } else {
            s == -1
        };
        Self { points, clockwise }
    }
}

/// A circle of `diameter` (at least 4) around `(cx, cy)` as a polygon
/// circumscribing it.
///
/// The vertex count is [`segment_count`] for half the diameter, rounded up to a
/// multiple of `multiple` when that is not 0 and then up to a multiple of 8. The
/// vertex past `start` (radians) by half a step is the last one, the vertices run
/// clockwise, and each quarter is mirrored from the first so the polygon is
/// symmetric.
#[must_use]
pub fn circle(cx: i32, cy: i32, diameter: i32, code: i32, start: f64, multiple: i32) -> Contour {
    let d = diameter.max(4);
    let mut n = segment_count(f64::from(d / 2), code, None);
    if multiple != 0 {
        n = (n - 1) - (n - 1) % multiple + multiple;
    }
    let q = ((n - 1) / 8) * 2 + 2;
    let total = q * 4;
    let step = TAU / f64::from(total);
    let mut a = start + step * 0.5;
    let r = (f64::from(d) * 0.5) / (step * 0.5).cos();
    #[allow(clippy::cast_sign_loss)]
    let mut pts = vec![(0, 0); total as usize];
    #[allow(clippy::cast_sign_loss)]
    let put = |pts: &mut Vec<(i32, i32)>, i: i32, p: (i32, i32)| pts[(i - 1) as usize] = p;
    for k in 0..q {
        let c = round(a.cos() * r);
        let s = round(a.sin() * r);
        a += step;
        put(&mut pts, total - k, (c + cx, s + cy));
        put(&mut pts, total - k - q, (cx - s, c + cy));
        put(&mut pts, total - k - 2 * q, (cx - c, cy - s));
        put(&mut pts, q - k, (s + cx, cy - c));
    }
    Contour::close(pts)
}

/// How a thick line's ends are drawn.
///
/// `0` is a flat-ended box; `3` a single round-ended outline; otherwise bit 2
/// rounds the end at the second point and bit 1 the end at the first point, a
/// clear bit giving a flat end.
pub type Caps = u32;

/// The caps a wire's outline gets ([`Caps`]).
///
/// `cap` is the wire's cap style and `joined_cap` the style it takes where it
/// meets another wire (1 is round). Both round gives a round-ended outline.
/// Otherwise `stored` is the wire's own cap setting; 16 means automatic: then each
/// end is round when the style that applies there is 1 (`joined_cap` at an end
/// that meets another wire of the drawing, `cap` elsewhere), bit 1 for the first
/// point and bit 2 for the second, swapped for an arc of negative curve. Outside a
/// drawing an automatic setting is round-ended when `cap` is 1, flat otherwise.
#[must_use]
pub fn wire_caps(
    cap: i32,
    joined_cap: i32,
    stored: u32,
    ends_joined: Option<(bool, bool)>,
    curve: f64,
) -> Caps {
    if cap == 1 && joined_cap == 1 {
        return 3;
    }
    if stored != 16 {
        return stored;
    }
    let Some((start, end)) = ends_joined else {
        return if cap == 1 { 3 } else { 0 };
    };
    let at = |joined: bool| if joined { joined_cap } else { cap };
    let mut c = u32::from(at(start) == 1) | if at(end) == 1 { 2 } else { 0 };
    if curve < 0.0 {
        c = ((c & 1) * 2) | (c >> 1);
    }
    c
}

/// The outline of a line from `(x1, y1)` to `(x2, y2)` of `width`, grown by
/// `offset` on every side (lengthwise too), with the ends `caps`.
///
/// A line of no length is a circle of `width + 2 * offset` at its point. Round
/// ends are halves of that circle, its start angle across the line; the circle is
/// built with the tolerance code `code` halved (a negative code is kept).
#[must_use]
pub fn thick_line(
    (x1, y1): (i32, i32),
    (x2, y2): (i32, i32),
    width: i32,
    offset: i32,
    caps: Caps,
    code: i32,
) -> Contour {
    let half_code = if code < 0 { code } else { code / 2 };
    let hw = width / 2;
    let dx = x2.wrapping_sub(x1);
    let dy = y2.wrapping_sub(y1);
    let zero = dx == 0 && dy == 0;
    let angle = if zero {
        0.0
    } else {
        f64::from(dy).atan2(f64::from(dx)) + std::f64::consts::FRAC_PI_2
    };
    // The four corner offsets across and along the line.
    let corners = |theta: f64| {
        let (s, c) = (theta.sin(), theta.cos());
        if offset == 0 {
            let a = round(f64::from(hw) * s);
            let d = round(f64::from(hw) * c);
            (a, d, a, d)
        } else {
            let o = f64::from(offset);
            let g = f64::from(offset + hw);
            (
                round(g * s + o * c),
                round(g * c - o * s),
                round(g * s - o * c),
                round(g * c + o * s),
            )
        }
    };
    if !zero && caps == 0 {
        let (a, b, c, d) = corners(angle - std::f64::consts::FRAC_PI_2);
        return Contour::close(vec![
            (x2 - c, d + y2),
            (a + x2, y2 - b),
            (c + x1, y1 - d),
            (x1 - a, b + y1),
        ]);
    }
    let circ = circle(x1, y1, width + offset * 2, half_code, angle, 0);
    if zero {
        return circ;
    }
    let n = circ.points.len();
    let half = n / 2;
    if caps == 3 {
        let mut c = circ;
        for p in &mut c.points[..half] {
            *p = (p.0 + dx, p.1 + dy);
        }
        return c;
    }
    let (a, b, c, d) = corners(angle - std::f64::consts::FRAC_PI_2);
    let mut out = Vec::with_capacity(n);
    if caps & 2 != 0 {
        out.extend(circ.points[..half].iter().map(|p| (p.0 + dx, p.1 + dy)));
    } else {
        out.push((x2 - c, d + y2));
        out.push((a + x2, y2 - b));
    }
    if caps & 1 != 0 {
        out.extend_from_slice(&circ.points[half..]);
    } else {
        out.push((c + x1, y1 - d));
        out.push((x1 - a, b + y1));
    }
    Contour::close(out)
}

/// Truncates toward zero to a whole internal unit; a value outside the 32-bit
/// range (or not a number) gives `i32::MIN`, as the original's conversion does.
#[must_use]
pub fn trunc(v: f64) -> i32 {
    if v.is_nan() || v >= 2_147_483_648.0 || v <= -2_147_483_649.0 {
        return i32::MIN;
    }
    #[allow(clippy::cast_possible_truncation)]
    {
        v as i32
    }
}

/// Appends `q` to a run of vertices as the outline engine does.
///
/// When the last two vertices and `q` lie on one vertical or horizontal line and
/// `q` carries on in the same direction (a zero step counts as its own
/// direction), `q` replaces the last vertex. Otherwise a `q` equal to the last
/// vertex is dropped, and any other `q` is appended.
pub fn push_point(pts: &mut Vec<(i32, i32)>, q: (i32, i32)) {
    let n = pts.len();
    if n >= 2 {
        let last = pts[n - 1];
        let prev = pts[n - 2];
        if last.0 == q.0
            && prev.0 == q.0
            && last.1.wrapping_sub(q.1).signum() == prev.1.wrapping_sub(last.1).signum()
        {
            pts[n - 1] = q;
            return;
        }
        if last.1 == q.1
            && prev.1 == q.1
            && last.0.wrapping_sub(q.0).signum() == prev.0.wrapping_sub(last.0).signum()
        {
            pts[n - 1] = q;
            return;
        }
    }
    if n >= 1 && pts[n - 1] == q {
        return;
    }
    pts.push(q);
}

/// Finishes a run of vertices into a contour: a last vertex equal to the first
/// is dropped, and a run of two vertices or fewer gives no contour.
#[must_use]
pub fn finish(mut pts: Vec<(i32, i32)>) -> Option<Contour> {
    if pts.len() > 1 && pts[pts.len() - 1] == pts[0] {
        pts.pop();
    }
    if pts.len() <= 2 {
        return None;
    }
    Some(Contour::close(pts))
}

/// Appends a round cap of `radius` around `center`: an arc from `start` sweeping
/// `sweep` radians clockwise.
///
/// A negative sweep is turned round (its magnitude, starting `pi - |sweep|`
/// earlier). A half turn takes the first half of the [`circle`] of twice the
/// radius at `start`; any other sweep takes [`segment_count`] steps, its end
/// points included.
pub fn cap(
    pts: &mut Vec<(i32, i32)>,
    (cx, cy): (i32, i32),
    radius: i32,
    mut start: f64,
    code: i32,
    mut sweep: f64,
) {
    if sweep < 0.0 {
        sweep = -sweep;
        start -= PI - sweep;
    }
    #[allow(clippy::float_cmp)]
    if sweep == PI {
        let c = circle(cx, cy, radius.wrapping_mul(2), code, start, 0);
        // The original's count includes the closing vertex.
        let half = c.points.len().div_ceil(2);
        for &p in &c.points[..half] {
            push_point(pts, p);
        }
        return;
    }
    let n = segment_count(f64::from(radius), code, Some(sweep));
    let step = sweep / f64::from(n);
    let r = f64::from(radius);
    let mut a = start;
    for _ in 0..=n {
        let y = round(a.sin() * r).wrapping_add(cy);
        let x = round(a.cos() * r).wrapping_add(cx);
        push_point(pts, (x, y));
        a -= step;
    }
}

/// Appends the flat end of an arc band grown by `offset` along the arc: at the
/// start (`at_start`) the outer then the inner corner, moved back along the arc;
/// at the end the inner then the outer corner, moved on.
///
/// With no inner radius the start gives only its outer corner, and the end gives
/// the point where its edge meets the start's edge (when the two are not
/// parallel and the point is in range) before its outer corner.
#[allow(clippy::too_many_arguments)]
fn flat_end(
    pts: &mut Vec<(i32, i32)>,
    (cx, cy): (f64, f64),
    outer: f64,
    inner: f64,
    start: f64,
    sweep: f64,
    at_start: bool,
    offset: i32,
) {
    let theta = if at_start { start } else { start + sweep };
    let (s, c) = (theta.sin(), theta.cos());
    let o = f64::from(offset);
    let (p, q) = if at_start {
        (
            (round(c * outer + cx + s * o), round(s * outer + cy - o * c)),
            (round(c * inner + cx + s * o), round(s * inner + cy - o * c)),
        )
    } else {
        (
            (round(c * inner + cx - s * o), round(s * inner + cy + o * c)),
            (round(c * outer + cx - s * o), round(s * outer + cy + o * c)),
        )
    };
    if 0.0 < inner || inner.is_nan() {
        push_point(pts, p);
        push_point(pts, q);
        return;
    }
    if at_start {
        push_point(pts, p);
        return;
    }
    let (s0, c0) = (start.sin(), start.cos());
    let ya = round(s0 * inner + cy - c0 * o);
    let xa = round(c0 * inner + cx + s0 * o);
    let yb = round(s0 * outer + cy - c0 * o);
    let xb = round(c0 * outer + cx + s0 * o);
    let dxa = f64::from(xb.wrapping_sub(xa));
    let dya = f64::from(yb.wrapping_sub(ya));
    let dxb = f64::from(q.0.wrapping_sub(p.0));
    let dyb = f64::from(q.1.wrapping_sub(p.1));
    let den = dxa * dyb - dya * dxb;
    if den != 0.0 {
        let t =
            (f64::from(ya.wrapping_sub(p.1)) * dxb - f64::from(xa.wrapping_sub(p.0)) * dyb) / den;
        let x = t * dxa + f64::from(xa);
        let y = t * dya + f64::from(ya);
        let lo = -2_147_483_648.0;
        let hi = 2_147_483_647.0;
        // A coordinate not a number passes, as the original's comparisons let it.
        let inside = |v: f64| {
            v.partial_cmp(&lo) != Some(std::cmp::Ordering::Less)
                && v.partial_cmp(&hi) != Some(std::cmp::Ordering::Greater)
        };
        if inside(x) && inside(y) {
            push_point(pts, (trunc(x), trunc(y)));
        }
    }
    push_point(pts, q);
}

/// A full ring around `(cx, cy)` with inner radii `(rix, riy)` and outer radii
/// `(rox, roy)`, its vertex count [`segment_count`] of the outer x radius.
///
/// As `segments`, with an inner radius, every step is its own four-cornered
/// contour (inner, next inner, next outer, outer). Otherwise one contour runs
/// round the outer ring from the left, back to its first vertex, then round the
/// inner ring and back to the outer ring's first vertex (only the outer ring with
/// no inner radius). The original leaves these contours' orientation as it found
/// it; they run clockwise, and are marked so.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn annulus(
    cx: i32,
    cy: i32,
    rix: i32,
    riy: i32,
    rox: i32,
    roy: i32,
    segments: bool,
    code: i32,
) -> Vec<Contour> {
    let n = segment_count(f64::from(rox), code, None);
    let step = TAU / f64::from(n);
    let at = |a: f64, rx: i32, ry: i32| {
        (
            round(a.cos() * f64::from(rx)).wrapping_add(cx),
            round(a.sin() * f64::from(ry)).wrapping_add(cy),
        )
    };
    if segments && rix > 0 {
        let mut out = Vec::new();
        let mut a = 0.0;
        let mut prev = (at(a, rix, riy), at(a, rox, roy));
        for k in 1..=n {
            a += step;
            if k == n {
                a = 0.0;
            }
            let cur = (at(a, rix, riy), at(a, rox, roy));
            out.push(Contour {
                points: vec![prev.0, cur.0, cur.1, prev.1],
                clockwise: true,
            });
            prev = cur;
        }
        return out;
    }
    let ring = |rx: i32, ry: i32| {
        (0..n).map(move |k| {
            let a = f64::from(k) * step;
            (
                cx.wrapping_sub(round(a.cos() * f64::from(rx))),
                round(a.sin() * f64::from(ry)).wrapping_add(cy),
            )
        })
    };
    let mut points: Vec<(i32, i32)> = ring(rox, roy).collect();
    if rix > 0 {
        points.push(points[0]);
        let first_inner = points.len();
        points.extend(ring(rix, riy));
        points.push(points[first_inner]);
    }
    vec![Contour {
        points,
        clockwise: true,
    }]
}

/// The outline of an arc band: centre `(cx, cy)`, centre-line radius `r`, half
/// width `half_width` grown by `offset` (radially and, at flat ends, along the
/// arc), from `start` sweeping `sweep` radians anticlockwise, with the ends `caps`
/// ([`Caps`]: bit 1 the start, bit 2 the end).
///
/// `code` is the tolerance code of the band's arcs (scaled to each radius when 0
/// or more) and `cap_code` that of its round ends (halved when 0 or more). A
/// half width plus offset below 2 is raised to 2. A sweep of a full turn or more
/// is an [`annulus`]. Without `segments` the band is one contour: the start end,
/// the inner arc, the end, then the outer arc back (its inner vertices on the
/// circumscribing radius, its two end vertices on the outer radius). With no
/// inner radius the round ends are shortened to meet at the centre and a flat
/// end without offset runs through the centre. As `segments` every step of the
/// outer arc is its own contour, and each round end too.
#[must_use]
#[allow(clippy::too_many_arguments, clippy::too_many_lines)]
pub fn arc_band(
    (cx, cy): (f64, f64),
    r: f64,
    half_width: i32,
    offset: i32,
    start: f64,
    sweep: f64,
    segments: bool,
    caps: Caps,
    code: i32,
    cap_code: i32,
) -> Vec<Contour> {
    let cap_code = if cap_code < 0 { cap_code } else { cap_code / 2 };
    let mut hw = half_width;
    if hw.wrapping_add(offset) < 2 {
        hw = 2 - offset;
    }
    let r_cap = hw.wrapping_add(offset);
    let inner_u = (r - f64::from(hw)) - f64::from(offset);
    let outer = (f64::from(hw) + r) + f64::from(offset);
    let inner = if 0.0 > inner_u { 0.0 } else { inner_u };
    if sweep >= TAU {
        let (i, o) = (trunc(inner), trunc(outer));
        return annulus(trunc(cx), trunc(cy), i, i, o, o, segments, -1);
    }
    let (n_out, n_in) = if sweep > 0.0 {
        let (ci, co) = if code >= 0 {
            (
                trunc(inner / r * f64::from(code)),
                trunc(outer / r * f64::from(code)),
            )
        } else {
            (code, code)
        };
        (
            segment_count(outer, co, Some(sweep)),
            segment_count(inner, ci, Some(sweep)),
        )
    } else {
        (1, 1)
    };
    let step = sweep / f64::from(n_out);
    let circ = outer / (step * 0.5).cos();
    let centre_point = |a: f64| (round(a.cos() * r + cx), round(a.sin() * r + cy));
    let at = |a: f64, rad: f64| (round(a.cos() * rad + cx), round(a.sin() * rad + cy));
    let last = n_out + 1;
    if segments {
        return arc_segments(
            (cx, cy),
            r,
            r_cap,
            inner_u,
            outer,
            circ,
            start,
            sweep,
            step,
            last,
            caps,
            cap_code,
        );
    }
    let cap_sweep = if 0.0 < inner || inner.is_nan() {
        PI
    } else {
        let h = (PI - sweep * 0.5).sin() * (r + r) * 0.5;
        let mut a = if r > h { (h / r).acos() } else { 0.0 };
        let rc = f64::from(r_cap);
        let b = if rc > h { (h / rc).acos() } else { 0.0 };
        if PI > sweep {
            a = -a;
        }
        PI - (b + a)
    };
    let inner_positive = 0.0 < inner || inner.is_nan();
    let mut pts = Vec::new();
    let mut merged = None;
    if caps & 1 != 0 {
        cap(
            &mut pts,
            centre_point(start),
            r_cap,
            start,
            cap_code,
            cap_sweep,
        );
        if !inner_positive && pts.len() == 4 {
            merged = Some(pts[3]);
            pts.truncate(3);
        }
    } else if offset != 0 {
        flat_end(&mut pts, (cx, cy), outer, inner, start, sweep, true, offset);
    }
    if inner_positive {
        let in_step = sweep / f64::from(n_in);
        let mut a = start;
        for _ in 0..=n_in {
            push_point(&mut pts, at(a, inner));
            a += in_step;
        }
    }
    let end = start + sweep;
    if caps & 2 != 0 {
        cap(
            &mut pts,
            centre_point(end),
            r_cap,
            end + PI,
            cap_code,
            -cap_sweep,
        );
        if let Some(m) = merged
            && pts.len() > 3
        {
            pts[3] = (
                pts[3].0.wrapping_add(m.0) / 2,
                pts[3].1.wrapping_add(m.1) / 2,
            );
        }
    } else if offset != 0 {
        flat_end(
            &mut pts,
            (cx, cy),
            outer,
            inner,
            start,
            sweep,
            false,
            offset,
        );
    } else if !inner_positive {
        push_point(&mut pts, (trunc(cx), trunc(cy)));
    }
    push_point(&mut pts, at(end, outer));
    let mut a = end - step * 0.5;
    for _ in 1..=n_out {
        push_point(&mut pts, at(a, circ));
        a -= step;
    }
    push_point(&mut pts, at(start, outer));
    finish(pts).into_iter().collect()
}

/// [`arc_band`] as `segments`: the outer arc's steps from the end back to the
/// start, each joined to the inner arc (or the centre) as its own contour, then
/// each round end as a contour of its own closed by a point just behind the end's
/// centre-line point.
#[allow(clippy::too_many_arguments)]
fn arc_segments(
    (cx, cy): (f64, f64),
    r: f64,
    r_cap: i32,
    inner_u: f64,
    outer: f64,
    circ: f64,
    start: f64,
    sweep: f64,
    step: f64,
    last: i32,
    caps: Caps,
    cap_code: i32,
) -> Vec<Contour> {
    let mut out = Vec::new();
    let reflect = |b: &[(i32, i32)], s: f64, c: f64| {
        let mid = b[b.len() / 2];
        let yc = s * r + cy;
        let xc = c * r + cx;
        (
            round(xc - (f64::from(mid.0) - xc) * 0.125),
            round(yc - (f64::from(mid.1) - yc) * 0.125),
        )
    };
    let end = start + sweep;
    let mut a = end;
    let mut rad = outer;
    let mut p_in = (0, 0);
    let mut cur: Vec<(i32, i32)> = Vec::new();
    let mut k = 0;
    loop {
        let (s, c) = (a.sin(), a.cos());
        let p_out = (round(c * rad + cx), round(s * rad + cy));
        if k == 0 {
            p_in = (round(c * inner_u + cx), round(s * inner_u + cy));
            if caps & 2 != 0 {
                let mut b = Vec::new();
                let centre = (round(c * r + cx), round(s * r + cy));
                cap(&mut b, centre, r_cap, end + PI, cap_code, PI);
                push_point(&mut b, p_out);
                let m = reflect(&b, s, c);
                push_point(&mut b, m);
                push_point(&mut b, p_in);
                out.extend(finish(b));
            }
            if !(0.0 < inner_u || inner_u.is_nan()) {
                p_in = (trunc(cx), trunc(cy));
            }
            cur = vec![p_in];
        }
        push_point(&mut cur, p_out);
        if 0.0 < inner_u || k == last {
            p_in = (round(c * inner_u + cx), round(s * inner_u + cy));
        }
        if 0.0 < inner_u {
            push_point(&mut cur, p_in);
        }
        out.extend(finish(std::mem::take(&mut cur)));
        if k == last {
            if caps & 1 != 0 {
                let mut b = Vec::new();
                let centre = (round(c * r + cx), round(s * r + cy));
                cap(&mut b, centre, r_cap, start, cap_code, PI);
                push_point(&mut b, p_in);
                let m = reflect(&b, s, c);
                push_point(&mut b, m);
                push_point(&mut b, p_out);
                out.extend(finish(b));
            }
            return out;
        }
        cur = vec![p_in];
        if p_in != p_out {
            cur.push(p_out);
        }
        k += 1;
        if k == 1 || k == last {
            a -= step * 0.5;
            rad = if k == 1 { circ } else { outer };
        } else {
            a -= step;
        }
    }
}

/// A wire's end styles: the style of an end that meets no other wire, the style
/// of an end that does, and the cap setting (16 for automatic; otherwise the
/// [`Caps`] bits themselves). 1 is round. A new wire has 1, 1 and 16.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct CapStyles {
    /// The style of an end meeting no other wire.
    pub end_cap: i32,
    /// The style of an end meeting another wire.
    pub join: i32,
    /// The cap setting.
    pub setting: u32,
}

impl Default for CapStyles {
    fn default() -> Self {
        Self {
            end_cap: 1,
            join: 1,
            setting: 16,
        }
    }
}

/// A wire as its outline needs it: its ends, width, curve in millionths of a
/// degree (positive anticlockwise) and end styles.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WireShape {
    /// First end.
    pub start: (i32, i32),
    /// Second end.
    pub end: (i32, i32),
    /// Width.
    pub width: i32,
    /// Curve, millionths of a degree.
    pub curve: i32,
    /// End styles.
    pub styles: CapStyles,
}

/// A piece of an outline: a polygon contour, or a round-ended line kept exact
/// (its ends and full width).
#[derive(Clone, Debug, PartialEq)]
pub enum Piece {
    /// A polygon contour.
    Contour(Contour),
    /// A disc kept exact: its centre and radius.
    Disc {
        /// Centre.
        centre: (i32, i32),
        /// Radius (half the diameter, toward zero).
        radius: i32,
    },
    /// A line with round ends, kept as its two ends and width.
    Stadium {
        /// First end.
        start: (i32, i32),
        /// Second end.
        end: (i32, i32),
        /// Full width.
        width: i32,
    },
}

/// The angle of `(x, y)` in `[0, 2pi)` as the original measures it: from the
/// arctangent of `y / x`, with the axes taken exactly.
#[must_use]
pub fn polar_angle(x: f64, y: f64) -> f64 {
    if x != 0.0 {
        if 0.0 < x && 0.0 <= y {
            return (y / x).atan();
        }
        let a = (y / x).atan();
        return if 0.0 <= x { a + TAU } else { a + PI };
    }
    if 0.0 < y {
        FRAC_PI_2
    } else if 0.0 <= y {
        0.0
    } else {
        4.712_388_980_384_69
    }
}

/// The centre of a curved wire, from its chord and curve.
#[must_use]
pub fn arc_centre(w: &WireShape) -> (f64, f64) {
    let ((x1, y1), (x2, y2)) = (w.start, w.end);
    let dx = f64::from(x2.wrapping_sub(x1));
    let dy = f64::from(y2.wrapping_sub(y1));
    let d = (dx * dx + dy * dy).sqrt();
    let mut half = f64::from(w.curve) * 1.745_329_251_994_329_5e-8 * 0.5;
    let mut nx = f64::from(y1.wrapping_sub(y2)) / d;
    let mut ny = dx / d;
    if half < 0.0 {
        half = -half;
        nx = -nx;
        ny = -ny;
    }
    let hd = d * 0.5;
    let r = hd / half.sin();
    let mut h = (r * r - hd * hd).sqrt();
    if FRAC_PI_2 < half {
        h = -h;
    }
    (
        f64::from(x2.wrapping_add(x1)) * 0.5 + h * nx,
        f64::from(y2.wrapping_add(y1)) * 0.5 + h * ny,
    )
}

/// The outline of a wire grown by `offset`, with the ends `caps` ([`wire_caps`]).
///
/// `flags` bit 1 keeps a straight wire whose end and join styles are both round
/// as an exact [`Piece::Stadium`]; bit 4 coarsens the round parts' tolerance (to
/// code -4 with bit 8, -2 without; -1 otherwise). A straight wire is a
/// [`thick_line`] of its width, raised so the grown width is at least 2. A curved
/// wire, unless its centre falls on one of its ends, is a segmented
/// [`arc_band`] from the angle of its first end (of its second for a clockwise
/// curve) round to the other.
#[must_use]
pub fn wire_outline(w: &WireShape, offset: i32, flags: u32, caps: Caps) -> Vec<Piece> {
    let code = flag_code(flags);
    if w.curve != 0 {
        let (cx, cy) = arc_centre(w);
        let centre = (trunc(cx), trunc(cy));
        if centre != w.end && centre != w.start {
            let ((x1, y1), (x2, y2)) = (w.start, w.end);
            let r = ((cy - f64::from(y1)) * (cy - f64::from(y1))
                + (cx - f64::from(x1)) * (cx - f64::from(x1)))
            .sqrt();
            let mut a = polar_angle(f64::from(x1) - cx, f64::from(y1) - cy);
            let mut b = polar_angle(f64::from(x2) - cx, f64::from(y2) - cy);
            if w.curve < 0 {
                std::mem::swap(&mut a, &mut b);
            }
            if a >= b {
                b += TAU;
            }
            let (seg, code) = if flags & ARC_BY_COUNT != 0 {
                (false, -2)
            } else {
                (true, code)
            };
            return arc_band(
                (cx, cy),
                r,
                w.width / 2,
                offset,
                a,
                b - a,
                seg,
                caps,
                code,
                code,
            )
            .into_iter()
            .map(Piece::Contour)
            .collect();
        }
    }
    if flags & 1 != 0 && w.styles.end_cap == 1 && w.styles.join == 1 {
        return vec![Piece::Stadium {
            start: w.start,
            end: w.end,
            width: w.width.wrapping_add(offset.wrapping_mul(2)),
        }];
    }
    let grown = w.width.wrapping_add(offset.wrapping_mul(2)).max(2);
    vec![Piece::Contour(thick_line(
        w.start,
        w.end,
        grown.wrapping_sub(offset.wrapping_mul(2)),
        offset,
        caps,
        code,
    ))]
}

/// `(sqrt 2 - 1) / 2`: the half side of a regular octagon across `1`.
fn octagon_factor() -> f64 {
    (2.0_f64.sqrt() - 1.0) * 0.5
}

/// A placement transform as the outline engine applies it: a rotation in
/// 4096ths of a turn (its angle taken to the nearest tenth of a degree), a mirror
/// in x about the origin, a translation to `origin`, and a `pivot` the point is
/// taken relative to first when `pivoted`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    /// Bits 0..12 the rotation, bit 12 the mirror.
    pub flags: u16,
    /// Whether the point is taken relative to the pivot.
    pub pivoted: bool,
    /// Where the point lands.
    pub origin: (i32, i32),
    /// The pivot.
    pub pivot: (i32, i32),
    sin: f64,
    cos: f64,
}

impl Transform {
    /// A transform of `flags` to `origin`, relative to `pivot` when given.
    #[must_use]
    pub fn new(flags: u16, origin: (i32, i32), pivot: Option<(i32, i32)>) -> Self {
        let (sin, cos) = if flags & 0x3ff == 0 {
            (0.0, 0.0)
        } else {
            let r = (Self::degrees(flags) * PI) / 180.0;
            (r.sin(), r.cos())
        };
        Self {
            flags,
            pivoted: pivot.is_some(),
            origin,
            pivot: pivot.unwrap_or((0, 0)),
            sin,
            cos,
        }
    }

    /// The identity.
    #[must_use]
    pub fn identity() -> Self {
        Self::new(0, (0, 0), None)
    }

    /// The rotation of `flags` in degrees, to the nearest tenth.
    #[must_use]
    pub fn degrees(flags: u16) -> f64 {
        f64::from(trunc(
            f64::from(flags & 0xfff) * 0.000_244_140_625 * 360.0 * 10.0 + 0.5,
        )) * 0.1
    }

    /// The rotation alone a mirrored rotation amounts to for a shape symmetric
    /// about its centre: `-a + 180` degrees when mirrored, `a` otherwise.
    #[must_use]
    pub fn unmirrored(flags: u16) -> u16 {
        let a = flags & 0xfff;
        if flags & 0x1000 != 0 {
            0xf800_u16.wrapping_sub(a) & 0xfff
        } else {
            a
        }
    }

    /// Applies the transform to `(x, y)`. Quarter turns are exact (and do not add
    /// the pivot back); other angles truncate toward zero; the mirror reflects about
    /// the origin's x last.
    #[must_use]
    pub fn apply(&self, (x, y): (i32, i32)) -> (i32, i32) {
        let (mut x, mut y) = (x, y);
        if self.pivoted {
            x = x.wrapping_sub(self.pivot.0);
            y = y.wrapping_sub(self.pivot.1);
        }
        let (ox, oy) = self.origin;
        let mut out = if self.flags & 0x3ff == 0 {
            match self.flags & 0xfff {
                0 => (ox.wrapping_add(x), oy.wrapping_add(y)),
                0x400 => (ox.wrapping_sub(y), oy.wrapping_add(x)),
                0x800 => (ox.wrapping_sub(x), oy.wrapping_sub(y)),
                0xc00 => (ox.wrapping_add(y), oy.wrapping_sub(x)),
                _ => (0, 0),
            }
        } else {
            let (fx, fy) = (f64::from(x), f64::from(y));
            match self.pivoted.then_some(self.pivot) {
                None => (
                    trunc(fx * self.cos + f64::from(ox) - fy * self.sin),
                    trunc(fx * self.sin + f64::from(oy) + fy * self.cos),
                ),
                Some((px, py)) => (
                    trunc(fx * self.cos + f64::from(px) - fy * self.sin)
                        .wrapping_sub(px)
                        .wrapping_add(ox),
                    trunc(fx * self.sin + f64::from(py) + fy * self.cos)
                        .wrapping_add(oy)
                        .wrapping_sub(py),
                ),
            }
        };
        if self.flags & 0x1000 != 0 {
            out.0 = ox.wrapping_mul(2).wrapping_sub(out.0);
        }
        out
    }

    fn rotation_only(&self) -> Self {
        Self::new(Self::unmirrored(self.flags), (0, 0), None)
    }
}

/// A rectangle `w` by `h` around `(cx, cy)`, turned by `t` (a rotation about the
/// centre: its origin is not added), its corners rounded by `roundness` percent of
/// the shorter side and the whole grown by `offset`.
///
/// The rounding moves into the offset (and out of each side, twice). With no
/// offset left the rectangle is its four corners; otherwise each quarter of the
/// [`circle`] of twice the offset, started at the rotation, moves out to its
/// corner.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn rect_shape(
    (cx, cy): (i32, i32),
    mut w: i32,
    mut h: i32,
    mut offset: i32,
    roundness: u8,
    t: &Transform,
    code: i32,
) -> Contour {
    if roundness != 0 {
        #[allow(clippy::cast_possible_wrap, clippy::cast_sign_loss)]
        let k = ((w.min(h) as u32).wrapping_mul(u32::from(roundness)) as i32) / 200;
        offset = offset.wrapping_add(k);
        h = h.wrapping_sub(k.wrapping_mul(2));
        w = w.wrapping_sub(k.wrapping_mul(2));
    }
    let t = if t.flags & 0x1000 != 0 {
        t.rotation_only()
    } else {
        *t
    };
    let (hx, hy) = (w / 2, h / 2);
    if offset < 1 {
        let a = t.apply((hx, hy));
        let b = t.apply((-hx, hy));
        return Contour::close(vec![
            (cx.wrapping_sub(b.0), cy.wrapping_sub(b.1)),
            (cx.wrapping_sub(a.0), cy.wrapping_sub(a.1)),
            (cx.wrapping_add(b.0), cy.wrapping_add(b.1)),
            (cx.wrapping_add(a.0), cy.wrapping_add(a.1)),
        ]);
    }
    let mut corners = [(hx, -hy), (-hx, -hy), (-hx, hy), (hx, hy)];
    if t.flags != 0 || t.origin != t.pivot {
        corners = corners.map(|c| t.apply(c));
    }
    let start = (Transform::degrees(t.flags) * PI) / 180.0;
    let mut c = circle(cx, cy, offset.wrapping_mul(2), code, start, 0);
    let q = (c.points.len() + 1) / 4;
    for (i, p) in c.points.iter_mut().enumerate() {
        let k = corners[(i / q) & 3];
        *p = (p.0.wrapping_add(k.0), p.1.wrapping_add(k.1));
    }
    c
}

/// The vertices of a regular octagon across `d` around `(cx, cy)`, turned by `t`.
fn regular_octagon((cx, cy): (i32, i32), d: i32, t: &Transform) -> [(i32, i32); 8] {
    let e = trunc(f64::from(d) * octagon_factor());
    let a = t.apply((d / 2, e));
    let b = t.apply((e, d / 2));
    [
        (cx.wrapping_add(b.1), cy.wrapping_sub(b.0)),
        (cx.wrapping_add(a.1), cy.wrapping_sub(a.0)),
        (cx.wrapping_sub(b.0), cy.wrapping_sub(b.1)),
        (cx.wrapping_sub(a.0), cy.wrapping_sub(a.1)),
        (cx.wrapping_sub(b.1), cy.wrapping_add(b.0)),
        (cx.wrapping_sub(a.1), cy.wrapping_add(a.0)),
        (cx.wrapping_add(b.0), cy.wrapping_add(b.1)),
        (cx.wrapping_add(a.0), cy.wrapping_add(a.1)),
    ]
}

/// The signs the elongation moves each octagon vertex by: the four on the
/// positive side outwards, the other four back.
const OCTAGON_SIDES: [i32; 8] = [1, 1, -1, -1, -1, -1, 1, 1];

/// An octagon across `d` around `(cx, cy)` turned by `t`, stretched by `elong`
/// along its rotation (its centre moved by half that when `shift`), and grown by
/// `offset`.
///
/// With an offset and a coarse tolerance (`code` below 0) the corners are rounded:
/// each eighth of the [`circle`] of twice the offset (a multiple of 8 vertices,
/// started at the rotation) moves out to its octagon vertex. Otherwise the offset
/// widens the octagon; an unstretched one at a quarter turn is laid out exactly.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn octagon_shape(
    (cx, cy): (i32, i32),
    d: i32,
    offset: i32,
    t: &Transform,
    code: i32,
    elong: i32,
    shift: bool,
) -> Contour {
    let shifted = |cx: i32, cy: i32, r: &Transform| {
        let e = r.apply((elong / 2, 0));
        if shift {
            ((cx.wrapping_add(e.0), cy.wrapping_add(e.1)), e)
        } else {
            ((cx, cy), e)
        }
    };
    let stretch = |pts: &mut [(i32, i32); 8], e: (i32, i32)| {
        for (p, s) in pts.iter_mut().zip(OCTAGON_SIDES) {
            *p = (
                p.0.wrapping_add(s.wrapping_mul(e.0)),
                p.1.wrapping_add(s.wrapping_mul(e.1)),
            );
        }
    };
    if offset != 0 && code < 0 {
        let r = t.rotation_only();
        let (centre, e) = if elong != 0 {
            shifted(cx, cy, &r)
        } else {
            ((cx, cy), (0, 0))
        };
        let mut oct = regular_octagon(centre, d, &r);
        if elong != 0 {
            stretch(&mut oct, e);
        }
        let start = (Transform::degrees(r.flags) * PI) / 180.0;
        let mut c = circle(0, 0, offset.wrapping_mul(2), code, start, 8);
        let n = c.points.len();
        let per = n / 8;
        for (i, p) in c.points.iter_mut().enumerate() {
            let k = oct[(i / per).min(7)];
            *p = (p.0.wrapping_add(k.0), p.1.wrapping_add(k.1));
        }
        return c;
    }
    let d = offset.wrapping_mul(2).wrapping_add(d);
    if elong == 0 && t.flags & 0x3ff == 0 {
        let h = d / 2;
        let e = trunc(f64::from(d) * octagon_factor());
        return Contour::close(vec![
            (h.wrapping_add(cx), cy.wrapping_sub(e)),
            (e.wrapping_add(cx), cy.wrapping_sub(h)),
            (cx.wrapping_sub(e), cy.wrapping_sub(h)),
            (cx.wrapping_sub(h), cy.wrapping_sub(e)),
            (cx.wrapping_sub(h), e.wrapping_add(cy)),
            (cx.wrapping_sub(e), h.wrapping_add(cy)),
            (e.wrapping_add(cx), h.wrapping_add(cy)),
            (h.wrapping_add(cx), e.wrapping_add(cy)),
        ]);
    }
    let r = t.rotation_only();
    if elong == 0 {
        return Contour::close(regular_octagon((cx, cy), d, &r).to_vec());
    }
    let (centre, e) = shifted(cx, cy, &r);
    let mut oct = regular_octagon(centre, d, &r);
    stretch(&mut oct, e);
    Contour::close(oct.to_vec())
}

/// The layer a contact's outline is taken on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactLayer {
    /// The drill layer: the hole itself.
    Drill,
    /// A solder-stop layer: `Some` mask growth (per side) when the contact has a
    /// mask opening there, `None` when it has none (no outline).
    Stop(Option<i32>),
    /// A copper (or any other) layer.
    Copper,
}

/// A [`wire_outline`] flag for the CAM drawing: a curved wire's arc is stepped by
/// count at the coarse tolerance rather than in segment mode. This matches every
/// curved wire in the reference CAM drawings recorded so far; the processor's own
/// call has not been traced.
pub const ARC_BY_COUNT: u32 = 0x100;

/// The tolerance code the outline flags ask for: bit 4 coarse (bit 8 coarser).
#[must_use]
pub fn flag_code(flags: u32) -> i32 {
    if flags & 4 == 0 {
        -1
    } else if flags & 8 != 0 {
        -4
    } else {
        -2
    }
}

/// The outline of a via at `at` on `layer`, grown by `offset`.
///
/// On the drill layer it is the circle of the drill. Elsewhere `diameter` is its
/// diameter on that layer (the annular-ring sizing's result), widened on a stop
/// layer by the mask on each side, and `shape` its shape there (0 square, 1
/// round, 2 octagon; inner layers are always round). A round via with `flags`
/// bit 1 is kept as an exact [`Piece::Disc`]. An octagon is widened by the offset
/// rather than rounded. Any other shape, or a stop layer with no opening, has no
/// outline.
#[must_use]
pub fn via_outline(
    at: (i32, i32),
    drill: i32,
    layer: ContactLayer,
    diameter: i32,
    shape: u32,
    offset: i32,
    flags: u32,
) -> Vec<Piece> {
    let code = flag_code(flags);
    let d = match layer {
        ContactLayer::Drill => {
            let c = circle(
                at.0,
                at.1,
                drill.wrapping_add(offset.wrapping_mul(2)),
                code,
                0.0,
                0,
            );
            return vec![Piece::Contour(c)];
        }
        ContactLayer::Stop(None) => return Vec::new(),
        ContactLayer::Stop(Some(m)) => diameter.wrapping_add(m.wrapping_mul(2)),
        ContactLayer::Copper => diameter,
    };
    let id = Transform::identity();
    match shape {
        0 => vec![Piece::Contour(rect_shape(at, d, d, offset, 0, &id, code))],
        1 => {
            let grown = d.wrapping_add(offset.wrapping_mul(2));
            if flags & 1 != 0 {
                vec![Piece::Disc {
                    centre: at,
                    radius: grown / 2,
                }]
            } else {
                vec![Piece::Contour(circle(at.0, at.1, grown, code, 0.0, 0))]
            }
        }
        2 => vec![Piece::Contour(octagon_shape(
            at, d, offset, &id, 0, 0, true,
        ))],
        _ => Vec::new(),
    }
}

/// The pad shapes a document's design rules set per layer: `-1` keeps the
/// library's shape. `long` and `offset` are the elongation of long and offset pads
/// in percent of their diameter.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PadShapeRules {
    /// The shape on the top copper layer and `tStop`.
    pub top: i32,
    /// The shape on the bottom copper layer and `bStop`.
    pub bottom: i32,
    /// The shape of first pads on the outer layers.
    pub first: i32,
    /// The elongation of long pads.
    pub long: u8,
    /// The elongation of offset pads.
    pub offset: u8,
}

impl Default for PadShapeRules {
    fn default() -> Self {
        Self {
            top: -1,
            bottom: -1,
            first: -1,
            long: 100,
            offset: 100,
        }
    }
}

/// The `Pads` layer, on which a pad has its own shape and diameter.
pub const PADS_LAYER: i32 = 17;

/// The shape of a pad of `own` shape on `layer`. In a library, on the `Pads` layer
/// and for slots the pad's own shape. Otherwise the top copper layer and `tStop`
/// (29) take the rules' top shape, the bottom copper layer and `bStop` (30) the
/// bottom shape, and inner layers are round; on the outer layers a first pad takes
/// the first shape when the rules set one, and a shape left at `-1` keeps the own.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn pad_layer_shape(
    rules: &PadShapeRules,
    library: bool,
    top: i32,
    bottom: i32,
    layer: i32,
    own: i32,
    first: bool,
) -> i32 {
    if layer == PADS_LAYER || own == 5 || library {
        return own;
    }
    let side = if layer == top || layer == 29 {
        rules.top
    } else if layer == bottom || layer == 30 {
        rules.bottom
    } else {
        return 1;
    };
    let s = if first && rules.first != -1 {
        rules.first
    } else {
        side
    };
    if s == -1 { own } else { s }
}

/// The elongation a pad of `shape` and diameter `d` has: long (3) and offset (4)
/// pads by the rules' percentage, truncated; other shapes none.
#[must_use]
pub fn pad_elongation(rules: &PadShapeRules, shape: i32, d: i32) -> i32 {
    let pct = match shape {
        3 => rules.long,
        4 => rules.offset,
        _ => return 0,
    };
    if pct == 0 {
        return 0;
    }
    #[allow(clippy::cast_possible_wrap, clippy::cast_sign_loss)]
    let v = (u32::from(pct).wrapping_mul(d as u32) as i32) / 100;
    v
}

/// A pad, for its outline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PadGeometry {
    /// The centre.
    pub at: (i32, i32),
    /// The drill.
    pub drill: i32,
    /// The pad's own shape.
    pub shape: i32,
    /// The slot length (slot pads).
    pub slot_length: i32,
    /// The placed rotation and mirror ([`Transform`] flags).
    pub flags: u16,
}

/// The outline of a pad on `layer`, grown by `offset`.
///
/// On the drill layer it is the circle of the drill (at the finest tolerance,
/// whatever `flags` ask). Elsewhere `diameter` is its diameter on that layer and
/// `shape` its shape there ([`pad_layer_shape`]); a stop layer widens the diameter
/// by the mask on each side, or has no outline without an opening.
///
/// * Square: a square of the diameter, turned by the pad, grown by the offset.
/// * Round: a circle of the grown diameter, or with `flags` bit 1 an exact disc.
/// * Octagon: turned by the pad, widened by the offset.
/// * Long, offset and slot: a round-ended line as wide as the grown diameter (at
///   least 2), as long as the elongation (a slot's is its length less its drill),
///   turned by the pad's rotation (not its mirror); an offset pad's line starts at
///   the centre, the others are centred on it. With no elongation it is a circle.
///
/// The elongation of long and offset pads is taken from `elong_base`, the pad's
/// diameter on that layer before any stop mask.
#[must_use]
#[allow(clippy::too_many_arguments)]
pub fn pad_outline(
    pad: &PadGeometry,
    rules: &PadShapeRules,
    layer: ContactLayer,
    diameter: i32,
    shape: i32,
    offset: i32,
    flags: u32,
) -> Vec<Piece> {
    let at = pad.at;
    let base = diameter;
    let d = match layer {
        ContactLayer::Drill => {
            let c = circle(
                at.0,
                at.1,
                pad.drill.wrapping_add(offset.wrapping_mul(2)),
                -1,
                0.0,
                0,
            );
            return vec![Piece::Contour(c)];
        }
        ContactLayer::Stop(None) => return Vec::new(),
        ContactLayer::Stop(Some(m)) => diameter.wrapping_add(m.wrapping_mul(2)),
        ContactLayer::Copper => diameter,
    };
    let code = flag_code(flags);
    match shape {
        0 => {
            let t = Transform::new(pad.flags, (0, 0), None);
            vec![Piece::Contour(rect_shape(at, d, d, offset, 0, &t, code))]
        }
        1 => {
            let grown = d.wrapping_add(offset.wrapping_mul(2));
            if flags & 1 != 0 {
                vec![Piece::Disc {
                    centre: at,
                    radius: grown / 2,
                }]
            } else {
                vec![Piece::Contour(circle(at.0, at.1, grown, code, 0.0, 0))]
            }
        }
        2 => {
            let t = Transform::new(pad.flags, (0, 0), None);
            vec![Piece::Contour(octagon_shape(at, d, offset, &t, 0, 0, true))]
        }
        3..=5 => {
            let w = d.wrapping_add(offset.wrapping_mul(2)).max(2);
            let mut e = pad_elongation(rules, shape, base);
            if pad.shape == 5 {
                e = pad.slot_length.wrapping_sub(pad.drill);
            }
            let (mut x, mut y) = at;
            let (mut ex, mut ey) = (0, 0);
            if e != 0 {
                let t = Transform::new(Transform::unmirrored(pad.flags), (0, 0), None);
                (ex, ey) = t.apply((e / 2, 0));
                if shape != 4 {
                    x = x.wrapping_sub(ex);
                    y = y.wrapping_sub(ey);
                }
            }
            let end = (
                x.wrapping_add(ex.wrapping_mul(2)),
                y.wrapping_add(ey.wrapping_mul(2)),
            );
            vec![Piece::Contour(thick_line((x, y), end, w, 0, 3, code))]
        }
        _ => Vec::new(),
    }
}

/// The SMD roundness a document's design rules ask for: a fraction of the shorter
/// side, clamped to a minimum and maximum radius.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct SmdRoundness {
    /// The radius as a fraction of the shorter side.
    pub fraction: f64,
    /// The smallest radius.
    pub minimum: i32,
    /// The largest radius.
    pub maximum: i32,
}

/// The roundness (percent) an SMD of `dx` by `dy` and own roundness `own` has on a
/// board: in a library, or when it is fully round, its own; otherwise the rules'
/// radius (the shorter side times half the fraction, truncated, raised to the
/// minimum, then lowered to the maximum) as a percentage of the shorter side,
/// rounded and at most 100, but never below the own roundness.
#[must_use]
pub fn smd_roundness(rules: &SmdRoundness, library: bool, dx: i32, dy: i32, own: u8) -> u8 {
    if library || own == 100 {
        return own;
    }
    let m = dx.min(dy);
    let r = trunc(f64::from(m) * rules.fraction * 0.5)
        .max(rules.minimum)
        .min(rules.maximum);
    if m == 0 {
        return own;
    }
    let pct = round(f64::from(r) * 200.0 / f64::from(m)).min(100);
    if pct < i32::from(own) {
        own
    } else {
        #[allow(clippy::cast_sign_loss, clippy::cast_possible_truncation)]
        let b = pct as u8;
        b
    }
}

/// The roundness an SMD keeps once its shorter side `m` grows by `mask` on each
/// side: the same corner radius as a percentage of the grown side, rounded and at
/// most 100. Nothing is left round when the side is gone or the mask shrinks it
/// away, or when it was not round.
#[must_use]
pub fn stop_roundness(m: i32, roundness: u8, mask: i32) -> u8 {
    if m <= 0 || mask.wrapping_mul(-2) >= m || roundness == 0 {
        return 0;
    }
    if mask == 0 {
        return roundness;
    }
    if roundness > 99 {
        return 100;
    }
    let grown = f64::from(roundness) / 100.0 * f64::from(m) + f64::from(mask.wrapping_mul(2));
    if grown <= 0.0 {
        return 0;
    }
    let den = f64::from(mask.wrapping_mul(2).wrapping_add(m));
    if den <= 0.0 {
        return 0;
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let b = (grown / den * 100.0).round() as i64 as u8;
    b.min(100)
}

/// An SMD, for its outline.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SmdGeometry {
    /// The centre.
    pub at: (i32, i32),
    /// The width.
    pub dx: i32,
    /// The height.
    pub dy: i32,
    /// The roundness the design rules give it ([`smd_roundness`]).
    pub roundness: u8,
    /// The placed rotation and mirror ([`Transform`] flags).
    pub flags: u16,
}

/// The outline of an SMD on a layer it is on, grown by `offset`: a rectangle of
/// its size turned by it, its corners rounded. On a stop layer it grows by the
/// mask on each side (with [`stop_roundness`]), or has no outline without an
/// opening. A square SMD that is fully round, with `flags` bit 1, is an exact
/// disc. An SMD with a half side of 0 has no outline.
#[must_use]
pub fn smd_outline(smd: &SmdGeometry, layer: ContactLayer, offset: i32, flags: u32) -> Vec<Piece> {
    let (mut hw, mut hh) = (smd.dx / 2, smd.dy / 2);
    if hw == 0 || hh == 0 {
        return Vec::new();
    }
    let mut roundness = smd.roundness;
    match layer {
        ContactLayer::Stop(None) => return Vec::new(),
        ContactLayer::Stop(Some(m)) => {
            roundness = stop_roundness(smd.dx.min(smd.dy), roundness, m);
            hw = hw.wrapping_add(m);
            hh = hh.wrapping_add(m);
        }
        ContactLayer::Drill | ContactLayer::Copper => {}
    }
    if flags & 1 != 0 && hw == hh && roundness == 100 {
        return vec![Piece::Disc {
            centre: smd.at,
            radius: hw.wrapping_add(offset),
        }];
    }
    let t = Transform::new(smd.flags, (0, 0), None);
    vec![Piece::Contour(rect_shape(
        smd.at,
        hw.wrapping_mul(2),
        hh.wrapping_mul(2),
        offset,
        roundness,
        &t,
        flag_code(flags),
    ))]
}

/// The outline of a rectangle with corners `a` and `b` turned by `flags`
/// ([`Transform`] flags) about its centre, grown by `offset`: centred halfway
/// between the corners (truncated), as wide and high as their distances.
#[must_use]
pub fn rectangle_outline(
    a: (i32, i32),
    b: (i32, i32),
    rotation: u16,
    offset: i32,
    flags: u32,
) -> Vec<Piece> {
    let t = Transform::new(rotation, (0, 0), None);
    let centre = (b.0.wrapping_add(a.0) / 2, b.1.wrapping_add(a.1) / 2);
    let w = b.0.wrapping_sub(a.0).wrapping_abs();
    let h = b.1.wrapping_sub(a.1).wrapping_abs();
    vec![Piece::Contour(rect_shape(
        centre,
        w,
        h,
        offset,
        0,
        &t,
        flag_code(flags),
    ))]
}

/// The outline of a circle of `radius` and line `width` at `centre`, grown by
/// `offset`: a filled circle when the half width is 0, otherwise a ring of
/// segments from the radius less half the width and the offset to the radius plus
/// them.
#[must_use]
pub fn circle_outline(
    centre: (i32, i32),
    radius: i32,
    width: i32,
    offset: i32,
    flags: u32,
) -> Vec<Piece> {
    let hw = width / 2;
    let outer = radius.wrapping_add(hw).wrapping_add(offset);
    let code = flag_code(flags);
    if hw == 0 {
        return vec![Piece::Contour(circle(
            centre.0,
            centre.1,
            outer.wrapping_mul(2),
            code,
            0.0,
            0,
        ))];
    }
    let inner = radius.wrapping_sub(hw).wrapping_sub(offset);
    annulus(centre.0, centre.1, inner, inner, outer, outer, true, code)
        .into_iter()
        .map(Piece::Contour)
        .collect()
}

/// The outline of a hole of `drill` at `at`, grown by `offset`: its circle, or with
/// `flags` bit 1 an exact disc.
#[must_use]
pub fn hole_outline(at: (i32, i32), drill: i32, offset: i32, flags: u32) -> Vec<Piece> {
    let d = drill.wrapping_add(offset.wrapping_mul(2));
    if flags & 1 != 0 {
        return vec![Piece::Disc {
            centre: at,
            radius: d / 2,
        }];
    }
    vec![Piece::Contour(circle(
        at.0,
        at.1,
        d,
        flag_code(flags),
        0.0,
        0,
    ))]
}

/// A polygon's own outline (its vertices with curved edges already flattened),
/// grown by `offset`.
///
/// The vertices are taken as the outline engine appends them ([`push_point`]).
/// With an offset the run is turned counter-clockwise when it is not, offset as a
/// closed line with round joins (miter limit 2, arc tolerance 320), the result
/// simplified even-odd, and the path with the most vertices (the first of them)
/// taken; when nothing is left the unoffset run is kept. The run is then finished
/// into one contour, or none when it has two vertices or fewer.
#[must_use]
pub fn polygon_outline(points: &[(i32, i32)], offset: i32) -> Vec<Piece> {
    use crate::clipper::{
        ClipperOffset, EndType, IntPoint, JoinType, PolyFillType, orientation, simplify_polygons,
    };
    let mut run = Vec::new();
    for &p in points {
        push_point(&mut run, p);
    }
    if offset != 0 {
        let mut path: Vec<IntPoint> = run
            .iter()
            .map(|&(x, y)| IntPoint::new(i64::from(x), i64::from(y)))
            .collect();
        if !orientation(&path) {
            path.reverse();
        }
        let mut co = ClipperOffset::new(2.0, 0.25);
        co.arc_tolerance = 320.0;
        co.add_path(&path, JoinType::Round, EndType::ClosedLine);
        let sol = co
            .execute(f64::from(offset))
            .and_then(|s| simplify_polygons(&s, PolyFillType::EvenOdd))
            .unwrap_or_default();
        let mut best = 0;
        for (i, p) in sol.iter().enumerate() {
            if i != best && sol[best].len() < p.len() {
                best = i;
            }
        }
        if let Some(p) = sol.get(best) {
            let mut grown = Vec::new();
            for q in p {
                #[allow(clippy::cast_possible_truncation)]
                push_point(&mut grown, (q.x as i32, q.y as i32));
            }
            if grown.len() > 1 && grown[grown.len() - 1] == grown[0] {
                grown.pop();
            }
            run = grown;
        }
    }
    let mut pts = Vec::new();
    for p in run {
        push_point(&mut pts, p);
    }
    finish(pts).map(Piece::Contour).into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn segment_counts_follow_the_gap_table() {
        // No radius, or a radius so small an octagon is within tolerance: 8.
        assert_eq!(segment_count(0.0, -1, None), 8);
        assert_eq!(segment_count(100.0, -1, None), 8);
        // A 1 mm radius at the 1 um tolerance: the fewest n with gap(n) <= 1/1000.
        let n = segment_count(320_000.0, -1, None);
        assert!(gap(n) <= 320.0 / 320_000.0 && gap(n - 1) > 320.0 / 320_000.0);
        // A huge radius stops at 256.
        assert_eq!(segment_count(1e12, -1, None), 256);
        // Coarser tolerance codes need fewer vertices.
        assert!(segment_count(320_000.0, -2, None) < segment_count(320_000.0, -4, None));
        // A non-negative code stands for twice itself as the radius, at tolerance 1.
        let n = segment_count(5.0, 1000, None);
        assert!(gap(n) <= 1.0 / 2000.0 && gap(n - 1) > 1.0 / 2000.0);
        // An arc: floor(n * sweep / 2pi) + 1 points.
        assert_eq!(segment_count(1e12, -1, Some(PI)), 129);
        assert_eq!(segment_count(1e12, -1, Some(PI / 3.0)), 43);
    }

    #[test]
    fn circles_are_symmetric_and_clockwise() {
        let c = circle(0, 0, 640_000, -1, 0.0, 0);
        let n = c.points.len();
        assert_eq!(n % 8, 0);
        // The vertices run clockwise: the last is the first one past the start.
        assert!(c.clockwise);
        // Every vertex lies on (or just outside) the circle, by the circumscribed radius.
        let step = TAU / n as f64;
        let r = 320_000.0 / (step / 2.0).cos();
        for p in &c.points {
            let d = (f64::from(p.0).powi(2) + f64::from(p.1).powi(2)).sqrt();
            assert!((d - r).abs() < 1.0, "{p:?}");
        }
        // Quarter turns map the polygon onto itself.
        for p in &c.points {
            assert!(c.points.contains(&(-p.1, p.0)));
        }
        let last = c.points[n - 1];
        assert!(last.0 > 0 && last.1 > 0);
        // A tiny diameter is raised to 4 and gets 8 vertices.
        assert_eq!(circle(10, 10, 1, -1, 0.0, 0).points.len(), 8);
        // A multiple rounds the vertex count up first.
        let m = circle(0, 0, 640_000, -1, 0.0, 12);
        assert_eq!(m.points.len() % 8, 0);
        assert!(m.points.len() >= n);
    }

    #[test]
    fn orientation_uses_the_leftmost_turn_or_the_angle_sum() {
        let ccw = Contour::close(vec![(0, 0), (10, 0), (10, 10), (0, 10)]);
        assert!(!ccw.clockwise);
        let cw = Contour::close(vec![(0, 0), (0, 10), (10, 10), (10, 0)]);
        assert!(cw.clockwise);
        // The leftmost vertex is on a straight run: the angle sum decides.
        let straight = Contour::close(vec![(0, 5), (0, 10), (10, 10), (10, 0), (0, 0)]);
        assert!(straight.clockwise);
    }

    #[test]
    fn thick_lines_follow_their_caps() {
        // A flat box 10 wide along x from (0,0) to (100,0).
        let b = thick_line((0, 0), (100, 0), 10, 0, 0, -1);
        assert_eq!(b.points, [(100, 5), (100, -5), (0, -5), (0, 5)]);
        assert!(b.clockwise);
        // An offset grows it on every side, lengthwise too.
        let g = thick_line((0, 0), (100, 0), 10, 2, 0, -1);
        assert_eq!(g.points, [(102, 7), (102, -7), (-2, -7), (-2, 7)]);
        // Round both ends (3): one stadium made from the circle's halves.
        let r = thick_line((0, 0), (100_000, 0), 20_000, 0, 3, -1);
        let c = circle(0, 0, 20_000, -1, std::f64::consts::FRAC_PI_2, 0);
        assert_eq!(r.points.len(), c.points.len());
        assert!(r.points.iter().all(|p| p.0 >= -10_100 && p.0 <= 110_100));
        // Bits 1 and 2 also give two round ends; clearing one flattens that end.
        let both = thick_line((0, 0), (100_000, 0), 20_000, 0, 1 | 2, -1);
        assert_eq!(both.points, r.points);
        let start_round = thick_line((0, 0), (100_000, 0), 20_000, 0, 1, -1);
        assert_eq!(
            start_round.points[..2],
            [(100_000, 10_000), (100_000, -10_000)]
        );
        assert!(start_round.points.iter().all(|p| p.0 <= 100_000));
        // No length: the circle.
        assert_eq!(
            thick_line((5, 5), (5, 5), 20_000, 0, 0, -1),
            circle(5, 5, 20_000, -1, 0.0, 0)
        );
        assert_eq!(round(1e12), i32::MIN);
    }

    #[test]
    fn wire_caps_follow_styles_and_joins() {
        assert_eq!(wire_caps(1, 1, 0, None, 0.0), 3);
        assert_eq!(wire_caps(0, 1, 2, Some((true, true)), 0.0), 2);
        assert_eq!(wire_caps(1, 0, 16, None, 0.0), 3);
        assert_eq!(wire_caps(0, 0, 16, None, 0.0), 0);
        // Automatic: the start meets another wire (joined style 1), the end is free
        // (style 0).
        assert_eq!(wire_caps(0, 1, 16, Some((true, false)), 0.0), 1);
        // A negative-curve arc swaps the ends.
        assert_eq!(wire_caps(0, 1, 16, Some((true, false)), -90.0), 2);
    }

    #[test]
    fn points_merge_along_straight_runs() {
        let mut p = vec![(0, 0), (0, 5)];
        push_point(&mut p, (0, 10));
        assert_eq!(p, [(0, 0), (0, 10)]);
        push_point(&mut p, (0, 10));
        assert_eq!(p, [(0, 0), (0, 10)]);
        // Turning back on the line is a new vertex.
        push_point(&mut p, (0, 5));
        assert_eq!(p, [(0, 0), (0, 10), (0, 5)]);
        let mut h = vec![(0, 0), (5, 0)];
        push_point(&mut h, (9, 0));
        assert_eq!(h, [(0, 0), (9, 0)]);
        // A closing vertex equal to the first is dropped; two vertices are no contour.
        assert_eq!(finish(vec![(0, 0), (1, 0), (0, 0)]), None);
        assert_eq!(
            finish(vec![(0, 0), (1, 0), (1, 1), (0, 0)]).map(|c| c.points),
            Some(vec![(0, 0), (1, 0), (1, 1)])
        );
        assert_eq!(trunc(-2.9), -2);
        assert_eq!(trunc(f64::NAN), i32::MIN);
    }

    #[test]
    fn caps_step_clockwise_or_take_half_a_circle() {
        let mut p = Vec::new();
        cap(&mut p, (0, 0), 1000, 0.0, -1, FRAC_PI_2);
        assert_eq!(p, [(1000, 0), (866, -500), (500, -866), (0, -1000)]);
        // A negative sweep starts pi - |sweep| earlier.
        let mut n = Vec::new();
        cap(&mut n, (0, 0), 1000, 0.0, -1, -FRAC_PI_2);
        assert_eq!(n, [(0, -1000), (-500, -866), (-866, -500), (-1000, 0)]);
        // A half turn is the first half of the circle of twice the radius.
        let mut h = Vec::new();
        cap(&mut h, (5, 5), 1000, 0.3, -1, PI);
        let c = circle(5, 5, 2000, -1, 0.3, 0);
        assert_eq!(h, c.points[..c.points.len() / 2]);
    }

    #[test]
    fn flat_arc_bands_run_inner_then_outer() {
        // A quarter band of centre radius 1000 and half width 100: three steps on
        // each arc, the outer one on the circumscribing radius between its ends.
        let b = arc_band((0.0, 0.0), 1000.0, 100, 0, 0.0, FRAC_PI_2, false, 0, -1, -1);
        assert_eq!(b.len(), 1);
        assert_eq!(
            b[0].points,
            [
                (900, 0),
                (779, 450),
                (450, 779),
                (0, 900),
                (0, 1100),
                (295, 1100),
                (805, 805),
                (1100, 295),
                (1100, 0)
            ]
        );
        assert!(b[0].clockwise);
        // An offset moves a flat end along the arc and grows the band.
        let g = arc_band(
            (0.0, 0.0),
            1000.0,
            100,
            10,
            0.0,
            FRAC_PI_2,
            false,
            0,
            -1,
            -1,
        );
        assert_eq!(g[0].points[..3], [(1110, -10), (890, -10), (890, 0)]);
        // No inner radius: the flat end runs through the centre.
        let pie = arc_band((0.0, 0.0), 100.0, 100, 0, 0.0, FRAC_PI_2, false, 0, -1, -1);
        assert_eq!(
            pie[0].points,
            [(0, 0), (0, 200), (54, 200), (146, 146), (200, 54), (200, 0)]
        );
        // A half width plus offset below 2 is raised to 2.
        let thin = arc_band((0.0, 0.0), 1000.0, 0, 0, 0.0, FRAC_PI_2, false, 0, -1, -1);
        assert_eq!(thin[0].points[0], (998, 0));
    }

    #[test]
    fn round_ends_are_half_circles_on_the_centre_line() {
        let b = arc_band((0.0, 0.0), 1000.0, 100, 0, 0.0, FRAC_PI_2, false, 3, -1, -1);
        let start = circle(1000, 0, 200, -1, 0.0, 0);
        assert_eq!(b[0].points[0], start.points[0]);
        // Every vertex lies within the band grown by its round ends.
        for p in &b[0].points {
            let d = (f64::from(p.0).powi(2) + f64::from(p.1).powi(2)).sqrt();
            assert!((880.0..=1150.0).contains(&d), "{p:?}");
        }
    }

    #[test]
    fn full_turns_are_rings() {
        let b = arc_band((0.0, 0.0), 1000.0, 100, 0, 0.0, TAU, false, 0, -1, -1);
        let n = segment_count(1100.0, -1, None) as usize;
        assert_eq!(b.len(), 1);
        let p = &b[0].points;
        assert_eq!(p.len(), 2 * n + 2);
        assert_eq!(p[0], (-1100, 0));
        assert_eq!(p[n], p[0]);
        assert_eq!(p[n + 1], (-900, 0));
        assert_eq!(p[2 * n + 1], p[n + 1]);
        // As segments, one four-cornered contour a step.
        let s = arc_band((0.0, 0.0), 1000.0, 100, 0, 0.0, TAU, true, 0, -1, -1);
        assert_eq!(s.len(), n);
        assert_eq!(s[0].points[0], (900, 0));
        assert_eq!(s[0].points[3], (1100, 0));
        assert_eq!(s[n - 1].points[1], (900, 0));
    }

    #[test]
    fn segmented_bands_step_back_from_the_end() {
        let s = arc_band((0.0, 0.0), 1000.0, 100, 0, 0.0, FRAC_PI_2, true, 0, -1, -1);
        assert_eq!(s.len(), 4);
        assert_eq!(s[0].points, [(0, 900), (0, 1100), (295, 1100), (233, 869)]);
        assert_eq!(s[3].points, [(869, 233), (1100, 295), (1100, 0), (900, 0)]);
        // Round ends as segments add a contour each.
        let c = arc_band((0.0, 0.0), 1000.0, 100, 0, 0.0, FRAC_PI_2, true, 3, -1, -1);
        assert_eq!(c.len(), 6);
    }

    #[test]
    fn wires_are_lines_stadiums_or_segmented_arcs() {
        let straight = WireShape {
            start: (0, 0),
            end: (100, 0),
            width: 10,
            curve: 0,
            styles: CapStyles::default(),
        };
        assert_eq!(
            wire_outline(&straight, 0, 0, 0),
            [Piece::Contour(Contour {
                points: vec![(100, 5), (100, -5), (0, -5), (0, 5)],
                clockwise: true
            })]
        );
        // Flag 1 with both styles round keeps the exact round-ended line.
        assert_eq!(
            wire_outline(&straight, 3, 1, 3),
            [Piece::Stadium {
                start: (0, 0),
                end: (100, 0),
                width: 16
            }]
        );
        // A flat end style keeps the polygon; a zero width is raised to 2.
        let thin = WireShape {
            width: 0,
            styles: CapStyles {
                end_cap: 0,
                ..CapStyles::default()
            },
            ..straight
        };
        let Piece::Contour(c) = &wire_outline(&thin, 0, 1, 0)[0] else {
            panic!("a polygon")
        };
        assert_eq!(c.points, [(100, 1), (100, -1), (0, -1), (0, 1)]);
        // A quarter arc anticlockwise from (1000, 0) to (0, 1000): one contour a
        // step of the outer arc, from the end back.
        let arc = WireShape {
            start: (1000, 0),
            end: (0, 1000),
            width: 100,
            curve: 90_000_000,
            styles: CapStyles::default(),
        };
        let (cx, cy) = arc_centre(&arc);
        assert!(cx.abs() < 1e-6 && cy.abs() < 1e-6);
        let out = wire_outline(&arc, 0, 0, 0);
        assert_eq!(out.len(), 4);
        let Piece::Contour(first) = &out[0] else {
            panic!("a polygon")
        };
        assert_eq!(first.points[..2], [(0, 950), (0, 1050)]);
        // The same arc drawn clockwise from the other end has the same outline.
        let back = WireShape {
            start: (0, 1000),
            end: (1000, 0),
            curve: -90_000_000,
            ..arc
        };
        assert_eq!(wire_outline(&back, 0, 0, 0), out);
    }

    #[test]
    fn polar_angles_take_the_axes_exactly() {
        assert_eq!(polar_angle(1.0, 0.0), 0.0);
        assert_eq!(polar_angle(0.0, 1.0), FRAC_PI_2);
        assert_eq!(polar_angle(-1.0, 0.0), PI);
        assert_eq!(polar_angle(0.0, -1.0), 4.712_388_980_384_69);
        assert_eq!(polar_angle(0.0, 0.0), 0.0);
        assert!((polar_angle(1.0, -1.0) - (TAU - PI / 4.0)).abs() < 1e-12);
    }

    #[test]
    fn transforms_turn_exactly_by_quarters_and_truncate_otherwise() {
        let q = Transform::new(0x400, (10, 20), None);
        assert_eq!(q.apply((3, 4)), (6, 23));
        let h = Transform::new(0x800, (0, 0), None);
        assert_eq!(h.apply((3, 4)), (-3, -4));
        // 512/4096 of a turn is 45.0 degrees; the products truncate toward zero.
        let d = Transform::new(512, (0, 0), None);
        assert_eq!(Transform::degrees(512), 45.0);
        assert_eq!(d.apply((100, 0)), (70, 70));
        // The mirror reflects about the origin's x last.
        let m = Transform::new(0x1000, (10, 0), None);
        assert_eq!(m.apply((3, 4)), (7, 4));
        assert_eq!(Transform::unmirrored(0x1000), 0x800);
        // A pivot is taken off first and not added back on a quarter turn.
        let p = Transform::new(0, (10, 10), Some((5, 5)));
        assert_eq!(p.apply((7, 7)), (12, 12));
    }

    #[test]
    fn rectangles_turn_round_and_grow() {
        let id = Transform::identity();
        let r = rect_shape((0, 0), 100, 50, 0, 0, &id, -1);
        assert_eq!(r.points, [(50, -25), (-50, -25), (-50, 25), (50, 25)]);
        assert!(r.clockwise);
        let q = rect_shape(
            (0, 0),
            100,
            50,
            0,
            0,
            &Transform::new(0x400, (0, 0), None),
            -1,
        );
        assert_eq!(q.points, [(25, 50), (25, -50), (-25, -50), (-25, 50)]);
        // A mirror is the half turn less the angle for a centred rectangle.
        let m = rect_shape(
            (0, 0),
            100,
            50,
            0,
            0,
            &Transform::new(0x1000, (0, 0), None),
            -1,
        );
        assert_eq!(m.points, [(-50, 25), (50, 25), (50, -25), (-50, -25)]);
        // An offset rounds the corners: each quarter of the circle moves to its
        // corner.
        let g = rect_shape((0, 0), 100, 50, 10, 0, &id, -1);
        let c = circle(0, 0, 20, -1, 0.0, 0);
        assert_eq!(g.points.len(), c.points.len());
        assert_eq!(g.points[0], (c.points[0].0 + 50, c.points[0].1 - 25));
        // Full roundness on 100 by 50: a quarter of the shorter side each way.
        let s = rect_shape((0, 0), 100, 50, 0, 100, &id, -1);
        let c = circle(0, 0, 50, -1, 0.0, 0);
        assert_eq!(s.points[0], (c.points[0].0 + 25, c.points[0].1));
    }

    #[test]
    fn octagons_stretch_and_grow() {
        let id = Transform::identity();
        assert_eq!(
            octagon_shape((0, 0), 100, 0, &id, -1, 0, false).points,
            [
                (50, -20),
                (20, -50),
                (-20, -50),
                (-50, -20),
                (-50, 20),
                (-20, 50),
                (20, 50),
                (50, 20)
            ]
        );
        assert_eq!(
            octagon_shape((0, 0), 100, 0, &id, -1, 100, false).points,
            [
                (100, -20),
                (70, -50),
                (-70, -50),
                (-100, -20),
                (-100, 20),
                (-70, 50),
                (70, 50),
                (100, 20)
            ]
        );
        // Shifted, the stretch starts at the centre.
        let s = octagon_shape((0, 0), 100, 0, &id, -1, 100, true);
        assert_eq!((s.points[0], s.points[3]), ((150, -20), (-50, -20)));
        // An offset with a negative code rounds every corner.
        let g = octagon_shape((0, 0), 100, 10, &id, -1, 0, false);
        assert_eq!(g.points.len() % 8, 0);
        // An offset with a non-negative code widens the octagon instead.
        assert_eq!(
            octagon_shape((0, 0), 100, 10, &id, 0, 0, false).points[0],
            (60, -24)
        );
    }

    #[test]
    fn vias_follow_their_layer_and_shape() {
        // The drill layer: the drill's circle, grown by the offset.
        assert_eq!(
            via_outline((0, 0), 1000, ContactLayer::Drill, 2000, 0, 10, 0),
            [Piece::Contour(circle(0, 0, 1020, -1, 0.0, 0))]
        );
        // Square, round (exact on request) and octagon on copper.
        assert_eq!(
            via_outline((0, 0), 1000, ContactLayer::Copper, 2000, 0, 0, 0),
            [Piece::Contour(rect_shape(
                (0, 0),
                2000,
                2000,
                0,
                0,
                &Transform::identity(),
                -1
            ))]
        );
        assert_eq!(
            via_outline((5, 5), 1000, ContactLayer::Copper, 2000, 1, 3, 1),
            [Piece::Disc {
                centre: (5, 5),
                radius: 1003
            }]
        );
        let Piece::Contour(o) = &via_outline((0, 0), 1000, ContactLayer::Copper, 100, 2, 10, 0)[0]
        else {
            panic!("a polygon")
        };
        assert_eq!(o.points[0], (60, -24));
        // A stop layer widens by the mask on each side, or has nothing.
        assert_eq!(
            via_outline((0, 0), 1000, ContactLayer::Stop(Some(50)), 2000, 1, 0, 1),
            [Piece::Disc {
                centre: (0, 0),
                radius: 1050
            }]
        );
        assert!(via_outline((0, 0), 1000, ContactLayer::Stop(None), 2000, 1, 0, 1).is_empty());
        assert!(via_outline((0, 0), 1000, ContactLayer::Copper, 2000, 7, 0, 0).is_empty());
        assert_eq!(flag_code(4 | 8), -4);
    }

    fn pad(shape: i32, flags: u16) -> PadGeometry {
        PadGeometry {
            at: (0, 0),
            drill: 1000,
            shape,
            slot_length: 3000,
            flags,
        }
    }

    #[test]
    fn pad_shapes_follow_the_layer_rules() {
        let mut r = PadShapeRules::default();
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 1, 0, false), 0);
        r.top = 2;
        r.bottom = 3;
        r.first = 0;
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 1, 1, false), 2);
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 29, 1, false), 2);
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 30, 1, false), 3);
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 16, 1, true), 0);
        // Inner layers are round, first pad or not.
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 2, 0, true), 1);
        // The Pads layer, slots and libraries keep the own shape.
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 17, 4, false), 4);
        assert_eq!(pad_layer_shape(&r, false, 1, 16, 1, 5, true), 5);
        assert_eq!(pad_layer_shape(&r, true, 1, 16, 2, 0, false), 0);
    }

    #[test]
    fn long_offset_and_slot_pads_are_round_ended_lines() {
        let mut r = PadShapeRules::default();
        assert_eq!(pad_elongation(&r, 3, 1000), 1000);
        r.offset = 50;
        assert_eq!(pad_elongation(&r, 4, 61), 30);
        assert_eq!(pad_elongation(&r, 2, 1000), 0);
        r.offset = 100;
        let line = |a, b, w| vec![Piece::Contour(thick_line(a, b, w, 0, 3, -1))];
        let o = pad_outline(&pad(3, 0), &r, ContactLayer::Copper, 1000, 3, 0, 0);
        assert_eq!(o, line((-500, 0), (500, 0), 1000));
        let o = pad_outline(&pad(4, 0), &r, ContactLayer::Copper, 1000, 4, 10, 0);
        assert_eq!(o, line((0, 0), (1000, 0), 1020));
        let o = pad_outline(&pad(5, 0), &r, ContactLayer::Copper, 1000, 5, 0, 0);
        assert_eq!(o, line((-1000, 0), (1000, 0), 1000));
        // A quarter turn; a mirrored pad turns by a half turn less its angle, as the
        // bottom-side pads of the recorded CAM drawings do.
        let o = pad_outline(&pad(3, 0x400), &r, ContactLayer::Copper, 1000, 3, 0, 0);
        assert_eq!(o, line((0, -500), (0, 500), 1000));
        let o = pad_outline(&pad(3, 0x1000), &r, ContactLayer::Copper, 1000, 3, 0, 0);
        assert_eq!(o, line((500, 0), (-500, 0), 1000));
        // The elongation is the copper diameter's; the stop mask only widens.
        let o = pad_outline(&pad(3, 0), &r, ContactLayer::Stop(Some(50)), 1000, 3, 0, 0);
        assert_eq!(o, line((-500, 0), (500, 0), 1100));
        // No elongation: a circle-like zero-length line, at least 2 wide.
        r.long = 0;
        let o = pad_outline(&pad(3, 0), &r, ContactLayer::Copper, 0, 3, 0, 0);
        assert_eq!(o, line((0, 0), (0, 0), 2));
    }

    #[test]
    fn pads_on_drill_stop_and_copper_layers() {
        let r = PadShapeRules::default();
        let o = pad_outline(&pad(0, 0), &r, ContactLayer::Drill, 2000, 0, 5, 4);
        assert_eq!(o, vec![Piece::Contour(circle(0, 0, 1010, -1, 0.0, 0))]);
        assert!(pad_outline(&pad(0, 0), &r, ContactLayer::Stop(None), 2000, 0, 0, 0).is_empty());
        let o = pad_outline(&pad(1, 0), &r, ContactLayer::Stop(Some(100)), 2000, 1, 0, 1);
        assert_eq!(
            o,
            vec![Piece::Disc {
                centre: (0, 0),
                radius: 1100
            }]
        );
        let t = Transform::new(0x200, (0, 0), None);
        let o = pad_outline(&pad(0, 0x200), &r, ContactLayer::Copper, 2000, 0, 0, 0);
        assert_eq!(
            o,
            vec![Piece::Contour(rect_shape((0, 0), 2000, 2000, 0, 0, &t, -1))]
        );
        let o = pad_outline(&pad(2, 0x200), &r, ContactLayer::Copper, 2000, 2, 3, 0);
        assert_eq!(
            o,
            vec![Piece::Contour(octagon_shape(
                (0, 0),
                2000,
                3,
                &t,
                0,
                0,
                true
            ))]
        );
        assert!(pad_outline(&pad(6, 0), &r, ContactLayer::Copper, 2000, 6, 0, 0).is_empty());
    }

    #[test]
    fn smd_roundness_follows_the_rules_and_the_mask() {
        let r = SmdRoundness {
            fraction: 0.5,
            minimum: 0,
            maximum: 1000,
        };
        // 1000 x 2000, fraction 0.5: radius 250, 50 % of the shorter side.
        assert_eq!(smd_roundness(&r, false, 1000, 2000, 0), 50);
        assert_eq!(smd_roundness(&r, false, 1000, 2000, 70), 70);
        assert_eq!(smd_roundness(&r, true, 1000, 2000, 10), 10);
        assert_eq!(smd_roundness(&r, false, 1000, 2000, 100), 100);
        let tight = SmdRoundness { maximum: 100, ..r };
        assert_eq!(smd_roundness(&tight, false, 1000, 2000, 0), 20);
        let wide = SmdRoundness { minimum: 900, ..r };
        assert_eq!(smd_roundness(&wide, false, 1000, 2000, 0), 100);
        // The mask keeps the corner radius: 50 % of 1000 grown by 100 a side is
        // (500 + 200) / 1200, 58 %.
        assert_eq!(stop_roundness(1000, 50, 100), 58);
        assert_eq!(stop_roundness(1000, 50, 0), 50);
        assert_eq!(stop_roundness(1000, 100, 100), 100);
        assert_eq!(stop_roundness(1000, 0, 100), 0);
        assert_eq!(stop_roundness(1000, 50, -500), 0);
        assert_eq!(stop_roundness(0, 50, 10), 0);
    }

    #[test]
    fn smds_are_rounded_rectangles_or_discs() {
        let smd = SmdGeometry {
            at: (10, 20),
            dx: 1000,
            dy: 1000,
            roundness: 100,
            flags: 0,
        };
        let id = Transform::new(0, (0, 0), None);
        assert_eq!(
            smd_outline(&smd, ContactLayer::Copper, 5, 1),
            vec![Piece::Disc {
                centre: (10, 20),
                radius: 505
            }]
        );
        assert_eq!(
            smd_outline(&smd, ContactLayer::Copper, 5, 0),
            vec![Piece::Contour(rect_shape(
                (10, 20),
                1000,
                1000,
                5,
                100,
                &id,
                -1
            ))]
        );
        assert_eq!(
            smd_outline(&smd, ContactLayer::Stop(Some(50)), 0, 1),
            vec![Piece::Disc {
                centre: (10, 20),
                radius: 550
            }]
        );
        assert!(smd_outline(&smd, ContactLayer::Stop(None), 0, 0).is_empty());
        let thin = SmdGeometry { dx: 1, ..smd };
        assert!(smd_outline(&thin, ContactLayer::Copper, 0, 0).is_empty());
        let rect = SmdGeometry {
            dy: 2000,
            roundness: 50,
            flags: 0x400,
            ..smd
        };
        let t = Transform::new(0x400, (0, 0), None);
        assert_eq!(
            smd_outline(&rect, ContactLayer::Stop(Some(100)), 0, 4),
            vec![Piece::Contour(rect_shape(
                (10, 20),
                1200,
                2200,
                0,
                58,
                &t,
                -2
            ))]
        );
    }

    #[test]
    fn rectangles_circles_and_holes() {
        let t = Transform::new(0x400, (0, 0), None);
        assert_eq!(
            rectangle_outline((30, 0), (-11, 10), 0x400, 2, 4),
            vec![Piece::Contour(rect_shape((9, 5), 41, 10, 2, 0, &t, -2))]
        );
        assert_eq!(
            circle_outline((5, 5), 100, 1, 3, 0),
            vec![Piece::Contour(circle(5, 5, 206, -1, 0.0, 0))]
        );
        let ring: Vec<Piece> = annulus(5, 5, 87, 87, 113, 113, true, -1)
            .into_iter()
            .map(Piece::Contour)
            .collect();
        assert_eq!(circle_outline((5, 5), 100, 20, 3, 0), ring);
        assert_eq!(
            hole_outline((1, 2), 100, 5, 1),
            vec![Piece::Disc {
                centre: (1, 2),
                radius: 55
            }]
        );
        assert_eq!(
            hole_outline((1, 2), 100, 5, 0),
            vec![Piece::Contour(circle(1, 2, 110, -1, 0.0, 0))]
        );
    }

    #[test]
    fn polygons_are_their_run_or_its_offset_outer_edge() {
        let sq = [(0, 0), (1000, 0), (1000, 1000), (1000, 1000), (0, 1000)];
        let o = polygon_outline(&sq, 0);
        assert_eq!(
            o,
            vec![Piece::Contour(Contour::close(vec![
                (0, 0),
                (1000, 0),
                (1000, 1000),
                (0, 1000)
            ]))]
        );
        assert!(polygon_outline(&[(0, 0), (5, 5)], 0).is_empty());
        // Grown by 100: the outer edge of the band, its corners cut by the arc
        // tolerance (a quarter of the offset at most), so its
        // extent is the square grown by 100 on every side.
        let Piece::Contour(c) = &polygon_outline(&sq, 100)[0] else {
            panic!("a contour");
        };
        let xs = c.points.iter().map(|p| p.0);
        let ys = c.points.iter().map(|p| p.1);
        assert_eq!((xs.clone().min(), xs.max()), (Some(-100), Some(1100)));
        assert_eq!((ys.clone().min(), ys.max()), (Some(-100), Some(1100)));
        assert!(c.points.len() >= 8);
        // Clockwise input is turned first: the same outer edge results.
        let mut cw = sq.to_vec();
        cw.reverse();
        assert_eq!(polygon_outline(&cw, 100), polygon_outline(&sq, 100));
    }
}
