//! Object outlines as the design-rule check and copper pours build them.
//!
//! Round shapes are approximated by polygons whose vertex count follows a fixed
//! tolerance table, and every outline is built from contours with a known
//! orientation. Coordinates are internal units (320000 per millimetre).

use std::f64::consts::{PI, TAU};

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
}
