//! What the 2D exporter writes for an arc whose edge the modeler's repair pass closes.
//!
//! An arc of more than three quarters of a turn whose ends are closer than the modeler's
//! tolerance comes back from the repair pass as a closed edge: one vertex, the start moved
//! onto the circle. A closed edge is not read back as an arc. Its curve is made into the
//! geometry library's circular arc, through the curve's start, middle and end points, or,
//! when the curve's range is within the modeler's angle tolerance of a whole turn, from the
//! circle's centre, normal, major axis and range. That arc then becomes a drawing arc, or
//! a drawing circle when its two ends meet.
//!
//! The three-point arc is the geometry library's: the centre where the perpendicular
//! bisectors of the two chords meet, the reference direction from the centre to the
//! first point and the sweep to the third. With the first and third points this close,
//! the bisectors are nearly the same line and the centre moves well away from the
//! circle's, which is the arc the exporter writes.

use cw_math::libm::{atan2, cos, sin};

use super::dxf_spline::perpendicular;

type V3 = [f64; 3];

const TURN: f64 = std::f64::consts::TAU;
const HALF_TURN: f64 = std::f64::consts::PI;
const VECTOR_TOLERANCE: f64 = 1e-12;
const POINT_TOLERANCE: f64 = 1e-10;
const CLOSING_SWEEP: f64 = 4.71238898038469;

/// The modeler's angle tolerance: a range longer than a turn less this is a whole turn.
const ANGLE_TOLERANCE: f64 = 1e-10;

/// The geometry library's circular arc: centre, unit major and minor axes, the two radii
/// along them and the angle range from the major axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct GeArc {
    pub center: V3,
    pub major: V3,
    pub minor: V3,
    pub major_radius: f64,
    pub minor_radius: f64,
    pub start: f64,
    pub end: f64,
}

/// The drawing entity a geometry-library arc becomes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum DrawingArc {
    Circle {
        center: V3,
        radius: f64,
    },
    Arc {
        center: V3,
        radius: f64,
        start: f64,
        end: f64,
    },
}

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

/// A length summed y, x, z.
fn length_yxz(v: V3) -> f64 {
    ((v[1] * v[1] + v[0] * v[0]) + v[2] * v[2]).sqrt()
}

/// A length summed x, y, z.
fn length_xyz(v: V3) -> f64 {
    ((v[0] * v[0] + v[1] * v[1]) + v[2] * v[2]).sqrt()
}

/// `v` times the reciprocal of `l` when `l` is past the vector tolerance.
fn scaled_unit(v: V3, l: f64) -> V3 {
    if VECTOR_TOLERANCE < l {
        let r = 1.0 / l;
        [v[0] * r, v[1] * r, v[2] * r]
    } else {
        v
    }
}

fn within(a: V3, b: V3, tolerance: f64) -> bool {
    let (dx, dy, dz) = (a[0] - b[0], a[1] - b[1], a[2] - b[2]);
    (dy * dy + dx * dx) + dz * dz <= tolerance * tolerance
}

fn is_zero(v: V3) -> bool {
    within(v, [0.0; 3], VECTOR_TOLERANCE)
}

/// Whether two directions are parallel: their unit vectors, the second turned to face the
/// first, within the vector tolerance.
fn parallel(a: V3, b: V3) -> bool {
    let a = scaled_unit(a, length_xyz(a));
    let mut b = scaled_unit(b, length_yxz(b));
    if (b[0] * a[0] + b[1] * a[1]) + b[2] * a[2] < 0.0 {
        b = [-b[0], -b[1], -b[2]];
    }
    let dz = a[2] - b[2];
    (((a[1] - b[1]) * (a[1] - b[1]) + (a[0] - b[0]) * (a[0] - b[0])) + dz * dz).sqrt()
        <= VECTOR_TOLERANCE
}

/// A line: a point and a direction, unbounded.
#[derive(Clone, Copy)]
struct Line {
    point: V3,
    dir: V3,
}

impl Line {
    fn at(&self, t: f64) -> V3 {
        [
            self.dir[0] * t + self.point[0],
            self.dir[1] * t + self.point[1],
            self.dir[2] * t + self.point[2],
        ]
    }

    fn closest(&self, x: V3) -> V3 {
        let (p, d) = (self.point, self.dir);
        let t = if is_zero(d) {
            0.0
        } else {
            ((d[1] * (x[1] - p[1]) + d[0] * (x[0] - p[0])) + d[2] * (x[2] - p[2]))
                / ((d[1] * d[1] + d[0] * d[0]) + d[2] * d[2])
        };
        self.at(t)
    }

    fn is_on(&self, x: V3) -> bool {
        within(x, self.closest(x), POINT_TOLERANCE)
    }

    /// Whether the line lies in z = 0 by its stored point and direction.
    fn flat(&self) -> bool {
        self.point[2] == 0.0 && self.dir[2] == 0.0
    }
}

/// Where two lines meet, when they are not parallel and the point found lies on both.
fn intersect(a: &Line, b: &Line) -> Option<V3> {
    let (p, q, u, v) = (a.point, b.point, a.dir, b.dir);
    if parallel(u, v) {
        // Parallel lines meet only by overlapping; two perpendicular bisectors of chords
        // of one circle that overlap give no single centre, and the caller falls back.
        return None;
    }
    let cx = (u[1] * v[2] - u[2] * v[1]).abs();
    let cy = v[0] * u[2] - u[0] * v[2];
    let cz = (u[0] * v[1] - v[0] * u[1]).abs();
    let (i, j) = if cx < cy.abs() {
        if cz <= cy.abs() { (2, 0) } else { (0, 1) }
    } else if cz <= cx {
        (1, 2)
    } else {
        (0, 1)
    };
    let t = ((p[i] - q[i]) * u[j] - (p[j] - q[j]) * u[i]) / (u[j] * v[i] - u[i] * v[j]);
    let c = b.at(t);
    // The library checks the point against `b` only by its bounds, which an unbounded line
    // always passes, and against `a` only when the two lines are not both in z = 0.
    if !(a.flat() && b.flat()) && !a.is_on(c) {
        return None;
    }
    Some(c)
}

/// The plane through `origin` with `normal`, as the geometry library sets it: its first
/// axis perpendicular to the normal, its second the normal across the first.
fn plane_axes(normal: V3) -> (V3, V3) {
    let u = perpendicular(normal);
    let u = scaled_unit(u, length_yxz(u));
    let v = [
        normal[1] * u[2] - normal[2] * u[1],
        u[0] * normal[2] - normal[0] * u[2],
        normal[0] * u[1] - u[0] * normal[1],
    ];
    let v = scaled_unit(v, length_yxz(v));
    (u, v)
}

/// Where `line` crosses the plane through `origin` with `normal`, unless it runs along it.
fn cross_plane(origin: V3, normal: V3, line: &Line) -> Option<V3> {
    let (u, v) = plane_axes(normal);
    let n = [
        u[1] * v[2] - u[2] * v[1],
        u[2] * v[0] - u[0] * v[2],
        u[0] * v[1] - u[1] * v[0],
    ];
    // Whether the line runs along the plane: the plane's unit normal and the line's unit
    // direction perpendicular within the vector tolerance.
    let normal_unit = scaled_unit(n, length_yxz(n));
    let along = scaled_unit(line.dir, length_xyz(line.dir));
    let (a, b) = (
        scaled_unit(normal_unit, length_yxz(normal_unit)),
        scaled_unit(along, length_yxz(along)),
    );
    if ((b[1] * a[1] + b[0] * a[0]) + b[2] * a[2]).abs() <= VECTOR_TOLERANCE {
        return None;
    }
    let d = scaled_unit(line.dir, length_yxz(line.dir));
    let l = line.point;
    let t = (((origin[1] - l[1]) * n[1] + (origin[0] - l[0]) * n[0]) + (origin[2] - l[2]) * n[2])
        / ((n[1] * d[1] + n[0] * d[0]) + n[2] * d[2]);
    Some([d[0] * t + l[0], d[1] * t + l[1], d[2] * t + l[2]])
}

/// The point on `a` closest to `b`, for two lines that are not parallel: where `a` crosses
/// the plane through `b` that holds the common perpendicular. When that point cannot be
/// confirmed the result is `a`'s own point, as for lines without boundary points.
fn closest_to_line(a: &Line, b: &Line) -> V3 {
    let (u, v) = (a.dir, b.dir);
    let c = [
        v[2] * u[1] - v[1] * u[2],
        v[0] * u[2] - v[2] * u[0],
        v[1] * u[0] - v[0] * u[1],
    ];
    let unit60 = |x: V3, l: f64| {
        if 1e-60 < l {
            let r = 1.0 / l;
            [x[0] * r, x[1] * r, x[2] * r]
        } else {
            x
        }
    };
    let n1 = [
        v[1] * c[2] - v[2] * c[1],
        v[2] * c[0] - v[0] * c[2],
        v[0] * c[1] - v[1] * c[0],
    ];
    let n1 = unit60(n1, length_xyz(n1));
    let n2 = [
        u[1] * c[2] - u[2] * c[1],
        u[2] * c[0] - u[0] * c[2],
        c[1] * u[0] - c[0] * u[1],
    ];
    let n2 = unit60(n2, length_yxz(n2));
    // The point on `b` is found too, but for unbounded lines the library's only checks on
    // the two points are its bounds tests, which always pass: the result is the point on
    // `a`, left at the origin when the plane crossing was not found.
    let _ = (n2, cross_plane(a.point, n2, b));
    cross_plane(b.point, n1, a).unwrap_or([0.0; 3])
}

/// An angle into the range the geometry library evaluates in.
fn wrap(mut u: f64) -> f64 {
    if 176.0 < u.abs() {
        u %= TURN;
    }
    while 6.183185307179587 <= u {
        u -= TURN;
    }
    while u < -0.1 {
        u += TURN;
    }
    u
}

impl GeArc {
    /// The point at angle `u`.
    pub(crate) fn point(&self, u: f64) -> V3 {
        let u = wrap(u + 0.0);
        let co = cos(u) * self.major_radius;
        let si = sin(u) * self.minor_radius;
        let (c, a, b) = (self.center, self.major, self.minor);
        [
            co * a[0] + c[0] + si * b[0],
            co * a[1] + c[1] + si * b[1],
            co * a[2] + c[2] + si * b[2],
        ]
    }

    /// The normal: the major axis across the minor.
    pub(crate) fn normal(&self) -> V3 {
        let (a, b) = (self.major, self.minor);
        [
            a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0],
        ]
    }

    /// Whether the arc sweeps more than three quarters of a turn with its ends within the
    /// point tolerance.
    pub(crate) fn is_closed(&self) -> bool {
        CLOSING_SWEEP < self.end - self.start
            && within(
                self.point(self.start),
                self.point(self.end),
                POINT_TOLERANCE,
            )
    }

    /// The arc of centre `center` in the plane of `normal`, from `reference` at angle zero,
    /// of `radius` and angles `start` to `end` (the end lifted by whole turns to at least
    /// the start).
    pub(crate) fn from_frame(
        center: V3,
        normal: V3,
        reference: V3,
        radius: f64,
        start: f64,
        end: f64,
    ) -> Self {
        let (n, r) = (normal, reference);
        let minor = [
            r[2] * n[1] - n[2] * r[1],
            n[2] * r[0] - r[2] * n[0],
            n[0] * r[1] - r[0] * n[1],
        ];
        let major = scaled_unit(r, length_yxz(r));
        let minor = scaled_unit(minor, length_yxz(minor));
        let mut end = end;
        while end < start {
            end += TURN;
        }
        GeArc {
            center,
            major,
            minor,
            major_radius: radius.abs(),
            minor_radius: radius.abs(),
            start,
            end,
        }
    }

    /// The arc through three points.
    pub(crate) fn through(p1: V3, p2: V3, p3: V3) -> Self {
        let (d12, d23, d13) = (sub(p2, p1), sub(p3, p2), sub(p3, p1));
        let n = [
            d13[2] * d12[1] - d13[1] * d12[2],
            d13[0] * d12[2] - d13[2] * d12[0],
            d13[1] * d12[0] - d13[0] * d12[1],
        ];
        let l = length_xyz(n);
        if VECTOR_TOLERANCE < l {
            let r = 1.0 / l;
            return Self::through_plane(p1, p2, p3, d12, d23, d13, [n[0] * r, n[1] * r, n[2] * r]);
        }
        Self::collinear(p1, p2, p3, d12, d23, d13)
    }

    /// Three points in the plane of unit normal `n`.
    fn through_plane(p1: V3, p2: V3, p3: V3, d12: V3, d23: V3, d13: V3, n: V3) -> Self {
        let a = [
            d12[2] * n[1] - d12[1] * n[2],
            d12[0] * n[2] - d12[2] * n[0],
            d12[1] * n[0] - d12[0] * n[1],
        ];
        let b = [
            d23[2] * n[1] - d23[1] * n[2],
            d23[0] * n[2] - d23[2] * n[0],
            d23[1] * n[0] - d23[0] * n[1],
        ];
        let first = Line {
            point: [
                0.5 * d12[0] + p1[0],
                0.5 * d12[1] + p1[1],
                0.5 * d12[2] + p1[2],
            ],
            dir: a,
        };
        let second = Line {
            point: [
                0.5 * d23[0] + p2[0],
                0.5 * d23[1] + p2[1],
                0.5 * d23[2] + p2[2],
            ],
            dir: b,
        };
        let center = if !is_zero(a) && !is_zero(b) {
            intersect(&first, &second)
        } else {
            None
        }
        .or_else(|| {
            (!is_zero(a) && !is_zero(b) && !parallel(a, b))
                .then(|| closest_to_line(&first, &second))
        });
        let Some(c) = center else {
            return Self::half_turn(p1, d13, n);
        };
        let w = sub(p1, c);
        let radius = length_yxz(w);
        let u = scaled_unit(w, length_yxz(w));
        let minor = [
            n[1] * u[2] - n[2] * u[1],
            n[2] * u[0] - n[0] * u[2],
            n[0] * u[1] - n[1] * u[0],
        ];
        let v = sub(p3, c);
        let cz = v[1] * u[0] - u[1] * v[0];
        let cy = v[0] * u[2] - v[2] * u[0];
        let cx = v[2] * u[1] - v[1] * u[2];
        let sweep_sin = ((cx * cx + cy * cy) + cz * cz).sqrt();
        let dot = (v[1] * u[1] + v[0] * u[0]) + v[2] * u[2];
        let mut end = atan2(sweep_sin, dot).abs();
        if (cx * n[0] + cy * n[1]) + cz * n[2] < 0.0 {
            end = TURN - end;
        }
        let mut arc = GeArc {
            center: c,
            major: u,
            minor,
            major_radius: radius,
            minor_radius: radius,
            start: 0.0,
            end,
        };
        if (end - HALF_TURN).abs() < 1e-6 && within(p3, arc.point(HALF_TURN), POINT_TOLERANCE) {
            arc.end = HALF_TURN;
        }
        if arc.is_closed() {
            if 0.01 < arc.start {
                arc.start -= TURN;
            }
            arc.end = arc.start + TURN;
        } else {
            while arc.end < 0.0 {
                arc.end += TURN;
            }
            while TURN < arc.end {
                arc.end -= TURN;
            }
            if arc.end < arc.start {
                arc.start -= TURN;
            }
        }
        arc
    }

    /// Three points on a line, or two of them the same point.
    fn collinear(p1: V3, p2: V3, p3: V3, d12: V3, d23: V3, d13: V3) -> Self {
        let up = [0.0, 0.0, 1.0];
        let l12 = length_yxz(d12);
        let l13 = length_yxz(d13);
        if l12 <= POINT_TOLERANCE || l13 <= POINT_TOLERANCE {
            return Self::half_turn(p1, d13, up);
        }
        let a = scaled_unit(d12, l12);
        let b = scaled_unit(d13, l13);
        let n = [
            b[2] * a[1] - b[1] * a[2],
            b[0] * a[2] - b[2] * a[0],
            b[1] * a[0] - b[0] * a[1],
        ];
        if VECTOR_TOLERANCE <= length_xyz(n) {
            return Self::through_plane(p1, p2, p3, d12, d23, d13, n);
        }
        if ((a[1] * 0.0 + a[0] * 0.0) + a[2]).abs() <= VECTOR_TOLERANCE {
            return Self::half_turn(p1, b, up);
        }
        let o = perpendicular(a);
        let o = scaled_unit(o, length_yxz(o));
        Self::half_turn(p1, b, o)
    }

    /// The half turn from `p1` along `w`, of half `w`'s length, in the plane of `n`.
    fn half_turn(p1: V3, w: V3, n: V3) -> Self {
        let lw = length_yxz(w);
        let radius = lw * 0.5;
        let u = scaled_unit(w, lw);
        let minor = [
            u[1] * n[2] - u[2] * n[1],
            u[2] * n[0] - u[0] * n[2],
            u[0] * n[1] - u[1] * n[0],
        ];
        GeArc {
            center: [
                radius * u[0] + p1[0],
                radius * u[1] + p1[1],
                radius * u[2] + p1[2],
            ],
            major: u,
            minor,
            major_radius: radius,
            minor_radius: 0.0,
            start: 0.0,
            end: HALF_TURN,
        }
    }

    /// The drawing entity the arc becomes: a circle when its ends meet, otherwise an arc
    /// with its angles measured from the arbitrary axis of its normal.
    pub(crate) fn drawing(&self) -> DrawingArc {
        if self.is_closed() {
            return DrawingArc::Circle {
                center: self.center,
                radius: self.major_radius,
            };
        }
        let n = self.normal();
        let axis = perpendicular(n);
        let offset = if within(axis, self.major, VECTOR_TOLERANCE) {
            0.0
        } else {
            angle_about(axis, self.major, n)
        };
        DrawingArc::Arc {
            center: self.center,
            radius: self.major_radius,
            start: (0.0 + self.start) + offset,
            end: (0.0 + self.end) + offset,
        }
    }
}

/// The angle from `a` to `b` about `about`, in `[0, 2π)`.
fn angle_about(a: V3, b: V3, about: V3) -> f64 {
    let cx = a[1] * b[2] - a[2] * b[1];
    let cy = b[0] * a[2] - a[0] * b[2];
    let cz = a[0] * b[1] - b[0] * a[1];
    let s = ((cy * cy + cx * cx) + cz * cz).sqrt();
    let angle = atan2(s, (a[0] * b[0] + b[1] * a[1]) + a[2] * b[2]).abs();
    if (cy * about[1] + cx * about[0]) + cz * about[2] < 0.0 {
        TURN - angle
    } else {
        angle
    }
}

/// The drawing entity for a closed edge on the modeler circle of centre `center` and
/// major axis `major` about +Z over `lo` to `hi`, with `on_circle` the modeler's point at
/// an angle.
pub(crate) fn closed_edge(
    center: V3,
    major: V3,
    lo: f64,
    hi: f64,
    on_circle: impl Fn(f64) -> V3,
) -> DrawingArc {
    let ge = if hi - lo <= TURN - ANGLE_TOLERANCE {
        GeArc::through(on_circle(lo), on_circle((hi + lo) * 0.5), on_circle(hi))
    } else {
        let unit = |v: V3| {
            let l = length_xyz(v);
            if VECTOR_TOLERANCE < l {
                let r = 1.0 / l;
                [v[0] * r, v[1] * r, v[2] * r]
            } else {
                v
            }
        };
        let radius = ((major[0] * major[0] + major[1] * major[1]) + major[2] * major[2]).sqrt();
        GeArc::from_frame(center, unit([0.0, 0.0, 1.0]), unit(major), radius, lo, hi)
    };
    ge.drawing()
}

#[cfg(test)]
mod tests {
    use super::{DrawingArc, GeArc};

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    /// Every recorded three-point arc gives the geometry library's centre, normal,
    /// reference axis, radius and angles to the bit, and the drawing arc or circle it
    /// became.
    #[test]
    fn recorded_three_point_arcs() {
        let text = include_str!("export2d_closed_arc_vectors.txt");
        let mut cases = 0;
        for line in text.lines().filter(|l| !l.starts_with('#')) {
            let w: Vec<&str> = line.split(' ').collect();
            assert_eq!(w[0], "T");
            let v: Vec<f64> = w[1..22].iter().map(|s| hex(s)).collect();
            let g = GeArc::through([v[0], v[1], v[2]], [v[3], v[4], v[5]], [v[6], v[7], v[8]]);
            let bits = |a: &[f64]| a.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
            assert_eq!(bits(&g.center), bits(&v[9..12]), "centre of {line}");
            assert_eq!(bits(&g.normal()), bits(&v[12..15]), "normal of {line}");
            assert_eq!(bits(&g.major), bits(&v[15..18]), "axis of {line}");
            assert_eq!(
                bits(&[g.major_radius, g.start, g.end]),
                bits(&v[18..21]),
                "radius and angles of {line}"
            );
            let want: Vec<f64> = w[23..].iter().map(|s| hex(s)).collect();
            match (w[22], g.drawing()) {
                (
                    "A",
                    DrawingArc::Arc {
                        center,
                        radius,
                        start,
                        end,
                    },
                ) => {
                    let got = [center[0], center[1], center[2], radius, start, end];
                    assert_eq!(bits(&got), bits(&want), "drawing arc of {line}");
                }
                ("C", DrawingArc::Circle { center, radius }) => {
                    let got = [center[0], center[1], center[2], radius];
                    assert_eq!(bits(&got), bits(&want), "drawing circle of {line}");
                }
                (k, d) => panic!("{line}: recorded {k}, got {d:?}"),
            }
            cases += 1;
        }
        assert_eq!(cases, 2425);
    }
}
