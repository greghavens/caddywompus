//! The spline the drawing library makes of a circular arc, as its conversion of an arc entity
//! to a spline builds it: the arc is taken as an ellipse whose major axis is the radius along
//! the normal's perpendicular vector, and the geometry library's rational quadratic of that
//! elliptical arc is the spline.
//!
//! The quadratic covers the sweep in one to four equal spans (more than a quarter, half and
//! three quarters of a turn give two, three and four), starting from the unit arc's first
//! point and turning each later point two places on by the span angle; the weights are one at
//! the span ends and the cosine of half the span angle between. The unit arc is then carried
//! to the arc's frame: each control point is divided by its weight, transformed and multiplied
//! by its weight again, so the points read back here are those divided once more.

use crate::spline_out::{V3, cross, length, normalize, ortho};
use cw_math::libm::{cos, sin, tan};

/// A full turn, as the drawing library writes it.
pub const TURN: f64 = std::f64::consts::TAU;

/// The drawing library's reduction of an angle to `[0, 2π)`: the fraction of a turn it is,
/// times a turn, lifted by a turn when negative (or set to zero when within `1e-15` of it), and
/// lowered by a turn when it reaches one.
#[must_use]
pub fn normalized_angle(a: f64) -> f64 {
    let mut d = 0.0;
    if a - 1.0 != a {
        d = a / TURN;
    }
    let mut d = (d - d.trunc()) * TURN;
    if d < 0.0 {
        if d.abs() < 1e-15 {
            d = 0.0;
        }
        if d < 0.0 {
            d += TURN;
        }
    }
    if TURN <= d {
        d += -TURN;
    }
    d
}

/// A rational spline: its control points (divided by their weights), weights and knots.
#[derive(Clone, Debug, PartialEq)]
pub struct ArcSpline {
    /// The control points.
    pub points: Vec<V3>,
    /// The control points as the curve stores them, multiplied by their weights.
    pub stored: Vec<V3>,
    /// The weights.
    pub weights: Vec<f64>,
    /// The knots, in angle.
    pub knots: Vec<f64>,
}

/// The geometry library's rational quadratic of the unit circle from angle `s` to `e`: its
/// control points multiplied by their weights, the weights and the knots.
#[must_use]
pub fn unit_arc(s: f64, e: f64) -> (Vec<V3>, Vec<f64>, Vec<f64>) {
    let sweep = e - s;
    let spans: usize = if std::f64::consts::FRAC_PI_2 < sweep {
        if std::f64::consts::PI < sweep {
            if 4.71238898038469 < sweep { 4 } else { 3 }
        } else {
            2
        }
    } else {
        1
    };
    let count = 2 * spans + 1;
    let step = sweep / spans as f64;
    let mut knots = vec![0.0; 2 * spans + 4];
    knots[0] = s;
    knots[1] = s;
    knots[2] = s;
    knots[2 * spans + 1] = e;
    knots[2 * spans + 2] = e;
    knots[2 * spans + 3] = e;
    let mut at = s;
    let mut i = 3;
    while i < count {
        at += step;
        knots[i] = at;
        knots[i + 1] = at;
        i += 2;
    }
    let (c0, s0) = (cos(s), sin(s));
    let mut points = vec![[0.0; 3]; count];
    let mut weights = vec![0.0; count];
    points[0] = [c0, s0, 0.0];
    weights[0] = 1.0;
    let half_cos = cos(step * 0.5);
    let half_tan = tan(step * 0.5);
    weights[1] = half_cos;
    points[1] = [
        half_cos * c0 - half_tan * half_cos * s0,
        half_cos * s0 + half_tan * half_cos * c0,
        0.0,
    ];
    let (cs, ss) = (cos(step), sin(step));
    for j in 2..count {
        let [x, y, _] = points[j - 2];
        points[j] = [cs * x - ss * y, ss * x + cs * y, 0.0];
        weights[j] = weights[j - 2];
    }
    (points, weights, knots)
}

/// The spline the drawing library makes of the arc with world centre `centre`, unit normal
/// `normal`, `radius` and stored angles `start` and `end` (each already in `[0, 2π)`); `None`
/// where it refuses, when the radius taken as an angle (plus `1e-6`) comes within `2e-6` of a
/// whole number of turns.
#[must_use]
pub fn arc_spline(centre: V3, normal: V3, radius: f64, start: f64, end: f64) -> Option<ArcSpline> {
    if normalized_angle((radius - 0.0) + 1e-6) < 2e-6 {
        return None;
    }
    let mut end = end;
    while end < start {
        end += TURN;
    }
    let p = normalize(ortho(normal));
    let major = [radius * p[0], radius * p[1], radius * p[2]];
    let r = length(major);
    let u = [major[0] / r, major[1] / r, major[2] / r];
    let minor = cross(normal, u);
    // The elliptical arc keeps both axes made unit vectors again, by the reciprocal of
    // their lengths.
    let unit = |v: V3| {
        let l = (v[1] * v[1] + v[0] * v[0] + v[2] * v[2]).sqrt();
        if 1e-12 < l {
            let k = 1.0 / l;
            [v[0] * k, v[1] * k, v[2] * k]
        } else {
            v
        }
    };
    let (u, minor) = (unit(u), unit(minor));
    let (points, weights, knots) = unit_arc(start, end);
    // The frame's third column, the major axis crossed with the minor one.
    let z = [
        u[1] * minor[2] - u[2] * minor[1],
        u[2] * minor[0] - u[0] * minor[2],
        u[0] * minor[1] - u[1] * minor[0],
    ];
    let rows = [
        [u[0] * r, minor[0] * r, z[0], centre[0]],
        [u[1] * r, minor[1] * r, z[1], centre[1]],
        [u[2] * r, minor[2] * r, z[2], centre[2]],
    ];
    let stored: Vec<V3> = points
        .iter()
        .zip(&weights)
        .map(|(q, &w)| {
            let q = [q[0] / w, q[1] / w, q[2] / w];
            let t = rows.map(|m| ((m[1] * q[1] + m[0] * q[0]) + m[2] * q[2]) + m[3]);
            t.map(|v| v * w)
        })
        .collect();
    let points = stored
        .iter()
        .zip(&weights)
        .map(|(t, &w)| t.map(|v| v / w))
        .collect();
    Some(ArcSpline {
        points,
        stored,
        weights,
        knots,
    })
}

#[cfg(test)]
mod tests {
    use super::arc_spline;

    /// Radii near whole turns (as the reference library's conversion was recorded on them):
    /// the radius's bits, the arc's normal along z, and whether the conversion refused.
    const REFUSALS: &[(u64, f64, bool)] = &[
        (0x401921fa47d4b30c, 1.0, false),
        (0x401921fa6962a24e, 1.0, false),
        (0x401921fa8af0918f, 1.0, false),
        (0x401921faac7e80d1, 1.0, false),
        (0x401921face0c7012, 1.0, false),
        (0x401921fb0a7251ee, 1.0, false),
        (0x401921fb11284e95, 1.0, true),
        (0x401921fb17de4b3c, 1.0, true),
        (0x401921fb32b63dd6, 1.0, true),
        (0x401921fb4d8e3071, 1.0, true),
        (0x401921fb54442d18, 1.0, true),
        (0x401921fb75d21c59, 1.0, true),
        (0x401921fb97600b9b, 1.0, false),
        (0x401921fbda7bea1e, 1.0, false),
        (0x402921face0c7013, 1.0, false),
        (0x402921faded367b3, 1.0, false),
        (0x402921faef9a5f54, 1.0, false),
        (0x402921fb006156f5, 1.0, false),
        (0x402921fb11284e96, 1.0, false),
        (0x402921fb2f5b3f84, 1.0, false),
        (0x402921fb32b63dd7, 1.0, true),
        (0x402921fb36113c2a, 1.0, true),
        (0x402921fb437d3578, 1.0, true),
        (0x402921fb50e92ec5, 1.0, true),
        (0x402921fb54442d18, 1.0, true),
        (0x402921fb650b24b9, 1.0, true),
        (0x402921fb75d21c5a, 1.0, false),
        (0x402921fb97600b9b, 1.0, false),
        (0x4032d97c3c17434f, 1.0, false),
        (0x4032d97c447abf1f, 1.0, false),
        (0x4032d97c4cde3af0, 1.0, false),
        (0x4032d97c5541b6c0, 1.0, false),
        (0x4032d97c5da53290, 1.0, false),
        (0x4032d97c6cbeab07, 1.0, false),
        (0x4032d97c6e6c2a31, 1.0, true),
        (0x4032d97c7019a95b, 1.0, true),
        (0x4032d97c76cfa601, 1.0, true),
        (0x4032d97c7d85a2a8, 1.0, true),
        (0x4032d97c7f3321d2, 1.0, true),
        (0x4032d97c87969da2, 1.0, true),
        (0x4032d97c8ffa1972, 1.0, true),
        (0x4032d97ca0c11113, 1.0, false),
        (0x4045fdbbc82db834, 1.0, false),
        (0x4045fdbbcc5f761c, 1.0, false),
        (0x4045fdbbd0913404, 1.0, false),
        (0x4045fdbbd4c2f1ec, 1.0, false),
        (0x4045fdbbd8f4afd5, 1.0, false),
        (0x4045fdbbe0816c10, 1.0, false),
        (0x4045fdbbe1582ba5, 1.0, true),
        (0x4045fdbbe22eeb3a, 1.0, true),
        (0x4045fdbbe589e98d, 1.0, true),
        (0x4045fdbbe8e4e7e1, 1.0, true),
        (0x4045fdbbe9bba775, 1.0, true),
        (0x4045fdbbeded655e, 1.0, true),
        (0x4045fdbbf21f2346, 1.0, false),
        (0x4045fdbbfa829f16, 1.0, false),
        (0x401921fb54442d18, 1.0, true),
        (0x402921fb54442d18, 1.0, true),
        (0x3eb0c6f7a0b5ed8d, 1.0, false),
        (0x3fe0000000000000, 1.0, false),
        (0x401921fb53c8d4f1, 1.0, true),
        (0x401921fa47d4b30c, -1.0, false),
        (0x401921fa6962a24e, -1.0, false),
        (0x401921fa8af0918f, -1.0, false),
        (0x401921faac7e80d1, -1.0, false),
        (0x401921face0c7012, -1.0, false),
        (0x401921fb0a7251ee, -1.0, false),
        (0x401921fb11284e95, -1.0, true),
        (0x401921fb17de4b3c, -1.0, true),
        (0x401921fb32b63dd6, -1.0, true),
        (0x401921fb4d8e3071, -1.0, true),
        (0x401921fb54442d18, -1.0, true),
        (0x401921fb75d21c59, -1.0, true),
        (0x401921fb97600b9b, -1.0, false),
        (0x401921fbda7bea1e, -1.0, false),
    ];

    #[test]
    fn radius_taken_as_an_angle_refuses_as_recorded() {
        for &(bits, nz, refused) in REFUSALS {
            let radius = f64::from_bits(bits);
            let centre = if nz > 0.0 {
                [1.0, 2.0, 0.0]
            } else {
                [1.0, 2.0, 3.0]
            };
            let got = arc_spline(centre, [0.0, 0.0, nz], radius, 0.3, 2.1);
            assert_eq!(got.is_none(), refused, "radius {radius:e}, normal z {nz}");
        }
    }
}
