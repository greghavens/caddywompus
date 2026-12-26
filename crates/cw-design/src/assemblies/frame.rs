//! Coordinate frames of joints: an origin and three unit axes (design-structure.md §10).
//!
//! A frame's Z is the primary axis, X the secondary and Y the third (`Y = Z × X`). The
//! secondary axis of a joint geometry is chosen by one rule for every kind of geometry
//! ([`secondary_axis`]).

use crate::properties::solid::{add, cross, dot, norm, scale, sub, unit};
use crate::types::Transform;

/// The tolerance for a direction to count as parallel to another.
const PARALLEL: f64 = 1e-9;

/// An orthonormal frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    /// The origin (cm).
    pub origin: [f64; 3],
    /// The secondary axis.
    pub x: [f64; 3],
    /// The third axis.
    pub y: [f64; 3],
    /// The primary axis.
    pub z: [f64; 3],
}

impl Frame {
    /// The world frame.
    pub const WORLD: Self = Self {
        origin: [0.0; 3],
        x: [1.0, 0.0, 0.0],
        y: [0.0, 1.0, 0.0],
        z: [0.0, 0.0, 1.0],
    };

    /// A frame from an origin, a primary axis and a candidate secondary axis, by the
    /// secondary-axis rule.
    #[must_use]
    pub fn from_z(origin: [f64; 3], z: [f64; 3], candidate: Option<[f64; 3]>) -> Option<Self> {
        let z = unit(z)?;
        let x = secondary_axis(z, candidate);
        Some(Self {
            origin,
            x,
            y: cross(z, x),
            z,
        })
    }

    /// The placement matrix: the axes as columns, the origin as translation.
    #[must_use]
    pub const fn to_transform(&self) -> Transform {
        [
            self.x[0],
            self.y[0],
            self.z[0],
            self.origin[0], //
            self.x[1],
            self.y[1],
            self.z[1],
            self.origin[1], //
            self.x[2],
            self.y[2],
            self.z[2],
            self.origin[2], //
            0.0,
            0.0,
            0.0,
            1.0,
        ]
    }

    /// The frame of a placement matrix (its columns).
    #[must_use]
    pub const fn from_transform(m: &Transform) -> Self {
        Self {
            origin: [m[3], m[7], m[11]],
            x: [m[0], m[4], m[8]],
            y: [m[1], m[5], m[9]],
            z: [m[2], m[6], m[10]],
        }
    }

    /// The frame carried by a placement.
    #[must_use]
    pub fn transformed(&self, m: &Transform) -> Self {
        let v = |a: [f64; 3]| {
            [
                m[0] * a[0] + m[1] * a[1] + m[2] * a[2],
                m[4] * a[0] + m[5] * a[1] + m[6] * a[2],
                m[8] * a[0] + m[9] * a[1] + m[10] * a[2],
            ]
        };
        Self {
            origin: crate::matrix::apply_point(m, self.origin),
            x: v(self.x),
            y: v(self.y),
            z: v(self.z),
        }
    }

    /// The frame rotated about its own axis `axis` (0 X, 1 Y, 2 Z) by `angle`
    /// (right-handed), keeping the origin.
    #[must_use]
    pub fn rotated_about_own(&self, axis: usize, angle: f64) -> Self {
        let (s, c) = angle.sin_cos();
        let rot = |a: [f64; 3], b: [f64; 3]| {
            (
                add(scale(a, c), scale(b, s)),
                add(scale(a, -s), scale(b, c)),
            )
        };
        let mut f = *self;
        match axis {
            0 => (f.y, f.z) = rot(self.y, self.z),
            1 => (f.z, f.x) = rot(self.z, self.x),
            _ => (f.x, f.y) = rot(self.x, self.y),
        }
        f
    }

    /// The frame moved along its own axes.
    #[must_use]
    pub fn offset(&self, dx: f64, dy: f64, dz: f64) -> Self {
        let mut f = *self;
        f.origin = add(
            self.origin,
            add(add(scale(self.x, dx), scale(self.y, dy)), scale(self.z, dz)),
        );
        f
    }

    /// Whether all components are finite.
    #[must_use]
    pub fn is_finite(&self) -> bool {
        [self.origin, self.x, self.y, self.z]
            .iter()
            .all(|v| v.iter().all(|c| c.is_finite()))
    }
}

/// The secondary (X) axis for a primary axis `z` (unit):
///
/// 1. the candidate is the given direction (an X entity), else the component's +X;
/// 2. a zero candidate, or one parallel to Z, falls back to +X, or to +Z when Z itself
///    lies along X;
/// 3. a candidate that is not perpendicular to Z becomes `Z × (Z × candidate)`,
///    normalised (its perpendicular part, reversed).
#[must_use]
pub fn secondary_axis(z: [f64; 3], candidate: Option<[f64; 3]>) -> [f64; 3] {
    let world_x = [1.0, 0.0, 0.0];
    let along_x = norm(cross(z, world_x)) <= PARALLEL;
    let fallback = if along_x { [0.0, 0.0, 1.0] } else { world_x };
    let mut c = candidate.and_then(unit).unwrap_or(world_x);
    if norm(cross(z, c)) <= PARALLEL {
        c = fallback;
    }
    if dot(z, c).abs() <= PARALLEL {
        return c;
    }
    unit(cross(z, cross(z, c))).unwrap_or(fallback)
}

/// The foot of the perpendicular from `p` onto the line through `o` along unit `d`.
#[must_use]
pub fn project_on_line(p: [f64; 3], o: [f64; 3], d: [f64; 3]) -> [f64; 3] {
    add(o, scale(d, dot(sub(p, o), d)))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_secondary_rule_matches_the_box_faces() {
        // Normals ±Y and ±Z give +X; normals ±X give +Z.
        for (z, x) in [
            ([0.0, 1.0, 0.0], [1.0, 0.0, 0.0]),
            ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]),
            ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            ([0.0, 0.0, -1.0], [1.0, 0.0, 0.0]),
            ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
            ([-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        ] {
            assert_eq!(secondary_axis(z, None), x, "{z:?}");
        }
    }

    #[test]
    fn a_slanted_candidate_keeps_its_reversed_perpendicular_part() {
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let x = secondary_axis([0.0, s, s], None);
        // +X is already perpendicular to this Z.
        assert_eq!(x, [1.0, 0.0, 0.0]);
        let z = [0.0, 0.0, 1.0];
        let x = secondary_axis(z, Some([1.0, 1.0, 1.0]));
        let h = std::f64::consts::FRAC_1_SQRT_2;
        assert!((x[0] + h).abs() < 1e-12 && (x[1] + h).abs() < 1e-12 && x[2].abs() < 1e-12);
    }

    #[test]
    fn frames_round_trip_through_matrices() {
        let f = Frame::from_z([1.0, 2.0, 3.0], [0.0, 0.0, 2.0], None).unwrap();
        assert_eq!(Frame::from_transform(&f.to_transform()), f);
        let r = f.rotated_about_own(2, std::f64::consts::FRAC_PI_2);
        assert!((r.x[1] - 1.0).abs() < 1e-12);
        let o = f.offset(1.0, 0.0, 2.0);
        assert_eq!(o.origin, [2.0, 2.0, 5.0]);
    }
}
