//! [`Tolerances`]: the tolerance predicate family.
//!
//! Operations: set both tolerances, read the linear and angular tolerance, equality within
//! tolerance, multiple-of within tolerance, and the angle predicates (zero, multiple of a
//! right angle, zero or a half turn). The tolerance values themselves are settable; the
//! defaults are checked (U-TOL-1, resolved): the linear tolerance starts at `1e-5` and the
//! angular tolerance at `1e-4` (see `UNCERTAIN.md`).

/// Linear tolerance (distance comparisons).
#[derive(Clone, Copy, Debug)]
pub struct Tolerances {
    lin: f64,
    ang: f64,
}

impl Default for Tolerances {
    fn default() -> Self {
        // U-TOL-1 (resolved): the linear tolerance starts at 1e-5 and the angular
        // tolerance at 1e-4.
        Self {
            lin: 1e-5,
            ang: 1e-4,
        }
    }
}

impl Tolerances {
    /// Sets both tolerances.
    pub fn set_tolerances(&mut self, lin: f64, ang: f64) {
        self.lin = lin;
        self.ang = ang;
    }

    /// The linear tolerance.
    #[must_use]
    pub fn linear_tolerance(&self) -> f64 {
        self.lin
    }

    /// The angular tolerance.
    #[must_use]
    pub fn angular_tolerance(&self) -> f64 {
        self.ang
    }

    /// Equality: linear comparison within `lin`, angular within `ang`.
    ///
    /// Checked boundary: the difference must be strictly inside the tolerance —
    /// `|a − b| < tol`, exactly `tol` is not equal.
    #[must_use]
    pub fn approx_eq(&self, a: f64, b: f64, angular: bool) -> bool {
        let tol = if angular { self.ang } else { self.lin };
        (a - b).abs() < tol
    }

    /// True when `value` is an integer multiple of `step` within tolerance.
    ///
    /// Checked boundary: the predicate is true exactly when the distance to the nearest
    /// multiple of `step` is strictly inside `tol` — exactly `tol` away is not a multiple.
    /// This method uses the linear tolerance.
    #[must_use]
    pub fn approx_multiple_of(&self, value: f64, step: f64) -> bool {
        if step == 0.0 {
            return value == 0.0;
        }
        // Rust `%` on f64 matches C `fmod`: sign of the dividend, magnitude < |step|.
        let f = value % step;
        f.abs() < self.lin || (f.abs() - step.abs()).abs() < self.lin
    }

    /// Angle equal to 0 (mod 2π) within `ang`.
    #[must_use]
    pub fn is_zero_angle(&self, angle: f64) -> bool {
        self.angle_near_multiple(angle, 2.0 * std::f64::consts::PI)
    }

    /// Angle a multiple of π/2 (0, π/2, π, …) within `ang`.
    ///
    /// Checked boundary: the predicate is true when the distance to the nearest multiple
    /// of π/2 is strictly inside `ang` (0 and π ARE multiples of π/2).
    #[must_use]
    pub fn is_right_angle_multiple(&self, angle: f64) -> bool {
        self.angle_near_multiple(angle, std::f64::consts::FRAC_PI_2)
    }

    /// Angle equal to 0 or π (mod π) within `ang` — collinear directions.
    #[must_use]
    pub fn is_zero_or_half_turn(&self, angle: f64) -> bool {
        self.angle_near_multiple(angle, std::f64::consts::PI)
    }

    /// Shape shared by [`Self::is_zero_angle`], [`Self::is_zero_or_half_turn`] and [`Self::is_right_angle_multiple`]:
    /// true when the distance to the nearer end of the period is strictly inside `ang`.
    fn angle_near_multiple(&self, angle: f64, period: f64) -> bool {
        let f = angle % period;
        f.abs() < self.ang || (f.abs() - period).abs() < self.ang
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn equal_uses_the_right_tolerance() {
        let mut t = Tolerances::default();
        t.set_tolerances(1e-3, 1e-6);
        assert!(t.approx_eq(1.0, 1.0 + 5e-4, false));
        assert!(!t.approx_eq(1.0, 1.0 + 5e-4, true));
        assert!(t.approx_eq(1.0, 1.0 + 5e-7, true));
    }

    #[test]
    fn equal_boundary_is_strict() {
        // F10: checked equality boundary — exactly the tolerance is NOT equal.
        let t = Tolerances::default();
        let tol = t.linear_tolerance();
        assert!(!t.approx_eq(0.0, tol, false));
        assert!(!t.approx_eq(0.0, -tol, false));
        assert!(t.approx_eq(0.0, tol * 0.999, false));
    }

    #[test]
    fn multiple_of_respects_tolerance() {
        let t = Tolerances::default();
        assert!(t.approx_multiple_of(6.0, 3.0));
        assert!(t.approx_multiple_of(3.0 + 1e-9, 3.0));
        assert!(t.approx_multiple_of(-3.0 + 1e-9, 3.0));
        assert!(!t.approx_multiple_of(4.0, 3.0));
        assert!(t.approx_multiple_of(0.0, 0.0));
    }

    #[test]
    fn multiple_of_boundary_is_strict() {
        // F10: false only when BOTH ends are at least tol away; exactly tol -> false.
        // Step 1.0 keeps the fmod remainder exactly representable.
        let t = Tolerances::default();
        let tol = t.linear_tolerance();
        assert!(!t.approx_multiple_of(tol, 1.0));
        assert!(!t.approx_multiple_of(-tol, 1.0));
        assert!(t.approx_multiple_of(tol * 0.5, 1.0));
    }

    #[test]
    fn angle_predicates() {
        let t = Tolerances::default();
        let pi = std::f64::consts::PI;
        assert!(t.is_zero_angle(0.0));
        assert!(t.is_zero_angle(2.0 * pi));
        assert!(t.is_zero_angle(-2.0 * pi));
        assert!(!t.is_zero_angle(pi));
        // F10: is_right_angle_multiple tests multiples of π/2 — 0 and π ARE multiples.
        assert!(t.is_right_angle_multiple(0.0));
        assert!(t.is_right_angle_multiple(pi / 2.0));
        assert!(t.is_right_angle_multiple(pi));
        assert!(t.is_right_angle_multiple(-pi / 2.0));
        assert!(t.is_right_angle_multiple(3.0 * pi / 2.0));
        assert!(!t.is_right_angle_multiple(pi / 4.0));
        assert!(t.is_zero_or_half_turn(0.0));
        assert!(t.is_zero_or_half_turn(pi));
        assert!(t.is_zero_or_half_turn(-pi));
        assert!(!t.is_zero_or_half_turn(pi / 2.0));
    }

    #[test]
    fn angle_predicates_boundary_is_strict() {
        // F10: exactly the angular tolerance at either end of the period is NOT inside.
        // The inputs keep the fmod remainder exactly representable.
        let t = Tolerances::default();
        let ang = t.angular_tolerance();
        assert!(!t.is_zero_angle(ang));
        assert!(t.is_zero_angle(ang * 0.5));
        assert!(!t.is_zero_or_half_turn(ang));
        assert!(t.is_zero_or_half_turn(-ang * 0.5));
        assert!(!t.is_right_angle_multiple(ang));
        assert!(t.is_right_angle_multiple(std::f64::consts::FRAC_PI_2));
    }
}
