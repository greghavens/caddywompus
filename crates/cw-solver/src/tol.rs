//! `VCSMathTol`: the tolerance predicate family.
//!
//! Exports verified: `setTol`, `linTol`, `angTol`, `isEqual`, `isMultipleOf`, `angle0`,
//! `angle90`, `angle0Or180`. The tolerance values themselves are settable; the defaults are
//! verified (U-TOL-1, resolved): the library's tolerance template initialises the linear
//! tolerance to `1e-5` and the angular tolerance to `1e-4` (storage and provenance:
//! registry §11; see `UNCERTAIN.md`).

/// Linear tolerance (distance comparisons).
#[derive(Clone, Copy, Debug)]
pub struct VcsMathTol {
    lin: f64,
    ang: f64,
}

impl Default for VcsMathTol {
    fn default() -> Self {
        // U-TOL-1 (resolved): the library's tolerance template initialises the linear
        // tolerance (read by `linTol`) to 1e-5 and the angular tolerance (read by
        // `angTol`) to 1e-4; the template's internal writer path is verified
        // (template/getter addresses, slot offsets and write-path mechanism: private
        // registry §11).
        Self {
            lin: 1e-5,
            ang: 1e-4,
        }
    }
}

impl VcsMathTol {
    /// `setTol`: sets both tolerances.
    pub fn set_tol(&mut self, lin: f64, ang: f64) {
        self.lin = lin;
        self.ang = ang;
    }

    /// `linTol` getter.
    #[must_use]
    pub fn lin_tol(&self) -> f64 {
        self.lin
    }

    /// `angTol` getter.
    #[must_use]
    pub fn ang_tol(&self) -> f64 {
        self.ang
    }

    /// `isEqual`: linear comparison within `lin`, angular within `ang`.
    ///
    /// Verified boundary (`VCSMathTol::isEqual`, two-argument overload): the difference must
    /// be strictly inside the tolerance — `|a − b| < tol`, exactly `tol` is not equal.
    #[must_use]
    pub fn is_equal(&self, a: f64, b: f64, angular: bool) -> bool {
        let tol = if angular { self.ang } else { self.lin };
        (a - b).abs() < tol
    }

    /// `isMultipleOf`: true when `value` is an integer multiple of `step` within tolerance.
    ///
    /// Verified boundary (`VCSMathTol::isMultipleOf`): the predicate is true exactly when the
    /// distance to the nearest multiple of `step` is strictly inside `tol` — exactly `tol`
    /// away is not a multiple. The native computation structure (modulo reduction and
    /// two-end tests): private registry §11. The verified kernel selects the angular
    /// tolerance for a flagged call; this entry uses the linear one.
    #[must_use]
    pub fn is_multiple_of(&self, value: f64, step: f64) -> bool {
        if step == 0.0 {
            return value == 0.0;
        }
        // Rust `%` on f64 matches C `fmod`: sign of the dividend, magnitude < |step|.
        let f = value % step;
        f.abs() < self.lin || (f.abs() - step.abs()).abs() < self.lin
    }

    /// `angle0`: angle equal to 0 (mod 2π) within `ang`.
    #[must_use]
    pub fn angle0(&self, angle: f64) -> bool {
        self.angle_near_multiple(angle, 2.0 * std::f64::consts::PI)
    }

    /// `angle90`: angle a multiple of π/2 (0, π/2, π, …) within `ang`.
    ///
    /// Verified boundary (`VCSMathTol::angle90`): the predicate is true when the distance
    /// to the nearest multiple of π/2 is strictly inside `ang` (0 and π ARE multiples of
    /// π/2). The native computation structure (modulo reduction and two-end tests):
    /// private registry §11.
    #[must_use]
    pub fn angle90(&self, angle: f64) -> bool {
        self.angle_near_multiple(angle, std::f64::consts::FRAC_PI_2)
    }

    /// `angle0Or180`: angle equal to 0 or π (mod π) within `ang` — collinear directions.
    #[must_use]
    pub fn angle0_or_180(&self, angle: f64) -> bool {
        self.angle_near_multiple(angle, std::f64::consts::PI)
    }

    /// Verified shape shared by `angle0`/`angle0Or180`/`angle90`: true when the
    /// distance to the nearer end of the period is strictly inside `ang`. The native
    /// computation structure (`fmod` reduction and two-end tests): private registry §11.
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
        let mut t = VcsMathTol::default();
        t.set_tol(1e-3, 1e-6);
        assert!(t.is_equal(1.0, 1.0 + 5e-4, false));
        assert!(!t.is_equal(1.0, 1.0 + 5e-4, true));
        assert!(t.is_equal(1.0, 1.0 + 5e-7, true));
    }

    #[test]
    fn equal_boundary_is_strict() {
        // F10: verified `isEqual` boundary — exactly the tolerance is NOT equal.
        let t = VcsMathTol::default();
        let tol = t.lin_tol();
        assert!(!t.is_equal(0.0, tol, false));
        assert!(!t.is_equal(0.0, -tol, false));
        assert!(t.is_equal(0.0, tol * 0.999, false));
    }

    #[test]
    fn multiple_of_respects_tolerance() {
        let t = VcsMathTol::default();
        assert!(t.is_multiple_of(6.0, 3.0));
        assert!(t.is_multiple_of(3.0 + 1e-9, 3.0));
        assert!(t.is_multiple_of(-3.0 + 1e-9, 3.0));
        assert!(!t.is_multiple_of(4.0, 3.0));
        assert!(t.is_multiple_of(0.0, 0.0));
    }

    #[test]
    fn multiple_of_boundary_is_strict() {
        // F10: false only when BOTH ends are at least tol away; exactly tol -> false.
        // Step 1.0 keeps the fmod remainder exactly representable.
        let t = VcsMathTol::default();
        let tol = t.lin_tol();
        assert!(!t.is_multiple_of(tol, 1.0));
        assert!(!t.is_multiple_of(-tol, 1.0));
        assert!(t.is_multiple_of(tol * 0.5, 1.0));
    }

    #[test]
    fn angle_predicates() {
        let t = VcsMathTol::default();
        let pi = std::f64::consts::PI;
        assert!(t.angle0(0.0));
        assert!(t.angle0(2.0 * pi));
        assert!(t.angle0(-2.0 * pi));
        assert!(!t.angle0(pi));
        // F10: angle90 tests multiples of π/2 — 0 and π ARE multiples.
        assert!(t.angle90(0.0));
        assert!(t.angle90(pi / 2.0));
        assert!(t.angle90(pi));
        assert!(t.angle90(-pi / 2.0));
        assert!(t.angle90(3.0 * pi / 2.0));
        assert!(!t.angle90(pi / 4.0));
        assert!(t.angle0_or_180(0.0));
        assert!(t.angle0_or_180(pi));
        assert!(t.angle0_or_180(-pi));
        assert!(!t.angle0_or_180(pi / 2.0));
    }

    #[test]
    fn angle_predicates_boundary_is_strict() {
        // F10: exactly the angular tolerance at either end of the period is NOT inside.
        // The inputs keep the fmod remainder exactly representable.
        let t = VcsMathTol::default();
        let ang = t.ang_tol();
        assert!(!t.angle0(ang));
        assert!(t.angle0(ang * 0.5));
        assert!(!t.angle0_or_180(ang));
        assert!(t.angle0_or_180(-ang * 0.5));
        assert!(!t.angle90(ang));
        assert!(t.angle90(std::f64::consts::FRAC_PI_2));
    }
}
