//! `VCSMathTol`: the tolerance predicate family.
//!
//! Exports verified: `setTol`, `linTol`, `angTol`, `isEqual`, `isMultipleOf`, `angle0`,
//! `angle90`, `angle0Or180`. The tolerance values themselves are settable; the defaults are
//! registered UNCERTAIN U-TOL-1 (the constructors' literal defaults were not visible in
//! the export table).

/// Linear tolerance (distance comparisons).
#[derive(Clone, Copy, Debug)]
pub struct VcsMathTol {
    lin: f64,
    ang: f64,
}

impl Default for VcsMathTol {
    fn default() -> Self {
        // UNCERTAIN U-TOL-1: Fusion's literal defaults; 1e-7 rad/units is the kernel-typical
        // pair.
        Self {
            lin: 1e-7,
            ang: 1e-7,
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
    #[must_use]
    pub fn is_equal(&self, a: f64, b: f64, angular: bool) -> bool {
        let tol = if angular { self.ang } else { self.lin };
        (a - b).abs() <= tol
    }

    /// `isMultipleOf`: true when `value` is an integer multiple of `step` within tolerance.
    #[must_use]
    pub fn is_multiple_of(&self, value: f64, step: f64) -> bool {
        if step == 0.0 {
            return value == 0.0;
        }
        let n = value / step;
        let r = n.round();
        (n - r).abs() * step.abs() <= self.lin
    }

    /// `angle0`: angle equal to 0 (mod 2π) within `ang`.
    #[must_use]
    pub fn angle0(&self, angle: f64) -> bool {
        self.angle_mod(angle, 0.0)
    }

    /// `angle90`: angle equal to π/2 (mod π, i.e. perpendicular) within `ang`.
    #[must_use]
    pub fn angle90(&self, angle: f64) -> bool {
        // Perpendicularity: angle ≡ π/2 (mod π). Reduce the offset from π/2 into
        // (-π/2, π/2] and compare against the angular tolerance.
        let pi = std::f64::consts::PI;
        let mut d = (angle - pi / 2.0).rem_euclid(pi);
        if d > pi / 2.0 {
            d -= pi;
        }
        d.abs() <= self.ang
    }

    /// `angle0Or180`: angle equal to 0 or π (mod 2π) within `ang` — collinear directions.
    #[must_use]
    pub fn angle0_or_180(&self, angle: f64) -> bool {
        self.angle_mod(angle, 0.0) || self.angle_mod(angle, std::f64::consts::PI)
    }

    fn angle_mod(&self, angle: f64, target: f64) -> bool {
        let two_pi = 2.0 * std::f64::consts::PI;
        let mut d = (angle - target).rem_euclid(two_pi);
        if d > std::f64::consts::PI {
            d -= two_pi;
        }
        d.abs() <= self.ang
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
    fn multiple_of_respects_tolerance() {
        let t = VcsMathTol::default();
        assert!(t.is_multiple_of(6.0, 3.0));
        assert!(t.is_multiple_of(3.0 + 1e-9, 3.0));
        assert!(!t.is_multiple_of(4.0, 3.0));
        assert!(t.is_multiple_of(0.0, 0.0));
    }

    #[test]
    fn angle_predicates() {
        let t = VcsMathTol::default();
        let pi = std::f64::consts::PI;
        assert!(t.angle0(0.0));
        assert!(t.angle0(2.0 * pi));
        assert!(t.angle0(-2.0 * pi));
        assert!(!t.angle0(pi));
        assert!(t.angle90(pi / 2.0));
        assert!(t.angle90(-pi / 2.0));
        assert!(t.angle90(3.0 * pi / 2.0));
        assert!(!t.angle90(0.0));
        assert!(t.angle0_or_180(0.0));
        assert!(t.angle0_or_180(pi));
        assert!(t.angle0_or_180(-pi));
        assert!(!t.angle0_or_180(pi / 2.0));
    }
}
