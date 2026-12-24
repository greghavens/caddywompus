//! The DOF-carrying body of the constraint system and its state.

/// The DOF mode of a body: a bitmask, `0` by default. Setting it replaces the previous
/// value (nothing accumulates). The bits steer how the solver treats the body when it
/// decides which bodies are already determined; they never remove a solve variable.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct DofMode(pub u32);

impl DofMode {
    /// No bits set (the default).
    pub const NONE: Self = Self(0);
    /// The body takes no part in pairwise placement and never counts as determined.
    pub const NOT_PAIR_PLACED: Self = Self(1);
    /// The body counts as determined only when it is fixed.
    pub const DETERMINED_ONLY_WHEN_FIXED: Self = Self(2);
    /// The body counts as determined as soon as its translation is fixed.
    pub const DETERMINED_WHEN_TRANSLATION_FIXED: Self = Self(4);

    /// Whether every bit of `other` is set.
    #[must_use]
    pub fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }
}

/// The move preference that asks the solver to keep a body where it is (unless the body
/// is already fixed). Every other value, `0` included, is the default behaviour.
pub const KEEP_STILL: i32 = 1;

/// The state triple of a rigid body: `dof` total, `rotation_dof` rotational, `translation_dof`
/// translational, plus the fixed flags (`translation_fixed`, `rotation_fixed`, `fixed`) and the
/// incremental-only flag (`incremental_only`) — crate field names.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodyDof {
    pub dof: usize,
    pub rotation_dof: usize,
    pub translation_dof: usize,
    pub translation_fixed: bool,
    pub rotation_fixed: bool,
    pub fixed: bool,
    pub incremental_only: bool,
}

impl BodyDof {
    /// State of a free 2D body: 2 translational + 1 rotational DOF.
    #[must_use]
    pub fn free2d() -> Self {
        Self {
            dof: 3,
            rotation_dof: 1,
            translation_dof: 2,
            translation_fixed: false,
            rotation_fixed: false,
            fixed: false,
            incremental_only: false,
        }
    }

    /// State of a grounded body: no DOF.
    #[must_use]
    pub fn grounded() -> Self {
        Self {
            dof: 0,
            rotation_dof: 0,
            translation_dof: 0,
            translation_fixed: true,
            rotation_fixed: true,
            fixed: true,
            incremental_only: false,
        }
    }

    /// State of a free 2D body whose rotation is locked: 2 translational DOF.
    #[must_use]
    pub fn rotation_locked() -> Self {
        Self {
            dof: 2,
            rotation_dof: 0,
            rotation_fixed: true,
            ..Self::free2d()
        }
    }
}

/// A rigid body in the system: a position (x, y) and an angle, plus the constraint-system
/// bookkeeping. 2D bodies only in this crate.
#[derive(Clone, Debug)]
pub struct RigidBody {
    pub id: usize,
    /// Translation in the sketch plane.
    pub x: f64,
    pub y: f64,
    /// Rotation about the origin of the body frame (radians).
    pub angle: f64,
    /// The length of the rotation unknowns `(p0, p1) = norm·(cos θ, −sin θ)`. Inside a
    /// solve the normalisation row pulls it towards one; when the solve ends the rotation
    /// is re-orthogonalised, so a solved body is back at length one. Body-local geometry
    /// is scaled by it.
    pub norm: f64,
    pub grounded: bool,
    pub fully_constrained: bool,
    pub dof_mode: DofMode,
    /// The absolute rotation lock set by [`Self::lock_rotation`]; it is never cleared.
    pub rotation_locked: bool,
    /// Move preference: [`KEEP_STILL`] asks the solver not to move the body; every other
    /// value is the default.
    pub move_preference: i32,
    pub solve_rank: i32,
    /// The body is driven from outside and not moved by the solver.
    pub externally_driven: bool,
    /// Whether the body may scale.
    pub scalable: bool,
    /// The pose remembered by [`Self::save_pose`], restored by
    /// [`Self::restore_saved_pose`] and dropped by [`Self::forget_saved_pose`].
    cached: Option<(f64, f64, f64)>,
    /// The DOF mode remembered by [`Self::save_pose`], put back by
    /// [`Self::restore_saved_dof`].
    cached_dof: Option<DofMode>,
    /// The rotation's cosine and sine as a closed-form placement left them, with the
    /// angle they belong to: used while the angle is still that one, so a matrix the
    /// placement computed is read back bit for bit.
    exact_rotation: Option<(f64, f64, f64)>,
    /// Dependency ids (first and second).
    pub dependency_a: Option<usize>,
    pub dependency_b: Option<usize>,
}

impl RigidBody {
    /// A new free body.
    #[must_use]
    pub fn new(id: usize, x: f64, y: f64, angle: f64) -> Self {
        Self {
            id,
            x,
            y,
            angle,
            norm: 1.0,
            grounded: false,
            fully_constrained: false,
            dof_mode: DofMode::NONE,
            rotation_locked: false,
            move_preference: 0,
            solve_rank: 0,
            externally_driven: false,
            scalable: false,
            cached: None,
            cached_dof: None,
            exact_rotation: None,
            dependency_a: None,
            dependency_b: None,
        }
    }

    /// Grounds or frees the body.
    pub fn set_grounded(&mut self, grounded: bool) {
        self.grounded = grounded;
    }

    /// Sets the fully-constrained flag.
    pub fn set_fully_constrained(&mut self, value: bool) {
        self.fully_constrained = value;
    }

    /// Sets the DOF mode, replacing the previous value.
    pub fn set_dof_mode(&mut self, mode: DofMode) {
        self.dof_mode = mode;
    }

    /// Removes the rotation freedom absolutely (no reference body): the body keeps its
    /// angle in every solve. The lock is a flag that nothing clears. Removing the
    /// rotation relative to another body, and removing the translation, are system
    /// operations ([`ConstraintSystem::lock_rotation`](crate::system::ConstraintSystem::lock_rotation),
    /// [`ConstraintSystem::lock_translation`](crate::system::ConstraintSystem::lock_translation)).
    pub fn lock_rotation(&mut self) {
        self.rotation_locked = true;
    }

    /// Remembers the current body state: the pose and the DOF mode.
    pub fn save_pose(&mut self) {
        self.cached = Some((self.x, self.y, self.angle));
        self.cached_dof = Some(self.dof_mode);
    }

    /// Puts back the DOF mode remembered by [`Self::save_pose`]. False when nothing was
    /// remembered. The rotation lock flag and the lock constraints stay as they are.
    pub fn restore_saved_dof(&mut self) -> bool {
        match self.cached_dof {
            Some(mode) => {
                self.dof_mode = mode;
                true
            }
            None => false,
        }
    }

    /// The pose remembered by [`Self::save_pose`], if any. The quick-solve arming compares
    /// current poses against this snapshot to find the changed bodies.
    #[must_use]
    pub fn saved_pose(&self) -> Option<(f64, f64, f64)> {
        self.cached
    }

    /// Puts the cached pose back. False when nothing was cached.
    pub fn restore_saved_pose(&mut self) -> bool {
        match self.cached {
            Some((x, y, a)) => {
                self.x = x;
                self.y = y;
                self.angle = a;
                true
            }
            None => false,
        }
    }

    /// Maps the remembered pose through `f` (frame changes move it with the body).
    pub(crate) fn map_saved_pose(&mut self, f: impl FnOnce((f64, f64, f64)) -> (f64, f64, f64)) {
        if let Some(p) = self.cached {
            self.cached = Some(f(p));
        }
    }

    /// Drops the remembered body state.
    pub fn forget_saved_pose(&mut self) {
        self.cached = None;
        self.cached_dof = None;
    }

    /// Whether the move preference asks the solver to keep this body where it is. A body
    /// that is already fixed (grounded or without DOF) is exempt.
    #[must_use]
    pub fn keeps_still(&self) -> bool {
        self.move_preference == KEEP_STILL && self.state().dof > 0
    }

    /// Sets the rotation from its cosine `c` and sine `s` (a unit rotation): the angle
    /// becomes `atan2(s, c)` and the two values are kept for as long as the angle is not
    /// changed otherwise.
    pub fn set_rotation_exact(&mut self, c: f64, s: f64) {
        self.angle = s.atan2(c);
        self.exact_rotation = Some((self.angle, c, s));
    }

    /// The rotation's cosine and sine: the ones [`Self::set_rotation_exact`] kept while
    /// the angle is still theirs, otherwise computed from the angle.
    #[must_use]
    pub fn rotation_cos_sin(&self) -> (f64, f64) {
        match self.exact_rotation {
            Some((a, c, s)) if a.to_bits() == self.angle.to_bits() => (c, s),
            _ => (self.angle.cos(), self.angle.sin()),
        }
    }

    /// Direct pose assignment (the solver does not undo it).
    pub fn set_transform(&mut self, x: f64, y: f64, angle: f64) {
        self.x = x;
        self.y = y;
        self.angle = angle;
    }

    /// The DOF count the solver sees for this body.
    #[must_use]
    pub fn state(&self) -> BodyDof {
        if self.grounded || self.externally_driven {
            BodyDof::grounded()
        } else if self.rotation_locked {
            BodyDof::rotation_locked()
        } else {
            BodyDof::free2d()
        }
    }

    /// Which of the body's DOF variables participate in the solve, in order:
    /// (tx, ty, rot) filtered by the rotation lock. Grounded/external bodies contribute none.
    #[must_use]
    pub fn dof_vars(&self) -> Vec<DofVar> {
        let s = self.state();
        let mut out = Vec::new();
        if s.translation_dof >= 2 {
            out.push(DofVar::Body(self.id, Axis::Tx));
            out.push(DofVar::Body(self.id, Axis::Ty));
        } else if s.translation_dof == 1 {
            out.push(DofVar::Body(self.id, Axis::Tx));
        }
        if s.rotation_dof >= 1 {
            out.push(DofVar::Body(self.id, Axis::Rot));
        }
        out
    }
}

/// Which degree of freedom of a body a variable addresses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Axis {
    Tx,
    Ty,
    Rot,
}

/// A solver variable: a DOF of a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum DofVar {
    Body(usize, Axis),
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn free_body_has_three_dof() {
        let b = RigidBody::new(0, 0.0, 0.0, 0.0);
        let s = b.state();
        assert_eq!(s.dof, 3);
        assert_eq!(s.rotation_dof, 1);
        assert_eq!(s.translation_dof, 2);
        assert!(!s.fixed);
        assert_eq!(b.dof_vars().len(), 3);
    }

    #[test]
    fn grounded_body_has_no_dof() {
        let mut b = RigidBody::new(0, 1.0, 2.0, 0.3);
        b.set_grounded(true);
        assert_eq!(b.state().dof, 0);
        assert!(b.dof_vars().is_empty());
    }

    #[test]
    fn rotation_lock_restricts_vars_and_is_never_cleared() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.save_pose();
        b.lock_rotation();
        assert_eq!(b.dof_vars().len(), 2);
        assert!(b.state().rotation_fixed);
        // Restoring the saved DOF state does not clear the rotation lock.
        assert!(b.restore_saved_dof());
        assert_eq!(b.dof_vars().len(), 2);
    }

    #[test]
    fn dof_mode_is_a_bitmask_that_set_replaces() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        assert_eq!(b.dof_mode, DofMode::NONE);
        b.set_dof_mode(DofMode::NOT_PAIR_PLACED);
        b.set_dof_mode(DofMode::DETERMINED_WHEN_TRANSLATION_FIXED);
        assert_eq!(b.dof_mode, DofMode(4));
        assert!(!b.dof_mode.contains(DofMode::NOT_PAIR_PLACED));
        // The mode never removes a solve variable.
        assert_eq!(b.dof_vars().len(), 3);
    }

    #[test]
    fn restore_saved_dof_puts_the_saved_mode_back() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        assert!(!b.restore_saved_dof());
        b.set_dof_mode(DofMode::DETERMINED_ONLY_WHEN_FIXED);
        b.save_pose();
        b.set_dof_mode(DofMode(DofMode::NOT_PAIR_PLACED.0 | 4));
        assert!(b.restore_saved_dof());
        assert_eq!(b.dof_mode, DofMode::DETERMINED_ONLY_WHEN_FIXED);
        b.forget_saved_pose();
        assert!(!b.restore_saved_dof());
    }

    #[test]
    fn keep_still_preference_spares_fixed_bodies() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        assert!(!b.keeps_still());
        b.move_preference = KEEP_STILL;
        assert!(b.keeps_still());
        b.move_preference = 2;
        assert!(!b.keeps_still());
        b.move_preference = KEEP_STILL;
        b.set_grounded(true);
        assert!(!b.keeps_still());
    }

    #[test]
    fn saved_pose_roundtrip() {
        let mut b = RigidBody::new(0, 1.0, 2.0, 0.5);
        assert!(!b.restore_saved_pose());
        b.save_pose();
        b.set_transform(9.0, 9.0, 9.0);
        assert!(b.restore_saved_pose());
        assert_eq!((b.x, b.y, b.angle), (1.0, 2.0, 0.5));
        b.forget_saved_pose();
        assert!(!b.restore_saved_pose());
    }

    #[test]
    fn external_body_is_not_moved_by_solver() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.externally_driven = true;
        assert_eq!(b.state().dof, 0);
    }
}
