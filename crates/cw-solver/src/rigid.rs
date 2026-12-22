//! The DOF-carrying body of the constraint system and its state.

/// Degrees-of-freedom mode of a body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DofMode {
    /// All freedoms available (default).
    Full,
    /// Rotation freedom removed.
    NoRotation,
    /// Translation freedom removed.
    NoTranslation,
    /// Both removed (fully fixed).
    Fixed,
}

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

    /// Recompute the triple from a DOF mode.
    #[must_use]
    pub fn for_mode(mode: DofMode) -> Self {
        match mode {
            DofMode::Full => Self::free2d(),
            DofMode::NoRotation => Self {
                dof: 2,
                rotation_dof: 0,
                ..Self::free2d()
            },
            DofMode::NoTranslation => Self {
                dof: 1,
                translation_dof: 0,
                ..Self::free2d()
            },
            DofMode::Fixed => Self::grounded(),
        }
    }
}

/// A rigid body in the system: a position (x, y) and an angle, plus the constraint-system
/// bookkeeping. 2D bodies only in this crate; the 3D creators are registered
/// UNCERTAIN U-CRT-1 until the assembly layer needs them.
#[derive(Clone, Debug)]
pub struct RigidBody {
    pub id: usize,
    /// Translation in the sketch plane.
    pub x: f64,
    pub y: f64,
    /// Rotation about the origin of the body frame (radians).
    pub angle: f64,
    pub grounded: bool,
    pub fully_constrained: bool,
    pub dof_mode: DofMode,
    /// Solve preference and solve order id values (preference enum UNCERTAIN, U-SOL-3).
    pub move_preference: i32,
    pub solve_rank: i32,
    /// The body is driven from outside and not moved by the solver.
    pub externally_driven: bool,
    /// Whether the body may scale.
    pub scalable: bool,
    /// The pose remembered by [`Self::save_pose`], restored by
    /// [`Self::restore_saved_pose`] and dropped by [`Self::forget_saved_pose`].
    cached: Option<(f64, f64, f64)>,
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
            grounded: false,
            fully_constrained: false,
            dof_mode: DofMode::Full,
            move_preference: 0,
            solve_rank: 0,
            externally_driven: false,
            scalable: false,
            cached: None,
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

    /// Sets the DOF mode.
    pub fn set_dof_mode(&mut self, mode: DofMode) {
        self.dof_mode = mode;
    }

    /// Removes the rotation freedom. Removing it when the translation freedom
    /// is already removed fixes the body completely (the removals accumulate; the exact
    /// DOF-mode encoding is UNCERTAIN U-SOL-3). Removals never give DOF back: a body that
    /// is already `Fixed` stays `Fixed`.
    pub fn lock_rotation(&mut self) {
        self.set_dof_mode(match self.dof_mode {
            DofMode::NoTranslation | DofMode::Fixed => DofMode::Fixed,
            _ => DofMode::NoRotation,
        });
    }

    /// Removes the translation freedom (accumulates like `lock_rotation`).
    pub fn lock_translation(&mut self) {
        self.set_dof_mode(match self.dof_mode {
            DofMode::NoRotation | DofMode::Fixed => DofMode::Fixed,
            _ => DofMode::NoTranslation,
        });
    }

    pub fn unlock_all(&mut self) {
        self.set_dof_mode(DofMode::Full);
    }

    /// Remembers the current pose.
    pub fn save_pose(&mut self) {
        self.cached = Some((self.x, self.y, self.angle));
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

    /// Drops the cache.
    pub fn forget_saved_pose(&mut self) {
        self.cached = None;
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
        if self.grounded || self.dof_mode == DofMode::Fixed || self.externally_driven {
            BodyDof::grounded()
        } else {
            BodyDof::for_mode(self.dof_mode)
        }
    }

    /// Which of the body's DOF variables participate in the solve, in order:
    /// (tx, ty, rot) filtered by the mode. Grounded/external bodies contribute none.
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
    fn dof_mode_restricts_vars() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.lock_rotation();
        assert_eq!(b.dof_vars().len(), 2);
        b.lock_translation();
        assert_eq!(b.dof_vars().len(), 0);
        b.unlock_all();
        assert_eq!(b.dof_vars().len(), 3);
    }

    #[test]
    fn removals_on_a_fixed_body_stay_fixed() {
        // F10: removals accumulate but never give DOF back — once Fixed, stays Fixed.
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.lock_rotation();
        b.lock_translation();
        assert_eq!(b.dof_mode, DofMode::Fixed);
        b.lock_rotation();
        assert_eq!(b.dof_mode, DofMode::Fixed);
        b.lock_translation();
        assert_eq!(b.dof_mode, DofMode::Fixed);
        assert_eq!(b.state().dof, 0);
        assert!(b.dof_vars().is_empty());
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
