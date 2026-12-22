//! The DOF-carrying body of the constraint system and its state (native type
//! spellings: private registry §11; member list verified against the export table).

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

/// The state triple of a rigid body: `n_dof` total, `n_rdof` rotational, `n_tdof`
/// translational, plus the fixed flags (`is_d_fixed`, `is_o_fixed`, `fixed`) and the
/// incremental-only flag (`inc_only`) — crate field names mirroring the verified native
/// member list (native spellings: private registry §11).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RigidBodyState {
    pub n_dof: usize,
    pub n_rdof: usize,
    pub n_tdof: usize,
    pub is_d_fixed: bool,
    pub is_o_fixed: bool,
    pub fixed: bool,
    pub inc_only: bool,
}

impl RigidBodyState {
    /// State of a free 2D body: 2 translational + 1 rotational DOF.
    #[must_use]
    pub fn free2d() -> Self {
        Self {
            n_dof: 3,
            n_rdof: 1,
            n_tdof: 2,
            is_d_fixed: false,
            is_o_fixed: false,
            fixed: false,
            inc_only: false,
        }
    }

    /// State of a grounded body: no DOF.
    #[must_use]
    pub fn grounded() -> Self {
        Self {
            n_dof: 0,
            n_rdof: 0,
            n_tdof: 0,
            is_d_fixed: true,
            is_o_fixed: true,
            fixed: true,
            inc_only: false,
        }
    }

    /// Recompute the triple from a DOF mode.
    #[must_use]
    pub fn for_mode(mode: DofMode) -> Self {
        match mode {
            DofMode::Full => Self::free2d(),
            DofMode::NoRotation => Self {
                n_dof: 2,
                n_rdof: 0,
                ..Self::free2d()
            },
            DofMode::NoTranslation => Self {
                n_dof: 1,
                n_tdof: 0,
                ..Self::free2d()
            },
            DofMode::Fixed => Self::grounded(),
        }
    }
}

/// A rigid body in the system: a position (x, y) and an angle, plus the constraint-system
/// bookkeeping. 2D bodies only in this crate; the 3D creators (`create3d*`) are registered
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
    /// `setSolvePreference` / `setSolveOrderID` values (preference enum UNCERTAIN, U-SOL-3).
    pub solve_preference: i32,
    pub solve_order_id: i32,
    /// `setExternallyPositioned`: the body is driven from outside and not moved by the solver.
    pub externally_positioned: bool,
    /// `setScalable`.
    pub scalable: bool,
    /// `cacheBodyState` / `restoreBodyState` / `resetBodyState` support.
    cached: Option<(f64, f64, f64)>,
    /// Parametric dependency ids (`setParametricDependency1/2`).
    pub parametric_dependency1: Option<usize>,
    pub parametric_dependency2: Option<usize>,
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
            solve_preference: 0,
            solve_order_id: 0,
            externally_positioned: false,
            scalable: false,
            cached: None,
            parametric_dependency1: None,
            parametric_dependency2: None,
        }
    }

    /// `setGrounded`.
    pub fn set_grounded(&mut self, grounded: bool) {
        self.grounded = grounded;
    }

    /// `setFullyConstrained`.
    pub fn set_fully_constrained(&mut self, value: bool) {
        self.fully_constrained = value;
    }

    /// `setDOFMode`.
    pub fn set_dof_mode(&mut self, mode: DofMode) {
        self.dof_mode = mode;
    }

    /// `removeRotationFreedom`: removing the rotation freedom when the translation freedom
    /// is already removed fixes the body completely (the removals accumulate; the exact
    /// DOF-mode encoding is UNCERTAIN U-SOL-3). Removals never give DOF back: a body that
    /// is already `Fixed` stays `Fixed`.
    pub fn remove_rotation_freedom(&mut self) {
        self.set_dof_mode(match self.dof_mode {
            DofMode::NoTranslation | DofMode::Fixed => DofMode::Fixed,
            _ => DofMode::NoRotation,
        });
    }

    /// `removeTranslationFreedom` (accumulates like `remove_rotation_freedom`).
    pub fn remove_translation_freedom(&mut self) {
        self.set_dof_mode(match self.dof_mode {
            DofMode::NoRotation | DofMode::Fixed => DofMode::Fixed,
            _ => DofMode::NoTranslation,
        });
    }

    pub fn restore_dof(&mut self) {
        self.set_dof_mode(DofMode::Full);
    }

    /// `cacheBodyState`: remember the current pose.
    pub fn cache_body_state(&mut self) {
        self.cached = Some((self.x, self.y, self.angle));
    }

    /// The pose remembered by `cacheBodyState`, if any. The light-solve arming compares
    /// current poses against this snapshot to find the changed bodies.
    #[must_use]
    pub fn cached_pose(&self) -> Option<(f64, f64, f64)> {
        self.cached
    }

    /// `restoreBodyState`: put the cached pose back. False when nothing was cached.
    pub fn restore_body_state(&mut self) -> bool {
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

    /// `resetBodyState`: drop the cache.
    pub fn reset_body_state(&mut self) {
        self.cached = None;
    }

    /// `moveBody` / `setTransform`: direct pose assignment (the solver does not undo it).
    pub fn set_transform(&mut self, x: f64, y: f64, angle: f64) {
        self.x = x;
        self.y = y;
        self.angle = angle;
    }

    /// The DOF count the solver sees for this body.
    #[must_use]
    pub fn state(&self) -> RigidBodyState {
        if self.grounded || self.dof_mode == DofMode::Fixed || self.externally_positioned {
            RigidBodyState::grounded()
        } else {
            RigidBodyState::for_mode(self.dof_mode)
        }
    }

    /// Which of the body's DOF variables participate in the solve, in order:
    /// (tx, ty, rot) filtered by the mode. Grounded/external bodies contribute none.
    #[must_use]
    pub fn dof_vars(&self) -> Vec<DofVar> {
        let s = self.state();
        let mut out = Vec::new();
        if s.n_tdof >= 2 {
            out.push(DofVar::Body(self.id, Axis::Tx));
            out.push(DofVar::Body(self.id, Axis::Ty));
        } else if s.n_tdof == 1 {
            out.push(DofVar::Body(self.id, Axis::Tx));
        }
        if s.n_rdof >= 1 {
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
        assert_eq!(s.n_dof, 3);
        assert_eq!(s.n_rdof, 1);
        assert_eq!(s.n_tdof, 2);
        assert!(!s.fixed);
        assert_eq!(b.dof_vars().len(), 3);
    }

    #[test]
    fn grounded_body_has_no_dof() {
        let mut b = RigidBody::new(0, 1.0, 2.0, 0.3);
        b.set_grounded(true);
        assert_eq!(b.state().n_dof, 0);
        assert!(b.dof_vars().is_empty());
    }

    #[test]
    fn dof_mode_restricts_vars() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.remove_rotation_freedom();
        assert_eq!(b.dof_vars().len(), 2);
        b.remove_translation_freedom();
        assert_eq!(b.dof_vars().len(), 0);
        b.restore_dof();
        assert_eq!(b.dof_vars().len(), 3);
    }

    #[test]
    fn removals_on_a_fixed_body_stay_fixed() {
        // F10: removals accumulate but never give DOF back — once Fixed, stays Fixed.
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.remove_rotation_freedom();
        b.remove_translation_freedom();
        assert_eq!(b.dof_mode, DofMode::Fixed);
        b.remove_rotation_freedom();
        assert_eq!(b.dof_mode, DofMode::Fixed);
        b.remove_translation_freedom();
        assert_eq!(b.dof_mode, DofMode::Fixed);
        assert_eq!(b.state().n_dof, 0);
        assert!(b.dof_vars().is_empty());
    }

    #[test]
    fn cache_restore_roundtrip() {
        let mut b = RigidBody::new(0, 1.0, 2.0, 0.5);
        assert!(!b.restore_body_state());
        b.cache_body_state();
        b.set_transform(9.0, 9.0, 9.0);
        assert!(b.restore_body_state());
        assert_eq!((b.x, b.y, b.angle), (1.0, 2.0, 0.5));
        b.reset_body_state();
        assert!(!b.restore_body_state());
    }

    #[test]
    fn external_body_is_not_moved_by_solver() {
        let mut b = RigidBody::new(0, 0.0, 0.0, 0.0);
        b.externally_positioned = true;
        assert_eq!(b.state().n_dof, 0);
    }
}
