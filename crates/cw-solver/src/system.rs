//! [`ConstraintSystem`]: the constraint system itself — body storage, constraint creation, and the
//! solve family (`solve`, `solve_body`, `quick_solve`, `solve_by_dependencies`,
//! `least_motion_solve`, drag variants, `explode`, `rigid_clusters`, freedom report).
//!
//! The solver is a Newton iteration over the DOF variables with a numerically differentiated
//! Jacobian (central differences). Solver-internal convergence details are U-SOL-2; the replay
//! functions pin the observable call shape (`least_motion_solve` returns true unconditionally);
//! the crate's assembly-side wrapper passes disturbance tolerance 0.0002 and restore on as
//! its defaults — see `UNCERTAIN.md`).

use std::collections::HashMap;

use crate::constraints::{Constraint2D, pose_fn};
use crate::rigid::{Axis, RigidBody};
use crate::tol::Tolerances;

/// Solver errors. `NullSystem` models the null-system result of the assembly-side
/// [`AssemblySolveBridge`](crate::bridge::AssemblySolveBridge) solve wrappers.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SolverError {
    /// The Jacobian is singular at the current pose (redundant or conflicting constraints).
    SingularSystem,
    /// Newton did not converge within the iteration cap.
    NonConvergent { iterations: usize },
    /// The system handle is null/destroyed.
    NullSystem,
    /// A constraint or body handle does not exist.
    InvalidHandle,
    /// A non-finite value (NaN/inf) reached the numerical core — an input, a residual,
    /// a matrix entry, a drag target or a candidate state. Distinct from a legitimate
    /// rank-deficient result: an all-zero matrix with rank 0 is a valid answer, a
    /// non-finite value is never one.
    Numerical,
}

impl std::fmt::Display for SolverError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::SingularSystem => write!(f, "singular constraint system"),
            Self::NonConvergent { iterations } => {
                write!(f, "solver did not converge after {iterations} iterations")
            }
            Self::NullSystem => write!(f, "null constraint system"),
            Self::InvalidHandle => write!(f, "invalid constraint or body handle"),
            Self::Numerical => write!(f, "non-finite value in the solver"),
        }
    }
}

impl std::error::Error for SolverError {}

/// The constraint handle: status, change value/sense, active flag, bias pair and the
/// constraint's body pair. The handle id
/// indexes the constraint in the system.
#[derive(Clone, Debug)]
pub struct ConstraintHandle {
    pub id: usize,
    pub status: ConstraintStatus,
    pub value_changed: bool,
    pub sense: bool,
    pub active: bool,
    pub bias_a: f64,
    pub bias_b: f64,
    pub body_a: Option<usize>,
    pub body_b: Option<usize>,
}

/// Constraint solve status. UNCERTAIN (U-SOL-3): the complete status enum is not confirmed;
/// the four observable states (met / unsolved / conflict / ignored) are modelled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConstraintStatus {
    Met,
    Unsolved,
    Conflict,
    Ignored,
}

/// One journaled API call: the call name plus its COMPLETE argument list and the object
/// identities it acted on. P-F8: the old string records dropped operands and targets (two
/// different constraint creations produced identical records), omitted arguments entirely
/// (drag, one-body solve) and whole calls (activation changes). The record shape is the
/// crate's journaling convention; the wire format and binary serialization stay open
/// (U-SOL-3).
#[derive(Clone, Debug, PartialEq)]
pub struct JournalRecord {
    /// The call key: a stable string per journaled operation. Keys keep their established
    /// spelling when a method is renamed, so recorded journals stay readable.
    pub call: &'static str,
    /// The complete call arguments, in call order.
    pub args: Vec<JournalArg>,
    /// The legacy transcript line — the ordered call-log projection of the record. The
    /// reference transcript format is not confirmed (U-SOL-3); the typed fields are the crate's
    /// replay model, the rendered line keeps the string view working unchanged.
    rendered: String,
}

impl std::fmt::Display for JournalRecord {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(&self.rendered)
    }
}

/// The legacy transcript line, so string consumers (`.starts_with`, `.contains`) keep
/// working against typed records.
impl std::ops::Deref for JournalRecord {
    type Target = str;
    fn deref(&self) -> &str {
        &self.rendered
    }
}

/// One argument of a journaled call.
#[derive(Clone, Debug, PartialEq)]
pub enum JournalArg {
    /// A constraint handle id.
    Handle(usize),
    /// A body index.
    Body(usize),
    /// A numeric argument (target value, explode factor, disturbance tolerance).
    Number(f64),
    /// A flag argument (signed, restore, activation).
    Flag(bool),
    /// A text argument (the constraint variant name).
    Text(&'static str),
}

/// Result of one solve pass.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SolveReport {
    pub iterations: usize,
    pub converged: bool,
    pub final_residual: f64,
}

/// Per-body constrained-status entry ([`ConstraintSystem::body_freedom_report`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BodyStatus {
    pub body: usize,
    pub dof: usize,
    pub independent_constraints: usize,
    pub constrained: bool,
}

/// The constraint system: bodies, constraints, tolerances, journaling and solve counters.
#[derive(Clone, Debug)]
pub struct ConstraintSystem {
    bodies: Vec<RigidBody>,
    radii: Vec<f64>,
    constraints: Vec<(ConstraintHandle, Constraint2D)>,
    tol: Tolerances,
    next_handle: usize,
    next_body: usize,
    /// N5: groups live in stable slots — `groups[id]` is `None` once deleted, and a
    /// slot is never reused or shifted, so a surviving group keeps its id for life.
    groups: Vec<Option<Vec<usize>>>,
    next_group: usize,
    solve_count: u64,
    quick_solve_armed: bool,
    changed_since_init: Vec<usize>,
    last_moved_bodies: Vec<usize>,
    host_id: u32,
    first_dimension_support: bool,
    collision_detection: bool,
    external_profile_rigid: bool,
    journaling: bool,
    journal_sink: Option<String>,
    /// P-F8: typed records with complete call arguments and object identities.
    transcript: Vec<JournalRecord>,
    version: String,
    infers_constraints: bool,
    interruptible: bool,
    overconstraint_check: bool,
    created_at: Option<std::time::SystemTime>,
    solve_order: Vec<usize>,
}

impl Default for ConstraintSystem {
    fn default() -> Self {
        Self::new()
    }
}

impl ConstraintSystem {
    /// An empty 2D system.
    #[must_use]
    pub fn new() -> Self {
        Self {
            bodies: Vec::new(),
            radii: Vec::new(),
            constraints: Vec::new(),
            tol: Tolerances::default(),
            next_handle: 0,
            next_body: 0,
            groups: Vec::new(),
            next_group: 0,
            solve_count: 0,
            quick_solve_armed: false,
            changed_since_init: Vec::new(),
            last_moved_bodies: Vec::new(),
            host_id: 0,
            first_dimension_support: false,
            collision_detection: false,
            external_profile_rigid: false,
            journaling: false,
            journal_sink: None,
            transcript: Vec::new(),
            // The reference solver reports a fixed build string; the crate default is
            // its own package version.
            version: env!("CARGO_PKG_VERSION").to_string(),
            infers_constraints: false,
            interruptible: false,
            overconstraint_check: false,
            created_at: None,
            solve_order: Vec::new(),
        }
    }

    // ------------------------------------------------------------------ bodies

    /// Adds a body; returns its index.
    pub fn add_body(&mut self, body: RigidBody) -> usize {
        let idx = self.bodies.len();
        self.bodies.push(body);
        self.radii.push(0.0);
        self.next_body += 1;
        idx
    }

    /// Sets a body's radius (for circle-bearing bodies and `EqualRadii`/tangency).
    pub fn set_radius(&mut self, body: usize, radius: f64) -> Result<(), SolverError> {
        self.radii
            .get_mut(body)
            .map(|r| *r = radius)
            .ok_or(SolverError::InvalidHandle)
    }

    /// Body access.
    #[must_use]
    pub fn body(&self, idx: usize) -> Option<&RigidBody> {
        self.bodies.get(idx)
    }

    /// Mutable body access (pose mutation outside the solver).
    pub fn body_mut(&mut self, idx: usize) -> Option<&mut RigidBody> {
        self.bodies.get_mut(idx)
    }

    /// Removes a body and every constraint that touches it, then renumbers
    /// the body indices of the surviving constraints so they still address the right bodies.
    ///
    /// F6: handle geometry metadata is rebuilt from the remapped constraint (never left
    /// pointing at the deleted body), and the cached body-index collections (`groups`) are
    /// remapped in the same operation; a group left empty is dropped with it.
    ///
    /// N4: every other body-indexed collection follows the renumbering in the same
    /// operation — the armed quick-solve change set, the reported changed geometries and
    /// the prioritized-drag solve order drop the deleted body and shift the survivors, so
    /// a pending quick solve or change report cannot address the wrong body; a stored
    /// parametric dependency pointing at the deleted body is invalidated (a dependency on
    /// a body that no longer exists cannot be remapped to anything).
    pub fn remove_body(&mut self, body: usize) -> Result<(), SolverError> {
        if self.bodies.get(body).is_none() {
            return Err(SolverError::InvalidHandle);
        }
        self.constraints
            .retain(|(_, c)| !c.bodies().contains(&body));
        self.bodies.remove(body);
        self.radii.remove(body);
        // Constraint geom indices refer to bodies by index, so removing one shifts every
        // index above it down by one — remap the surviving constraints, then rebuild the
        // handle metadata from the remapped constraint so it can never reference the
        // deleted body.
        for (h, c) in &mut self.constraints {
            remap_body_indices(c, body, |i| if i > body { i - 1 } else { i });
            let g = c.geom();
            h.body_a = g.body_a;
            h.body_b = g.body_b;
        }
        for group in self.groups.iter_mut().flatten() {
            group.retain(|&i| i != body);
            group
                .iter_mut()
                .filter(|&&mut i| i > body)
                .for_each(|i| *i -= 1);
        }
        // N5: a group left empty by the deletion keeps its slot (empty membership is a
        // legal group state — `add_group(vec![])` makes one directly); dropping the
        // slot would shift every surviving group id.
        // N4: the remaining body-indexed state shifts with the renumbering.
        self.changed_since_init.retain(|&i| i != body);
        self.changed_since_init
            .iter_mut()
            .filter(|&&mut i| i > body)
            .for_each(|i| *i -= 1);
        self.last_moved_bodies.retain(|&i| i != body);
        self.last_moved_bodies
            .iter_mut()
            .filter(|&&mut i| i > body)
            .for_each(|i| *i -= 1);
        self.solve_order.retain(|&i| i != body);
        self.solve_order
            .iter_mut()
            .filter(|&&mut i| i > body)
            .for_each(|i| *i -= 1);
        for b in &mut self.bodies {
            for dep in [&mut b.dependency_a, &mut b.dependency_b] {
                match *dep {
                    Some(d) if d == body => *dep = None,
                    Some(d) if d > body => *dep = Some(d - 1),
                    _ => {}
                }
            }
        }
        // F8: mutations are journaled — P-F8: typed record with the object identity.
        self.journal(
            "delete_rbody",
            vec![JournalArg::Body(body)],
            format!("delete_rbody(body={body})"),
        );
        Ok(())
    }

    // ------------------------------------------------------------- constraints

    /// Constraint creation: adds a constraint, returns its handle.
    ///
    /// F6: operands are validated at insertion — a missing geometry-pair operand or an
    /// out-of-range body index would otherwise panic residual evaluation later. The error
    /// variant is `InvalidHandle`.
    pub fn add_constraint(&mut self, c: Constraint2D) -> Result<ConstraintHandle, SolverError> {
        let n = self.bodies.len();
        // Every body the constraint evaluates against must exist.
        if !c.bodies().iter().all(|&i| i < n) {
            return Err(SolverError::InvalidHandle);
        }
        // Every variant except PointLineDistance evaluates its geometry pair, so both entries must
        // be present (PointLineDistance evaluates its explicit body fields, which the range check
        // above covers; its stored pair is metadata).
        if !matches!(c, Constraint2D::PointLineDistance { .. }) && !c.pair_operands_present() {
            return Err(SolverError::InvalidHandle);
        }
        // P-F6: the optional metadata indices are validated too. A PointLineDistance stores its
        // geom pair as metadata nothing evaluates, so it may legitimately carry `None` —
        // but a PRESENT index outside the body range is invalid state: it would flow into
        // the handle metadata and only fail much later (or silently, if a future path
        // starts consuming it). Fail closed at insertion like every other index.
        if let Constraint2D::PointLineDistance { geom, .. } = &c {
            let in_range = |i: Option<usize>| i.is_none_or(|i| i < n);
            if !in_range(geom.body_a) || !in_range(geom.body_b) {
                return Err(SolverError::InvalidHandle);
            }
        }
        let id = self.next_handle;
        self.next_handle += 1;
        let g = c.geom();
        let h = ConstraintHandle {
            id,
            status: ConstraintStatus::Unsolved,
            value_changed: false,
            sense: false,
            active: true,
            bias_a: 1.0,
            bias_b: 1.0,
            body_a: g.body_a,
            body_b: g.body_b,
        };
        let kind = c.kind_name();
        // P-F8: the record carries the handle identity AND the complete construction
        // arguments (variant, every body operand, target value, signed flag), so two
        // different creations no longer produce identical records.
        let mut args = constraint_journal_args(&c);
        args.insert(0, JournalArg::Handle(id));
        // F8: mutations are journaled.
        self.journal(
            "add_constraint",
            args,
            format!("add_constraint(handle={id}): {kind}"),
        );
        self.constraints.push((h.clone(), c));
        Ok(h)
    }

    /// Deletes a constraint by handle id.
    pub fn remove_constraint(&mut self, handle: usize) -> Result<(), SolverError> {
        let before = self.constraints.len();
        self.constraints.retain(|(h, _)| h.id != handle);
        if self.constraints.len() == before {
            return Err(SolverError::InvalidHandle);
        }
        // F8: mutations are journaled — P-F8: typed record with the handle identity.
        self.journal(
            "delete_constraint",
            vec![JournalArg::Handle(handle)],
            format!("delete_constraint(handle={handle})"),
        );
        Ok(())
    }

    /// Constraint handle by id.
    #[must_use]
    pub fn handle(&self, id: usize) -> Option<&ConstraintHandle> {
        self.constraints
            .iter()
            .find(|(h, _)| h.id == id)
            .map(|(h, _)| h)
    }

    /// Mutable access to every constraint handle (status updates after a solve, abort
    /// resets).
    pub fn constraint_handles_mut(&mut self) -> impl Iterator<Item = &mut ConstraintHandle> {
        self.constraints.iter_mut().map(|(h, _)| h)
    }

    /// Activates or deactivates a constraint; deactivating does not delete it.
    pub fn set_handle_active(&mut self, id: usize, active: bool) -> Result<(), SolverError> {
        self.constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .map(|(h, _)| h.active = active)
            .ok_or(SolverError::InvalidHandle)?;
        // P-F8: activation changes were absent from the journal entirely.
        self.journal(
            "set_handle_active",
            vec![JournalArg::Handle(id), JournalArg::Flag(active)],
            format!("set_handle_active(handle={id}, active={active})"),
        );
        Ok(())
    }

    /// Sets a constraint's target value in place.
    pub fn set_value(&mut self, id: usize, value: f64) -> Result<(), SolverError> {
        let (h, c) = self
            .constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .ok_or(SolverError::InvalidHandle)?;
        match c {
            Constraint2D::PointPointDistance { value: v, .. }
            | Constraint2D::PointLineDistance { value: v, .. }
            | Constraint2D::DirectionAngle { value: v, .. } => *v = value,
            _ => {}
        }
        h.value_changed = true;
        // F8: mutations are journaled — P-F8: typed record with the handle and the new
        // value.
        self.journal(
            "change_value",
            vec![JournalArg::Handle(id), JournalArg::Number(value)],
            format!("change_value(handle={id}): value={value}"),
        );
        Ok(())
    }

    /// Flips the sign convention of a value constraint.
    pub fn set_sense(&mut self, id: usize, sense: bool) -> Result<(), SolverError> {
        let (h, c) = self
            .constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .ok_or(SolverError::InvalidHandle)?;
        if let Constraint2D::PointPointDistance { signed, .. } = c {
            *signed = sense;
        }
        h.sense = sense;
        // P-F8: handle-state changes are journaled like activation changes.
        self.journal(
            "change_sense",
            vec![JournalArg::Handle(id), JournalArg::Flag(sense)],
            format!("change_sense(handle={id}, sense={sense})"),
        );
        Ok(())
    }

    /// Sets the bias pair (weighting of the two geometries in the residual).
    pub fn set_bias(&mut self, id: usize, bias_a: f64, bias_b: f64) -> Result<(), SolverError> {
        self.constraints
            .iter_mut()
            .find(|(h, _)| h.id == id)
            .map(|(h, _)| {
                h.bias_a = bias_a;
                h.bias_b = bias_b;
            })
            .ok_or(SolverError::InvalidHandle)?;
        // P-F8: handle-state changes are journaled like activation changes.
        self.journal(
            "set_bias",
            vec![
                JournalArg::Handle(id),
                JournalArg::Number(bias_a),
                JournalArg::Number(bias_b),
            ],
            format!("set_bias(handle={id}, bias1={bias_a}, bias2={bias_b})"),
        );
        Ok(())
    }

    // ------------------------------------------------------------------- solve

    /// Full solve: Newton iteration over every active constraint's residual rows. On
    /// return the active constraint handles carry the outcome as their status (F7):
    /// satisfied constraints flip to `Met`, the rest to `Conflict`. One-body and
    /// least-motion solves are partial problems and do not update statuses.
    pub fn solve(&mut self) -> Result<SolveReport, SolverError> {
        self.journal("solve", Vec::new(), "solve".to_string());
        self.solve_count += 1;
        let before: Vec<(f64, f64, f64)> =
            self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
        let result = self.newton_solve();
        if result.is_ok() {
            self.track_changes(&before);
        }
        // F7: the solve outcome is observable through the handle statuses. On failure
        // the crate's recorded abort outcome resets them at the abort boundary.
        self.update_handle_statuses();
        result
    }

    /// One-body solve: solves only the constraints touching `body`, freezing every other body.
    pub fn solve_body(&mut self, body: usize) -> Result<SolveReport, SolverError> {
        self.journal(
            "solve1body",
            vec![JournalArg::Body(body)],
            format!("solve1body(body={body})"),
        );
        if self.bodies.get(body).is_none() {
            return Err(SolverError::InvalidHandle);
        }
        self.solve_count += 1;
        let before: Vec<(f64, f64, f64)> =
            self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
        let subset: Vec<Constraint2D> = self
            .active_iter(&[])
            .filter(|(_, c)| c.bodies().contains(&body))
            .map(|(_, c)| c.clone())
            .collect();
        // The requested body is the one that moves; every other body is frozen (the old
        // code froze the requested body and moved its neighbours — the documented
        // behavior reversed).
        let movable: Vec<usize> = vec![body];
        let report = self.newton_solve_with(&subset, Some(&movable), None)?;
        self.track_changes(&before);
        Ok(report)
    }

    /// Arms the incremental solve and records the changed set. A body counts as changed
    /// when its current pose differs from the snapshot remembered by
    /// [`RigidBody::save_pose`]; bodies without a snapshot never count as changed.
    pub fn arm_quick_solve(&mut self) {
        self.journal(
            "initialize_light_solve",
            Vec::new(),
            "initialize_light_solve".to_string(),
        );
        self.quick_solve_armed = true;
        self.changed_since_init.clear();
        for (i, b) in self.bodies.iter().enumerate() {
            if b.externally_driven || b.grounded {
                continue;
            }
            if let Some((x, y, a)) = b.saved_pose()
                && (b.x, b.y, b.angle) != (x, y, a)
            {
                self.changed_since_init.push(i);
            }
        }
    }

    /// Incremental solve over the bodies changed since [`Self::arm_quick_solve`].
    /// Fails with `InvalidHandle` when not armed (the crate checks the armed state).
    pub fn quick_solve(&mut self) -> Result<SolveReport, SolverError> {
        self.journal("light_solve", Vec::new(), "light_solve".to_string());
        if !self.quick_solve_armed {
            return Err(SolverError::NullSystem);
        }
        self.solve_count += 1;
        let before: Vec<(f64, f64, f64)> =
            self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
        let changed = self.changed_since_init.clone();
        let subset: Vec<Constraint2D> = self
            .active_iter(&[])
            .filter(|(_, c)| c.bodies().iter().any(|g| changed.contains(g)))
            .map(|(_, c)| c.clone())
            .collect();
        let report = self.newton_solve_with(&subset, None, None)?;
        self.quick_solve_armed = false;
        self.changed_since_init.clear();
        self.track_changes(&before);
        Ok(report)
    }

    /// Parametric solve: computes the parametric-dependency order — each body after
    /// its stored `dependency_a`/`dependency_b` dependencies — validates the dependency
    /// graph (ids in range, no cycles) and passes the order to the solve as the
    /// step-distribution priority: the order weights each body's share of the step
    /// within the shared solve; the bodies are not solved one after another
    /// (UNCERTAIN U-SOL-2: the exact per-body solve semantics are not confirmed).
    pub fn solve_by_dependencies(&mut self) -> Result<SolveReport, SolverError> {
        self.journal(
            "parametric_solve",
            Vec::new(),
            "parametric_solve".to_string(),
        );
        self.solve_count += 1;
        let before: Vec<(f64, f64, f64)> =
            self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
        let order = self.dependency_order()?;
        let cons = self.active_constraints();
        let report = self.newton_solve_with(&cons, None, Some(&order));
        self.track_changes(&before);
        report
    }

    /// Topological order of the bodies over their stored parametric dependencies
    /// (`dependency_a`/`dependency_b`): every dependency precedes its dependent. Rejects
    /// out-of-range dependency ids and dependency cycles with [`SolverError::InvalidHandle`].
    fn dependency_order(&self) -> Result<Vec<usize>, SolverError> {
        let n = self.bodies.len();
        let mut succ: Vec<Vec<usize>> = vec![Vec::new(); n];
        let mut indeg = vec![0usize; n];
        for (i, b) in self.bodies.iter().enumerate() {
            for dep in [b.dependency_a, b.dependency_b].into_iter().flatten() {
                if dep >= n {
                    return Err(SolverError::InvalidHandle);
                }
                succ[dep].push(i);
                indeg[i] += 1;
            }
        }
        let mut queue: Vec<usize> = (0..n).filter(|&i| indeg[i] == 0).collect();
        let mut order: Vec<usize> = Vec::with_capacity(n);
        let mut head = 0;
        while head < queue.len() {
            let u = queue[head];
            head += 1;
            order.push(u);
            for &v in &succ[u] {
                indeg[v] -= 1;
                if indeg[v] == 0 {
                    queue.push(v);
                }
            }
        }
        if order.len() != n {
            // Cycle among the stored dependencies.
            return Err(SolverError::InvalidHandle);
        }
        Ok(order)
    }

    /// Solve with minimal body movement. Replay shape: the crate entry takes the
    /// disturbance tolerance and the restore flag and **returns true unconditionally**.
    /// The crate's assembly-side wrapper passes option 0, redundancy check on,
    /// disturbance tolerance 0.0002 and restore on.
    ///
    /// Model: bodies whose displacement stays within `disturbance_tolerance` keep their
    /// original pose (the disturbance band); with `restore`, a failed solve rolls every body
    /// back to its pre-solve pose. The return value is always `true`.
    pub fn least_motion_solve(&mut self, disturbance_tolerance: f64, restore: bool) -> bool {
        self.least_motion_solve_with(&[], &[], true, &[], disturbance_tolerance, restore)
    }

    /// The crate entry carrying all six inputs (F9): new constraint handles
    /// (one or two), excluded bodies, the disturbed constraint handles, the redundancy
    /// check flag, the disturbance tolerance and the restore flag. The begin journal
    /// record writes all six; the internal effect of the handle/body lists beyond the
    /// disturbance band is unverified (U-SOL-4).
    ///
    /// P-F9 field mapping: the crate models the option field as the disturbed constraint
    /// handles, and models the assembly-side path as passing the option as 0. What the
    /// option selects in the reference solver is not confirmed.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_with(
        &mut self,
        new_cons: &[usize],
        excluded_bodies: &[usize],
        check_redundancy: bool,
        disturbed_cons: &[usize],
        disturbance_tolerance: f64,
        restore: bool,
    ) -> bool {
        self.least_motion_run(
            "min_movement_solve",
            new_cons,
            excluded_bodies,
            check_redundancy,
            disturbed_cons,
            disturbance_tolerance,
            restore,
        )
    }

    /// The equal-constraint variant — same replay shape; which constraint set the
    /// redundancy check covers for this variant is unresolved (UNCERTAIN U-SOL-4). The
    /// crate's assembly-side wrapper passes restore on; the pinned signature keeps that
    /// default.
    pub fn least_motion_solve_equal(&mut self, disturbance_tolerance: f64) -> bool {
        self.least_motion_solve_equal_with(&[], &[], true, &[], disturbance_tolerance, true)
    }

    /// The equal-constraint replay entry carrying all six Rust inputs (F9).
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_equal_with(
        &mut self,
        new_cons: &[usize],
        excluded_bodies: &[usize],
        check_redundancy: bool,
        disturbed_cons: &[usize],
        disturbance_tolerance: f64,
        restore: bool,
    ) -> bool {
        self.least_motion_run(
            "min_movement_solve_for_equal_cons",
            new_cons,
            excluded_bodies,
            check_redundancy,
            disturbed_cons,
            disturbance_tolerance,
            restore,
        )
    }

    /// Shared replay body: journals the six-input begin record, runs the Newton solve,
    /// applies the disturbance band (satisfaction-preserving, F9) or the restore, and
    /// tracks the changes from the committed pose.
    #[allow(clippy::too_many_arguments)]
    fn least_motion_run(
        &mut self,
        entry: &'static str,
        new_cons: &[usize],
        excluded_bodies: &[usize],
        check_redundancy: bool,
        disturbed_cons: &[usize],
        disturbance_tolerance: f64,
        restore: bool,
    ) -> bool {
        // F8/F9: the begin record carries all six Rust inputs — typed (P-F8: each
        // handle, body, flag and number as its own argument) plus the legacy projection.
        // P-F9: the begin record's argument order — handle collection, excluded-body
        // collection, the additional-option input (modelled as disturbed constraint
        // handles), redundancy check, disturbance tolerance, restore flag.
        let mut args: Vec<JournalArg> =
            Vec::with_capacity(new_cons.len() + excluded_bodies.len() + disturbed_cons.len() + 3);
        args.extend(new_cons.iter().map(|&h| JournalArg::Handle(h)));
        args.extend(excluded_bodies.iter().map(|&b| JournalArg::Body(b)));
        args.extend(disturbed_cons.iter().map(|&h| JournalArg::Handle(h)));
        args.push(JournalArg::Flag(check_redundancy));
        args.push(JournalArg::Number(disturbance_tolerance));
        args.push(JournalArg::Flag(restore));
        let rendered = format!(
            "{entry}(new_constraint={}, excluded_bodies={}, disturbed_constraint={}, check_redundancy={check_redundancy}, disturbance_tolerance={disturbance_tolerance}, restore={restore})",
            fmt_id_list(new_cons),
            fmt_id_list(excluded_bodies),
            fmt_id_list(disturbed_cons),
        );
        self.journal(entry, args, rendered);
        self.solve_count += 1;
        let before: Vec<(f64, f64, f64)> =
            self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
        match self.newton_solve() {
            Ok(_) => {
                // Snapshot the Newton result before applying the band.
                let solved: Vec<(f64, f64, f64)> =
                    self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
                // Disturbance band: snap back bodies that moved less than the tolerance
                // (excluded bodies are left alone).
                for (i, b) in self.bodies.iter_mut().enumerate() {
                    let (x0, y0, a0) = before[i];
                    let moved = (b.x - x0).hypot(b.y - y0) + (b.angle - a0).abs();
                    if moved < disturbance_tolerance && !excluded_bodies.contains(&i) {
                        b.x = x0;
                        b.y = y0;
                        b.angle = a0;
                    }
                }
                // F9: the band must not undo a successful correction — if the snapped
                // pose reintroduces a violation, discard the band and keep the Newton
                // result.
                if !self.pose_satisfies_active_set() {
                    for (i, b) in self.bodies.iter_mut().enumerate() {
                        let (x, y, a) = solved[i];
                        b.x = x;
                        b.y = y;
                        b.angle = a;
                    }
                }
            }
            Err(_) if restore => {
                for (i, b) in self.bodies.iter_mut().enumerate() {
                    let (x0, y0, a0) = before[i];
                    b.x = x0;
                    b.y = y0;
                    b.angle = a0;
                }
            }
            Err(_) => {}
        }
        // F9: report the changes from the committed pose (the old path skipped change
        // tracking entirely).
        self.track_changes(&before);
        true
    }

    /// Whether the active constraint set is satisfied at the current pose: angular rows
    /// against `angular_tolerance`, the rest against `linear_tolerance` (the split the solver uses).
    fn pose_satisfies_active_set(&self) -> bool {
        let cons = self.active_constraints();
        let rows: usize = cons.iter().map(Constraint2D::rows).sum();
        let mut residual = vec![0.0f64; rows];
        self.eval_residuals(&cons, &mut residual);
        let mut row_tols = Vec::with_capacity(rows);
        for c in &cons {
            for row in 0..c.rows() {
                row_tols.push(if c.row_is_angular(row) {
                    self.tol.angular_tolerance()
                } else {
                    self.tol.linear_tolerance()
                });
            }
        }
        rows_met(&residual, &row_tols)
    }

    /// Newton iteration. `subset` restricts the constraint set (quick/1-body solves); an
    /// empty subset is an empty problem (converged at the current pose). `movable` names
    /// the bodies the solver may move (`None` = every non-grounded, non-external body).
    /// `priority` optionally weights the step distribution by solve order (see
    /// [`ConstraintSystem::drag_with_priorities`]).
    /// Every body pose is finite (P-F2): a NaN/inf coordinate poisons every residual
    /// it touches, and a path that bypasses evaluation (an empty problem) would report
    /// success over a broken state. Checked before evaluation at each solve entry so
    /// invalid state is rejected before any write or iteration. `skip` excludes one
    /// body — the drag target is about to replace it, and the target itself is
    /// validated finite.
    fn validate_poses(&self, skip: Option<usize>) -> Result<(), SolverError> {
        for (i, b) in self.bodies.iter().enumerate() {
            if Some(i) == skip {
                continue;
            }
            if !b.x.is_finite() || !b.y.is_finite() || !b.angle.is_finite() {
                return Err(SolverError::Numerical);
            }
        }
        Ok(())
    }

    fn newton_solve_with(
        &mut self,
        subset: &[Constraint2D],
        movable: Option<&[usize]>,
        priority: Option<&[usize]>,
    ) -> Result<SolveReport, SolverError> {
        // P-F2: validate the poses BEFORE the empty-problem shortcut below — a solve
        // with nothing to satisfy must not report success over a poisoned state.
        self.validate_poses(None)?;
        // The subset IS the problem: an empty subset (e.g. a quick solve with no changed
        // bodies, or a one-body solve with no constraints touching it) is an empty
        // problem — nothing to satisfy, reported as converged at the current pose. The
        // old code fell back to the whole active set here, solving the entire sketch
        // from a one-body request.
        let cons: Vec<Constraint2D> = subset.to_vec();
        if cons.is_empty() {
            // Empty problem: nothing to satisfy. Reported as converged at the current pose.
            return Ok(SolveReport {
                iterations: 0,
                converged: true,
                final_residual: 0.0,
            });
        }

        // Variable layout: (body index, axis) in body order, restricted to the movable set.
        let mut vars: Vec<(usize, Axis)> = Vec::new();
        for (bi, b) in self.bodies.iter().enumerate() {
            if b.grounded || b.externally_driven {
                continue;
            }
            if let Some(m) = movable
                && !m.contains(&bi)
            {
                continue;
            }
            let s = b.state();
            if s.translation_dof > 0 {
                vars.push((bi, Axis::Tx));
            }
            if s.translation_dof > 1 {
                vars.push((bi, Axis::Ty));
            }
            if s.rotation_dof > 0 {
                vars.push((bi, Axis::Rot));
            }
        }
        let n = vars.len();
        let rows: usize = cons.iter().map(Constraint2D::rows).sum();

        // Per-row tolerances: angular rows compare against `angular_tolerance`, the rest against
        // `linear_tolerance` — the crate's per-row selection rule. (The diagnostics currently
        // compare every row against `linear_tolerance`; identical under the default tolerances.)
        let mut row_tols = Vec::with_capacity(rows);
        let mut row_angular = Vec::with_capacity(rows);
        for c in &cons {
            for row in 0..c.rows() {
                let angular = c.row_is_angular(row);
                row_tols.push(if angular {
                    self.tol.angular_tolerance()
                } else {
                    self.tol.linear_tolerance()
                });
                row_angular.push(angular);
            }
        }

        let mut x = vec![0.0f64; n];
        // Current variable values from the body poses.
        for (vi, &(bi, axis)) in vars.iter().enumerate() {
            let b = &self.bodies[bi];
            x[vi] = match axis {
                Axis::Tx => b.x,
                Axis::Ty => b.y,
                Axis::Rot => b.angle,
            };
        }

        let mut residual = vec![0.0f64; rows];
        let mut jac = vec![0.0f64; rows * n];
        let h = 1e-7;
        let mut iterations = 0;
        let max_iter = 100;

        if n == 0 {
            // Zero DOF: the pose cannot change, but the residuals are still evaluated and
            // reported — an unsatisfied constraint on a fixed system is a genuine failure,
            // not a silent success.
            self.eval_residuals(&cons, &mut residual);
            let final_residual = max_abs_residual(&residual);
            if !final_residual.is_finite() || !rows_met(&residual, &row_tols) {
                return Err(SolverError::NonConvergent { iterations: 0 });
            }
            return Ok(SolveReport {
                iterations: 0,
                converged: true,
                final_residual,
            });
        }

        // Priority weighting: bodies later in the solve order receive a slightly smaller
        // share of the step (the ordering affects which bodies absorb the constraint error
        // when the system is over-constrained). The Jacobian columns are scaled, the step
        // is unscaled after the solve.
        let weight: Vec<f64> = if let Some(order) = priority {
            let m = order.len().max(1);
            vars.iter()
                .map(|&(bi, _)| {
                    // Bodies missing from the order count as last; the position is
                    // clamped so the denominator stays out of division-by-zero territory.
                    let pos = order
                        .iter()
                        .position(|&o| o == bi)
                        .unwrap_or(m - 1)
                        .min(m - 1);
                    1.0 - 0.5 * (pos as f64 / (m - 1).max(1) as f64)
                })
                .collect()
        } else {
            vec![1.0; n]
        };

        // Evaluate at the starting pose before the loop: every update below is followed
        // by a residual evaluation at the pose it writes, so the report describes the
        // pose actually returned (the old loop wrote its final update un-evaluated).
        self.write_state(&vars, &x);
        self.eval_residuals(&cons, &mut residual);
        let mut final_residual = max_abs_residual(&residual);
        if !final_residual.is_finite() {
            // Non-finite residual: the pose is invalid (degenerate geometry); reject.
            return Err(SolverError::NonConvergent { iterations: 0 });
        }
        for iteration in 1..=max_iter {
            iterations = iteration;
            if rows_met(&residual, &row_tols) {
                break;
            }
            // Jacobian by central differences.
            for (vi, &(bi, axis)) in vars.iter().enumerate() {
                let delta = match axis {
                    Axis::Tx => (h, 0.0, 0.0),
                    Axis::Ty => (0.0, h, 0.0),
                    Axis::Rot => (0.0, 0.0, h),
                };
                let (dx, dy, da) = {
                    let b = &self.bodies[bi];
                    (b.x, b.y, b.angle)
                };
                // +h column
                self.set_body_delta(bi, delta);
                let mut r_plus = vec![0.0f64; rows];
                self.eval_residuals(&cons, &mut r_plus);
                // -h column: from pose + h, step -2h to reach pose - h.
                self.set_body_delta(bi, (-2.0 * delta.0, -2.0 * delta.1, -2.0 * delta.2));
                let mut r_minus = vec![0.0f64; rows];
                self.eval_residuals(&cons, &mut r_minus);
                for row in 0..rows {
                    let mut d = r_plus[row] - r_minus[row];
                    if row_angular[row] {
                        // F10: wrapped residuals jump by 2π across the branch cut; wrap
                        // the difference so the central difference sees the slope, not
                        // the cut.
                        let two_pi = 2.0 * std::f64::consts::PI;
                        d = (d + std::f64::consts::PI).rem_euclid(two_pi) - std::f64::consts::PI;
                    }
                    jac[row * n + vi] = d / (2.0 * h);
                }
                // Restore the exact pose (the two perturbations above moved the body).
                self.restore_body_pose(bi, dx, dy, da);
            }

            // Rank-revealing least-squares step for J dx = -r: minimum-norm in both the
            // full-rank and the rank-deficient case, so redundant or inconsistent rows
            // spread the correction instead of discarding it. The priority weights scale
            // the columns before the solve and unscale the step after.
            let mut jac_w = jac.clone();
            for (vi, &w) in weight.iter().enumerate() {
                for row in 0..rows {
                    jac_w[row * n + vi] *= w;
                }
            }
            let neg: Vec<f64> = residual.iter().map(|r| -*r).collect();
            // A non-finite Jacobian entry or an overflowed step is a numerical error,
            // distinct from a legitimately rank-deficient system (whose minimum-norm
            // step is still computed).
            let (dx, _rank) = ls_solve(&jac_w, &neg, rows, n)?;
            let mut moved = false;
            for vi in 0..n {
                let step = dx[vi] / weight[vi];
                if !step.is_finite() {
                    return Err(SolverError::NonConvergent { iterations });
                }
                x[vi] += step;
                moved |= step != 0.0;
            }
            if !moved {
                // The least-squares step cannot reduce the residual any further: the
                // remaining violation is beyond the solver's reach.
                return Err(SolverError::NonConvergent { iterations });
            }
            // Evaluate at the pose the update wrote (see the note above the loop).
            self.write_state(&vars, &x);
            self.eval_residuals(&cons, &mut residual);
            final_residual = max_abs_residual(&residual);
            if !final_residual.is_finite() {
                return Err(SolverError::NonConvergent { iterations });
            }
        }

        // Every loop exit either failed or left the final pose evaluated, so the
        // convergence verdict below describes the pose actually returned.
        let converged = final_residual.is_finite() && rows_met(&residual, &row_tols);
        if !converged {
            return Err(SolverError::NonConvergent { iterations });
        }
        Ok(SolveReport {
            iterations,
            converged: true,
            final_residual,
        })
    }

    /// Evaluate the residual rows of `cons` at the current body poses into `residual`
    /// (resized to the total row count).
    fn eval_residuals(&self, cons: &[Constraint2D], residual: &mut Vec<f64>) {
        let pose = pose_fn(&self.bodies, &self.radii);
        let mut off = 0;
        for c in cons {
            c.residuals(off, &pose, residual);
            off += c.rows();
        }
    }

    /// Convenience wrapper over the full active constraint set.
    fn newton_solve(&mut self) -> Result<SolveReport, SolverError> {
        let cons = self.active_constraints();
        self.newton_solve_with(&cons, None, None)
    }

    /// The single constraint selection (P-F1): active handles in system order,
    /// optionally minus the excluded handle ids.
    /// Every path that picks the constraints a solve or diagnostic works on goes
    /// through here, so the active/exclusion predicate cannot drift between paths.
    fn active_iter(
        &self,
        excluded: &[usize],
    ) -> impl Iterator<Item = (&ConstraintHandle, &Constraint2D)> {
        self.constraints
            .iter()
            .filter(move |(h, _)| h.active && !excluded.contains(&h.id))
            .map(|(h, c)| (h, c))
    }

    /// The active constraints, in system order — the single selection used by solving,
    /// Jacobian construction and diagnostics.
    fn active_constraints(&self) -> Vec<Constraint2D> {
        self.active_iter(&[]).map(|(_, c)| c.clone()).collect()
    }

    fn write_state(&mut self, vars: &[(usize, Axis)], x: &[f64]) {
        for (vi, &(bi, axis)) in vars.iter().enumerate() {
            let b = &mut self.bodies[bi];
            match axis {
                Axis::Tx => b.x = x[vi],
                Axis::Ty => b.y = x[vi],
                Axis::Rot => b.angle = x[vi],
            }
        }
    }

    fn set_body_delta(&mut self, body: usize, delta: (f64, f64, f64)) {
        let b = &mut self.bodies[body];
        b.x += delta.0;
        b.y += delta.1;
        b.angle += delta.2;
    }

    fn restore_body_pose(&mut self, body: usize, x: f64, y: f64, a: f64) {
        let b = &mut self.bodies[body];
        b.x = x;
        b.y = y;
        b.angle = a;
    }

    fn track_changes(&mut self, before: &[(f64, f64, f64)]) {
        self.last_moved_bodies.clear();
        for (i, b) in self.bodies.iter().enumerate() {
            let (x0, y0, a0) = before[i];
            if (b.x, b.y, b.angle) != (x0, y0, a0) {
                self.last_moved_bodies.push(i);
            }
        }
    }

    /// Moves the dragged body toward `target` while the rest of the system follows.
    /// The dragged body is pinned (externally positioned) for the duration of the solve.
    pub fn drag(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Result<SolveReport, SolverError> {
        self.drag_with_priority(body, target, None)
    }

    /// [`Self::drag`] with an explicit solve-order priority (used by
    /// [`Self::drag_with_priorities`]).
    fn drag_with_priority(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
        priority: Option<&[usize]>,
    ) -> Result<SolveReport, SolverError> {
        // P-F8: drag carries the body and the full target — HEAD journaled a bare
        // "drag" with no arguments.
        self.journal(
            "drag",
            vec![
                JournalArg::Body(body),
                JournalArg::Number(target.0),
                JournalArg::Number(target.1),
                JournalArg::Number(target.2),
            ],
            format!(
                "drag(body={body}, target=({},{},{}))",
                target.0, target.1, target.2
            ),
        );
        if self.bodies.get(body).is_none() {
            return Err(SolverError::InvalidHandle);
        }
        // Validate the target before it is written: a non-finite target would pin the
        // body at NaN — and with no active rows the empty-problem path never evaluates
        // the pose, so the old code wrote the NaN and returned success.
        if !target.0.is_finite() || !target.1.is_finite() || !target.2.is_finite() {
            return Err(SolverError::Numerical);
        }
        // P-F2: the rest of the system is validated before the target is written — the
        // dragged body's own pose is excluded because the target replaces it (and the
        // target is finite above).
        self.validate_poses(Some(body))?;
        self.solve_count += 1;
        // Snapshot BEFORE applying the target: the dragged body's own movement is part
        // of the change tracking (the old code snapshotted after the move, so a
        // successful drag never reported the dragged body as changed).
        let before: Vec<(f64, f64, f64)> =
            self.bodies.iter().map(|b| (b.x, b.y, b.angle)).collect();
        // N3/P-F4: save the prior flag — the caller may have pinned the body before
        // the drag, and an unconditional clear on exit would make it movable.
        let prior = self.bodies[body].externally_driven;
        {
            let b = &mut self.bodies[body];
            b.externally_driven = true;
            b.x = target.0;
            b.y = target.1;
            b.angle = target.2;
        }
        // The dragged body is excluded from the variable set by its
        // `externally_driven` flag; the rest of the system follows.
        let cons = self.active_constraints();
        let report = self.newton_solve_with(&cons, None, priority);
        // The flag is restored to its PRIOR value on every return path — including the
        // failure path, where the old code left the body pinned as externally positioned.
        self.bodies[body].externally_driven = prior;
        self.track_changes(&before);
        report
    }

    /// Drag honouring the bodies' `solve_rank` — the computed
    /// order is fed to the drag solve as the step-distribution priority, weighting
    /// each body's share of the step within the shared solve; the bodies are not
    /// moved one after another. The ordering affects which bodies absorb the
    /// constraint error when the system is over-constrained during the drag.
    pub fn drag_with_priorities(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
    ) -> Result<SolveReport, SolverError> {
        self.journal(
            "prioritized_drag",
            vec![
                JournalArg::Body(body),
                JournalArg::Number(target.0),
                JournalArg::Number(target.1),
                JournalArg::Number(target.2),
            ],
            format!(
                "prioritized_drag(body={body}, target=({},{},{}))",
                target.0, target.1, target.2
            ),
        );
        let mut order: Vec<usize> = (0..self.bodies.len()).collect();
        order.sort_by_key(|&i| self.bodies[i].solve_rank);
        self.solve_order = order.clone();
        self.drag_with_priority(body, target, Some(&order))
    }

    /// Hybrid drag with pre- and post-drag hooks: the pre-hook runs, the drag solve runs,
    /// the post-hook runs. Hooks are closures supplied by the caller.
    pub fn drag_with_hooks(
        &mut self,
        body: usize,
        target: (f64, f64, f64),
        pre: impl FnOnce(&mut Self),
        post: impl FnOnce(&mut Self),
    ) -> Result<SolveReport, SolverError> {
        self.journal(
            "hybrid_drag",
            vec![
                JournalArg::Body(body),
                JournalArg::Number(target.0),
                JournalArg::Number(target.1),
                JournalArg::Number(target.2),
            ],
            format!(
                "hybrid_drag(body={body}, target=({},{},{}))",
                target.0, target.1, target.2
            ),
        );
        pre(self);
        let report = self.drag(body, target);
        post(self);
        report
    }

    /// Moves every free body radially away from the system centroid by
    /// `explode_factor × (position − centroid)`.
    pub fn explode(&mut self, factor: f64) {
        if self.bodies.is_empty() {
            // P-F8: typed record — the factor is the call argument; the affected bodies
            // are an outcome and stay in the legacy projection only.
            self.journal(
                "explode",
                vec![JournalArg::Number(factor)],
                format!("explode({factor}): no bodies"),
            );
            return;
        }
        let n = self.bodies.len() as f64;
        let cx: f64 = self.bodies.iter().map(|b| b.x).sum::<f64>() / n;
        let cy: f64 = self.bodies.iter().map(|b| b.y).sum::<f64>() / n;
        let mut moved: Vec<usize> = Vec::new();
        for (i, b) in self.bodies.iter_mut().enumerate() {
            if b.grounded || b.externally_driven {
                continue;
            }
            b.x += factor * (b.x - cx);
            b.y += factor * (b.y - cy);
            moved.push(i);
        }
        // F8: structured record — call name plus the arguments and the affected bodies.
        let ids = if moved.is_empty() {
            "none".to_string()
        } else {
            moved
                .iter()
                .map(usize::to_string)
                .collect::<Vec<_>>()
                .join(",")
        };
        self.journal(
            "explode",
            vec![JournalArg::Number(factor)],
            format!("explode({factor}): moved bodies {ids}"),
        );
    }

    /// Records the explode factor in the journal.
    pub fn set_explosion_scale(&mut self, factor: f64) {
        // P-F8: the factor is journaled — HEAD dropped the argument entirely, so
        // different factors produced identical records.
        self.journal(
            "set_explode_factor",
            vec![JournalArg::Number(factor)],
            format!("set_explode_factor({factor})"),
        );
    }

    /// Groups bodies connected through constraints (union-find over the
    /// constraint geom pairs); grounded bodies anchor their group. Returns the groups.
    #[must_use]
    pub fn rigid_clusters(&self) -> Vec<Vec<usize>> {
        let mut parent: Vec<usize> = (0..self.bodies.len()).collect();
        /// P2: iterative walk to the root, then re-point every visited node. The
        /// recursive form recursed once per parent-chain link; a chain of
        /// sequential two-body constraints builds a parent chain as deep as the
        /// chain itself (compression never runs inside the union loop), so long
        /// chains exhausted the debug-build stack.
        fn find(p: &mut [usize], i: usize) -> usize {
            let mut root = i;
            while p[root] != root {
                root = p[root];
            }
            let mut cur = i;
            while cur != root {
                let next = p[cur];
                p[cur] = root;
                cur = next;
            }
            root
        }
        for (_, c) in &self.constraints {
            let bs = c.bodies();
            for i in 0..bs.len() {
                for j in (i + 1)..bs.len() {
                    let ra = find(&mut parent, bs[i]);
                    let rb = find(&mut parent, bs[j]);
                    if ra != rb {
                        parent[ra] = rb;
                    }
                }
            }
        }
        let mut groups: HashMap<usize, Vec<usize>> = HashMap::new();
        for i in 0..self.bodies.len() {
            groups.entry(find(&mut parent, i)).or_default().push(i);
        }
        let mut out: Vec<Vec<usize>> = groups.into_values().collect();
        out.sort_by_key(|g| g[0]);
        out
    }

    /// Flatten 3D bodies into the 2D system.
    /// This crate is 2D-only, so the operation is the identity; registered UNCERTAIN
    /// (U-SOL-3) until the 3D creators land.
    pub fn flatten(&mut self) -> bool {
        self.journal("flatten", Vec::new(), "flatten".to_string());
        true
    }

    /// Convert bodies between the global and the
    /// sketch-local frame. With an identity sketch placement (this crate has no document
    /// frame yet) both are the identity; UNCERTAIN (U-SOL-3).
    pub fn to_global_frames(&mut self) -> bool {
        self.journal(
            "globalize_bodies",
            Vec::new(),
            "globalize_bodies".to_string(),
        );
        true
    }

    /// See `to_global_frames`.
    pub fn to_local_frames(&mut self) -> bool {
        self.journal("localize_bodies", Vec::new(), "localize_bodies".to_string());
        true
    }

    // ----------------------------------------------------------------- queries

    /// True when every residual row of `c` is finite and within its per-row tolerance
    /// (angular rows against `angular_tolerance`, the rest against `linear_tolerance`) — the same verdict
    /// the solve applies to its final pose. Non-finite rows (F6 poisoning) count as
    /// unsatisfied.
    fn rows_satisfied(&self, c: &Constraint2D, rows: &[f64]) -> bool {
        (0..c.rows()).all(|row| {
            let tol = if c.row_is_angular(row) {
                self.tol.angular_tolerance()
            } else {
                self.tol.linear_tolerance()
            };
            rows[row].is_finite() && rows[row].abs() <= tol
        })
    }

    /// Evaluate one active constraint's residual rows at the current pose.
    fn residual_rows_at_pose(&self, c: &Constraint2D) -> Vec<f64> {
        let pose = pose_fn(&self.bodies, &self.radii);
        let mut rows = vec![0.0f64; c.rows()];
        c.residuals(0, &pose, &mut rows);
        rows
    }

    /// F7: the solve outcome recorded on the handles — every active constraint is
    /// evaluated at the current pose; satisfied rows flip the handle to `Met`, an
    /// unsatisfied one to `Conflict`. Inactive handles keep their status.
    fn update_handle_statuses(&mut self) {
        let pose = pose_fn(&self.bodies, &self.radii);
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        for (h, c) in self.constraints.iter_mut() {
            // Mirrors [`ConstraintSystem::active_iter`] — the mutable pass cannot go through
            // the shared iterator (it writes the handle status), so the predicate is
            // restated here.
            if !h.active {
                continue;
            }
            let mut rows = vec![0.0f64; c.rows()];
            c.residuals(0, &pose, &mut rows);
            let satisfied = (0..c.rows()).all(|row| {
                let tol = if c.row_is_angular(row) { ang } else { lin };
                rows[row].is_finite() && rows[row].abs() <= tol
            });
            h.status = if satisfied {
                ConstraintStatus::Met
            } else {
                ConstraintStatus::Conflict
            };
        }
    }

    /// Whether every active constraint's residual rows are finite and within
    /// their per-row tolerance.
    #[must_use]
    pub fn all_constraints_met(&self) -> bool {
        for (_, c) in self.active_iter(&[]) {
            let rows = self.residual_rows_at_pose(c);
            if !self.rows_satisfied(c, &rows) {
                return false;
            }
        }
        true
    }

    /// The handles whose residual rows are not satisfied.
    #[must_use]
    pub fn unmet_constraints(&self) -> Vec<ConstraintHandle> {
        let mut out = Vec::new();
        for (h, c) in self.active_iter(&[]) {
            let rows = self.residual_rows_at_pose(c);
            if !self.rows_satisfied(c, &rows) {
                out.push(h.clone());
            }
        }
        out
    }

    /// Per-body freedom report: per-body DOF count versus independent
    /// constraints. Both variants share one rank-wise computation (P-F7): each
    /// movable body's status comes from the projection of the Jacobian
    /// null space onto the body's DOF columns, the FULL active Jacobian and its
    /// null space rebuilt per body (exclusions applied BEFORE the Jacobian is
    /// formed) — redundant rows no longer count
    /// as independent, and motion coupled through a free partner is not frozen.
    /// `independent_constraints` is how many of the body's DOF the constraint
    /// set removes (`dof - motion`); `constrained` means the body retains no
    /// motion at all. A non-finite Jacobian propagates as
    /// [`SolverError::Numerical`] rather than answering silently. The rank-wise
    /// truth is registered UNCERTAIN U-SOL-2; [`ConstraintSystem::retained_motion`]
    /// is the per-body diagnostic behind it.
    pub fn body_freedom_report(&self, quick: bool) -> Result<Vec<BodyStatus>, SolverError> {
        let _ = quick;
        self.body_freedom_report_excluding(&[])
    }

    /// As [`ConstraintSystem::body_freedom_report`], with an explicit exclusion set
    /// of constraint handle ids: excluded constraints are dropped BEFORE the Jacobian is formed, so they contribute no rows.
    pub fn body_freedom_report_excluding(
        &self,
        excluded: &[usize],
    ) -> Result<Vec<BodyStatus>, SolverError> {
        let cons: Vec<Constraint2D> = self.active_iter(excluded).map(|(_, c)| c.clone()).collect();
        let vars = self.free_body_vars();
        let mut out = Vec::new();
        for (i, b) in self.bodies.iter().enumerate() {
            let s = b.state();
            let motion = if b.grounded || b.externally_driven {
                0
            } else {
                let start = vars.iter().take_while(|&&(bi, _)| bi < i).count();
                let end = start + vars[start..].iter().take_while(|&&(bi, _)| bi == i).count();
                self.projected_motion(&cons, &vars, start, end)?
            };
            out.push(BodyStatus {
                body: i,
                dof: s.dof,
                independent_constraints: s.dof.saturating_sub(motion),
                constrained: motion == 0,
            });
        }
        Ok(out)
    }

    /// Constraints that cannot be satisfied simultaneously — modelled
    /// as the failed-constraint list after a solve attempt that did not converge.
    #[must_use]
    pub fn inconsistent_constraints(&self) -> Vec<ConstraintHandle> {
        self.unmet_constraints()
    }

    /// Conflicts for a single body — the active
    /// constraints touching it whose residual rows are not satisfied at the current
    /// pose. Satisfied (including redundant) touching constraints are not conflicts
    /// (F7: the query used to return every touching handle).
    #[must_use]
    pub fn conflicts_for_body(&self, body: usize) -> Vec<ConstraintHandle> {
        self.active_iter(&[])
            .filter(|(_, c)| c.bodies().contains(&body))
            .filter(|(_, c)| {
                let rows = self.residual_rows_at_pose(c);
                !self.rows_satisfied(c, &rows)
            })
            .map(|(h, _)| h.clone())
            .collect()
    }

    /// Fully constrained check: the system is fully constrained when the constraint Jacobian
    /// has full column rank (every DOF is removed by some independent constraint). A
    /// non-finite Jacobian cannot certify the check: it propagates as
    /// [`SolverError::Numerical`] rather than answering silently.
    pub fn is_fully_constrained(&self) -> Result<bool, SolverError> {
        let n: usize = self
            .bodies
            .iter()
            .filter(|b| !b.grounded && !b.externally_driven)
            .map(|b| b.state().dof)
            .sum();
        if n == 0 {
            return Ok(true);
        }
        let rank = self.jacobian_rank()?;
        Ok(rank >= n)
    }

    /// Constraint Jacobian (rows × vars) at the current pose, by central differences.
    /// Angular rows have their difference wrapped into [-π, π) (F10), so a branch cut
    /// does not corrupt the slope. Shared by the rank diagnostics
    /// ([`ConstraintSystem::jacobian_rank`], [`ConstraintSystem::projected_motion`]).
    fn build_jacobian(&self, cons: &[Constraint2D], vars: &[(usize, Axis)]) -> Vec<f64> {
        let rows: usize = cons.iter().map(Constraint2D::rows).sum();
        let n = vars.len();
        let mut jac = vec![0.0f64; rows * n];
        if n == 0 || rows == 0 {
            return jac;
        }
        let angular: Vec<bool> = cons
            .iter()
            .flat_map(|c| (0..c.rows()).map(|r| c.row_is_angular(r)))
            .collect();
        let h = 1e-7;
        let mut saved = self.clone();
        for (vi, &(bi, axis)) in vars.iter().enumerate() {
            let delta = match axis {
                Axis::Tx => (h, 0.0, 0.0),
                Axis::Ty => (0.0, h, 0.0),
                Axis::Rot => (0.0, 0.0, h),
            };
            let (x0, y0, a0) = {
                let b = &saved.bodies[bi];
                (b.x, b.y, b.angle)
            };
            saved.set_body_delta(bi, delta);
            let mut r_plus = vec![0.0f64; rows];
            saved.eval_residuals(cons, &mut r_plus);
            // -h column: from pose + h, step -2h to reach pose - h.
            saved.set_body_delta(bi, (-2.0 * delta.0, -2.0 * delta.1, -2.0 * delta.2));
            let mut r_minus = vec![0.0f64; rows];
            saved.eval_residuals(cons, &mut r_minus);
            for row in 0..rows {
                let mut d = r_plus[row] - r_minus[row];
                if angular[row] {
                    let two_pi = 2.0 * std::f64::consts::PI;
                    d = (d + std::f64::consts::PI).rem_euclid(two_pi) - std::f64::consts::PI;
                }
                jac[row * n + vi] = d / (2.0 * h);
            }
            saved.restore_body_pose(bi, x0, y0, a0);
        }
        jac
    }

    /// DOF variables of every movable body, in body order — the variable layout the
    /// solves and the rank diagnostics share.
    fn free_body_vars(&self) -> Vec<(usize, Axis)> {
        let mut vars: Vec<(usize, Axis)> = Vec::new();
        for (bi, b) in self.bodies.iter().enumerate() {
            if b.grounded || b.externally_driven {
                continue;
            }
            let s = b.state();
            if s.translation_dof > 0 {
                vars.push((bi, Axis::Tx));
            }
            if s.translation_dof > 1 {
                vars.push((bi, Axis::Ty));
            }
            if s.rotation_dof > 0 {
                vars.push((bi, Axis::Rot));
            }
        }
        vars
    }

    /// Jacobian rank at the current pose over the ACTIVE constraints and every movable
    /// body's DOF (Gaussian elimination, no solve). Shares the numerical-rank policy of
    /// [`ls_solve`]; a non-finite Jacobian propagates as [`SolverError::Numerical`].
    fn jacobian_rank(&self) -> Result<usize, SolverError> {
        let vars = self.free_body_vars();
        let cons = self.active_constraints();
        let rows: usize = cons.iter().map(Constraint2D::rows).sum();
        if vars.is_empty() || rows == 0 {
            return Ok(0);
        }
        let jac = self.build_jacobian(&cons, &vars);
        // Rank only: the solution is discarded, the pivot count is the answer.
        let (_, rank) = ls_solve(&jac, &vec![0.0; rows], rows, vars.len())?;
        Ok(rank)
    }

    /// Dimension of the projection of the FULL active Jacobian's null space onto
    /// the variable columns `start..end` (P-F7): how many independent directions
    /// the bodies in that span can still move while every active constraint stays
    /// satisfied. The remaining bodies are NOT frozen — they are free to
    /// compensate, so coupled motion (two free bodies translating together)
    /// counts. Exclusions must be applied by the caller BEFORE the Jacobian is
    /// formed. Shares the numerical-rank policy of [`ls_solve`]; a non-finite
    /// Jacobian propagates as [`SolverError::Numerical`].
    fn projected_motion(
        &self,
        cons: &[Constraint2D],
        vars: &[(usize, Axis)],
        start: usize,
        end: usize,
    ) -> Result<usize, SolverError> {
        if end <= start || vars.is_empty() {
            return Ok(0);
        }
        let rows: usize = cons.iter().map(Constraint2D::rows).sum();
        let jac = self.build_jacobian(cons, vars);
        let basis = null_space(&jac, rows, vars.len())?;
        let k = basis[0].len();
        if k == 0 {
            return Ok(0);
        }
        // The projected directions' dimension: the rank of the basis restricted
        // to the span's columns.
        let mut sub = vec![0.0f64; (end - start) * k];
        for r in start..end {
            for c in 0..k {
                sub[(r - start) * k + c] = basis[r][c];
            }
        }
        let (_, rank) = ls_solve(&sub, &vec![0.0; end - start], end - start, k)?;
        Ok(rank)
    }

    /// Retained motion of one body (F7/P-F7): the dimension of the projection of
    /// the FULL active constraint Jacobian's null space onto the body's own DOF
    /// columns — how many independent directions the body can still move while
    /// every active constraint stays satisfied. The other bodies are NOT frozen:
    /// two free bodies joined at their origins translate together, and each
    /// query reports that coupled translation. `Ok(None)` for an unknown body;
    /// grounded and externally positioned bodies retain none. Shares the
    /// numerical-rank policy of [`ls_solve`]; a non-finite Jacobian propagates as
    /// [`SolverError::Numerical`] rather than answering silently.
    pub fn retained_motion(&self, body: usize) -> Result<Option<usize>, SolverError> {
        let Some(b) = self.bodies.get(body) else {
            return Ok(None);
        };
        if b.grounded || b.externally_driven {
            return Ok(Some(0));
        }
        // The body's variable columns are contiguous in the `free_body_vars`
        // layout (variables are pushed in body order).
        let vars = self.free_body_vars();
        let start = vars.iter().take_while(|&&(bi, _)| bi < body).count();
        let end = start
            + vars[start..]
                .iter()
                .take_while(|&&(bi, _)| bi == body)
                .count();
        if end <= start {
            return Ok(Some(0));
        }
        let cons = self.active_constraints();
        let motion = self.projected_motion(&cons, &vars, start, end)?;
        Ok(Some(motion))
    }

    /// Bodies whose pose changed in the last solve.
    #[must_use]
    pub fn moved_bodies(&self) -> &[usize] {
        &self.last_moved_bodies
    }

    /// True when the last solve moved at least one body.
    #[must_use]
    pub fn solve_moved_anything(&self) -> bool {
        !self.last_moved_bodies.is_empty()
    }

    /// Total solves since creation.
    #[must_use]
    pub fn solve_count(&self) -> u64 {
        self.solve_count
    }

    /// The body order recorded by [`Self::drag_with_priorities`] (empty until the first
    /// prioritized drag).
    #[must_use]
    pub fn solve_order(&self) -> &[usize] {
        &self.solve_order
    }

    // ----------------------------------------------------------- system flags

    /// Sets the auto-constraining flag.
    pub fn set_infer_constraints(&mut self, value: bool) {
        self.infers_constraints = value;
    }

    /// Getter.
    #[must_use]
    pub fn infers_constraints(&self) -> bool {
        self.infers_constraints
    }

    /// Constraint failure analysis — same observable as `unmet_constraints`.
    #[must_use]
    pub fn failure_report(&self) -> Vec<ConstraintHandle> {
        self.unmet_constraints()
    }

    /// Bodies no constraint touches.
    #[must_use]
    pub fn leaf_bodies(&self) -> Vec<usize> {
        (0..self.bodies.len())
            .filter(|&i| {
                !self
                    .constraints
                    .iter()
                    .any(|(_, c)| c.bodies().contains(&i))
            })
            .collect()
    }

    /// Sets whether an interrupt tester is present.
    pub fn set_interruptible(&mut self, value: bool) {
        self.interruptible = value;
    }

    /// Getter.
    #[must_use]
    pub fn is_interruptible(&self) -> bool {
        self.interruptible
    }

    /// Sets the over-constraint check flag.
    pub fn set_overconstraint_check(&mut self, value: bool) {
        self.overconstraint_check = value;
    }

    /// Getter.
    #[must_use]
    pub fn overconstraint_check(&self) -> bool {
        self.overconstraint_check
    }

    /// Sets the system's creation instant (crate-stored).
    pub fn set_created_at(&mut self, t: std::time::SystemTime) {
        self.created_at = Some(t);
    }

    /// Getter.
    #[must_use]
    pub fn created_at(&self) -> Option<std::time::SystemTime> {
        self.created_at
    }

    /// Assigns ids to bodies that lack one (the crate assigns at creation, so
    /// this is the identity — kept for API parity).
    pub fn assign_body_ids(&mut self) {
        for (i, b) in self.bodies.iter_mut().enumerate() {
            b.id = i;
        }
    }

    // ------------------------------------------------------------ groups/misc

    /// Creates a body group. The id is the stable slot index; it is never reused after a
    /// delete (N5).
    pub fn add_group(&mut self, bodies: Vec<usize>) -> usize {
        let id = self.next_group;
        self.next_group += 1;
        self.groups.push(Some(bodies));
        id
    }

    /// Deletes a body group. The slot is emptied but kept: surviving group ids do not shift
    /// (N5). A second delete of the same id — or any id that never existed — is
    /// `InvalidHandle`.
    pub fn remove_group(&mut self, id: usize) -> Result<(), SolverError> {
        match self.groups.get_mut(id) {
            Some(slot @ Some(_)) => {
                *slot = None;
                Ok(())
            }
            _ => Err(SolverError::InvalidHandle),
        }
    }

    /// The body indices of a group; `None` for a deleted or nonexistent id.
    #[must_use]
    pub fn group_bodies(&self, id: usize) -> Option<&[usize]> {
        self.groups
            .get(id)
            .and_then(Option::as_ref)
            .map(Vec::as_slice)
    }

    /// Sets both tolerances.
    pub fn set_tolerances(&mut self, lin: f64, ang: f64) {
        self.tol.set_tolerances(lin, ang);
    }

    /// Getter.
    #[must_use]
    pub fn linear_tolerance(&self) -> f64 {
        self.tol.linear_tolerance()
    }

    /// Getter.
    #[must_use]
    pub fn angular_tolerance(&self) -> f64 {
        self.tol.angular_tolerance()
    }

    /// Tol access.
    #[must_use]
    pub fn tol(&self) -> &Tolerances {
        &self.tol
    }

    /// Sets the host application id.
    pub fn set_host_id(&mut self, id: u32) {
        self.host_id = id;
    }

    /// Getter.
    #[must_use]
    pub fn host_id(&self) -> u32 {
        self.host_id
    }

    /// Sets whether the first dimension is supported.
    pub fn set_first_dimension_support(&mut self, value: bool) {
        self.first_dimension_support = value;
    }

    /// Getter.
    #[must_use]
    pub fn first_dimension_support(&self) -> bool {
        self.first_dimension_support
    }

    /// Sets whether an external collision detector is present.
    pub fn set_collision_detection(&mut self, value: bool) {
        self.collision_detection = value;
    }

    /// Getter.
    #[must_use]
    pub fn collision_detection(&self) -> bool {
        self.collision_detection
    }

    /// Whether the external profile is rigid.
    #[must_use]
    pub fn is_external_profile_rigid(&self) -> bool {
        self.external_profile_rigid
    }

    /// Turns the crate's journal on or off — when on, the crate journals the recorded
    /// calls (mutations and solve entries) as structured records, keeping an ordered
    /// call log (the reference transcript format is not confirmed — U-SOL-3).
    pub fn set_journaling(&mut self, value: bool) {
        self.journaling = value;
    }

    /// Sets the transcript manager name.
    pub fn set_journal_sink(&mut self, mgr: Option<String>) {
        self.journal_sink = mgr;
    }

    /// Getter for the transcript manager name.
    #[must_use]
    pub fn journal_sink(&self) -> Option<&str> {
        self.journal_sink.as_deref()
    }

    /// The journal collected so far (P-F8: typed records — call name plus the complete
    /// arguments and object identities).
    #[must_use]
    pub fn transcript(&self) -> &[JournalRecord] {
        &self.transcript
    }

    /// The version string. The reference solver reports a fixed build string; the
    /// crate default is its own package version. The reference offers no version
    /// setter, so the host-settable round trip stays a crate convention (U-SOL-8,
    /// resolved).
    #[must_use]
    pub fn solver_version(&self) -> &str {
        &self.version
    }

    /// Setter for the version string (test/host hook).
    pub fn set_solver_version(&mut self, v: impl Into<String>) {
        self.version = v.into();
    }

    fn journal(&mut self, call: &'static str, args: Vec<JournalArg>, rendered: String) {
        if self.journaling {
            self.transcript.push(JournalRecord {
                call,
                args,
                rendered,
            });
        }
    }
}

fn set_geom(c: &mut Constraint2D, g: crate::constraints::BodyPair) {
    match c {
        Constraint2D::PointPointDistance { geom, .. }
        | Constraint2D::PointLineDistance { geom, .. }
        | Constraint2D::DirectionAngle { geom, .. }
        | Constraint2D::EqualRadii { geom }
        | Constraint2D::CoincidentPoints { geom, .. }
        | Constraint2D::Perpendicular { geom, .. }
        | Constraint2D::Parallel { geom, .. }
        | Constraint2D::TangentCircles { geom, .. }
        | Constraint2D::PointOnLine { geom, .. }
        | Constraint2D::MirroredPoints { geom, .. } => *geom = g,
    }
}

fn remap_geom(g: &mut crate::constraints::BodyPair, removed: usize, f: impl Fn(usize) -> usize) {
    if let Some(a) = g.body_a {
        if a == removed {
            g.body_a = None;
        } else if a > removed {
            g.body_a = Some(f(a));
        }
    }
    if let Some(b) = g.body_b {
        if b == removed {
            g.body_b = None;
        } else if b > removed {
            g.body_b = Some(f(b));
        }
    }
}

/// Remap every body index a constraint carries: the `geom` pair plus the per-variant body
/// fields (`point_body`, `line1_body`, `line2_body`). Constraints whose indices were all
/// removed by a body deletion never reach this function.
fn remap_body_indices(c: &mut Constraint2D, removed: usize, f: impl Fn(usize) -> usize) {
    let mut g = c.geom();
    remap_geom(&mut g, removed, &f);
    set_geom(c, g);
    match c {
        Constraint2D::PointLineDistance {
            point_body,
            line1_body,
            line2_body,
            ..
        } => {
            *point_body = f(*point_body);
            *line1_body = f(*line1_body);
            *line2_body = f(*line2_body);
        }
        Constraint2D::MirroredPoints {
            line1_body,
            line2_body,
            ..
        } => {
            *line1_body = f(*line1_body);
            *line2_body = f(*line2_body);
        }
        _ => {}
    }
}

/// Journal-record rendering of an id list: `none` when empty, otherwise the comma-joined
/// ids (F8/F9 least-motion begin record).
fn fmt_id_list(ids: &[usize]) -> String {
    if ids.is_empty() {
        "none".to_string()
    } else {
        ids.iter()
            .map(usize::to_string)
            .collect::<Vec<_>>()
            .join(",")
    }
}

/// P-F8: the typed construction arguments of a constraint — the variant name, the body
/// operands it evaluates against, and the variant's scalar arguments (target value,
/// signed/internal flag). Local points are geometry detail, not object identity; the
/// record keeps the operand bodies and the scalars that change the residual.
fn constraint_journal_args(c: &Constraint2D) -> Vec<JournalArg> {
    let mut args = vec![JournalArg::Text(c.kind_name())];
    let mut push_geom = |g: crate::constraints::BodyPair| {
        if let Some(i) = g.body_a {
            args.push(JournalArg::Body(i));
        }
        if let Some(i) = g.body_b {
            args.push(JournalArg::Body(i));
        }
    };
    match c {
        Constraint2D::PointPointDistance {
            geom,
            value,
            signed,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
            args.push(JournalArg::Flag(*signed));
        }
        Constraint2D::PointLineDistance {
            geom,
            point_body,
            line1_body,
            line2_body,
            value,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*point_body));
            args.push(JournalArg::Body(*line1_body));
            args.push(JournalArg::Body(*line2_body));
            args.push(JournalArg::Number(*value));
        }
        Constraint2D::DirectionAngle { geom, value, .. } => {
            push_geom(*geom);
            args.push(JournalArg::Number(*value));
        }
        Constraint2D::EqualRadii { geom } => push_geom(*geom),
        Constraint2D::CoincidentPoints { geom, .. } => push_geom(*geom),
        Constraint2D::Perpendicular { geom, .. } => push_geom(*geom),
        Constraint2D::Parallel { geom, .. } => push_geom(*geom),
        Constraint2D::TangentCircles { geom, internal } => {
            push_geom(*geom);
            args.push(JournalArg::Flag(*internal));
        }
        Constraint2D::PointOnLine { geom, .. } => push_geom(*geom),
        Constraint2D::MirroredPoints {
            geom,
            line1_body,
            line2_body,
            ..
        } => {
            push_geom(*geom);
            args.push(JournalArg::Body(*line1_body));
            args.push(JournalArg::Body(*line2_body));
        }
    }
    args
}

/// Largest absolute residual, non-finite-propagating. `f64::max` returns the non-NaN
/// operand, so a plain fold erases a NaN as soon as a later finite row arrives
/// (`NaN.max(0.0)` yields `0.0`) and reports a finite residual for a poisoned pose.
/// Here a NaN is terminal (the result stays NaN whatever follows) and an infinity
/// dominates every finite maximum, so the satisfaction checks reject the pose instead.
fn max_abs_residual(residual: &[f64]) -> f64 {
    residual.iter().fold(0.0f64, |a, r| {
        if r.is_nan() || a.is_nan() {
            f64::NAN
        } else {
            a.max(r.abs())
        }
    })
}

/// Every residual row within its tolerance.
fn rows_met(residual: &[f64], row_tols: &[f64]) -> bool {
    residual
        .iter()
        .zip(row_tols)
        .all(|(r, tol)| r.abs() <= *tol)
}

/// 2-norm of column `col` of the row-major matrix `work` over rows `from..rows`,
/// computed with the max-entry factored out so the sum of squares cannot overflow.
/// Inputs are validated finite by the caller; the result is non-finite only for
/// entries near the double range, which the callers reject.
fn column_norm(work: &[f64], rows: usize, cols: usize, col: usize, from: usize) -> f64 {
    let mut mx = 0.0f64;
    for r in from..rows {
        mx = mx.max(work[r * cols + col].abs());
    }
    if mx == 0.0 {
        return 0.0;
    }
    let mut s = 0.0f64;
    for r in from..rows {
        let t = work[r * cols + col] / mx;
        s += t * t;
    }
    mx * s.sqrt()
}

/// Shared rank-revealing least-squares solver for `A x ≈ b`, via a column-pivoted
/// Householder QR (complete orthogonal decomposition) on `A` itself. The numerical
/// rank is the number of pivots whose column norm exceeds `1e-12 * max |A|` — the
/// policy is explicit and shared by solving and diagnostics. Eliminating on `A`
/// directly (not on the normal equations `AᵀA`) keeps the condition number
/// unsquared, so a direction weaker than the square root of the old cutoff still
/// pivots (`A = diag(1, 1e-7)` has rank 2). Pivoting covers whole columns; the
/// retained pivots give the particular solution by back-substitution, and the free
/// columns are projected out to minimise `‖x‖` over the whole solution set, so
/// redundant or inconsistent rows spread the correction instead of discarding it.
/// Both the Newton step and the DOF rank come from this one routine, so pivoting
/// cannot corrupt one path and leave the other.
///
/// Non-finite inputs or a non-finite solution are [`SolverError::Numerical`]; a
/// legitimate rank-deficient result (including rank zero) is `Ok`.
fn ls_solve(
    a: &[f64],
    b: &[f64],
    rows: usize,
    cols: usize,
) -> Result<(Vec<f64>, usize), SolverError> {
    if rows == 0 || cols == 0 {
        return Ok((vec![0.0; cols], 0));
    }
    // Validate every input entry before any arithmetic: a NaN or infinity would
    // otherwise be erased or shuffled by the scan maxima below.
    for v in &a[..rows * cols] {
        if !v.is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    for v in &b[..rows] {
        if !v.is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    // The factored R (upper triangle), the reflector-transformed right-hand side
    // and the column permutation come from the shared COD factorization.
    let mut qb = b[..rows].to_vec();
    let cod = cod_factor(a, Some(&mut qb), rows, cols)?;
    let work = &cod.work;
    let perm = &cod.perm;
    let rank = cod.rank;
    // Particular solution: back-substitute the retained pivots (diagonal |R_ii| >
    // eps by the pivot check); free positions stay zero.
    let mut x = vec![0.0f64; cols];
    for i in (0..rank).rev() {
        let mut s = qb[i];
        for j in (i + 1)..rank {
            s -= work[i * cols + j] * x[j];
        }
        x[i] = s / work[i * cols + i];
    }
    if rank < cols {
        // Minimum-norm projection over the free positions: null-space bases n[f]
        // (one per free position f). Minimise ‖x_p + N y‖²: (NᵀN) y = -Nᵀ x_p
        // (NᵀN is non-singular: the bases carry an identity block at the free
        // positions).
        let k = cols - rank;
        let bases = cod_null_bases(&cod);
        let mut gf = vec![0.0f64; k * (k + 1)];
        for i in 0..k {
            for j in 0..k {
                let mut s = 0.0;
                for basis in bases.iter() {
                    s += basis[i] * basis[j];
                }
                gf[i * (k + 1) + j] = s;
            }
            let mut s = 0.0;
            for (basis, &xr) in bases.iter().zip(x.iter()) {
                s += basis[i] * xr;
            }
            gf[i * (k + 1) + k] = -s;
        }
        // Small dense solve with partial pivoting.
        for col in 0..k {
            let mut best = col;
            for r in (col + 1)..k {
                if gf[r * (k + 1) + col].abs() > gf[best * (k + 1) + col].abs() {
                    best = r;
                }
            }
            if best != col {
                for c in 0..(k + 1) {
                    gf.swap(col * (k + 1) + c, best * (k + 1) + c);
                }
            }
            let piv = gf[col * (k + 1) + col];
            if !piv.is_finite() || piv == 0.0 {
                return Err(SolverError::Numerical);
            }
            for r in (col + 1)..k {
                let f = gf[r * (k + 1) + col] / piv;
                if f != 0.0 {
                    for c in col..(k + 1) {
                        gf[r * (k + 1) + c] -= f * gf[col * (k + 1) + c];
                    }
                }
            }
        }
        let mut u = vec![0.0f64; k];
        for i in (0..k).rev() {
            let mut s = gf[i * (k + 1) + k];
            for j in (i + 1)..k {
                s -= gf[i * (k + 1) + j] * u[j];
            }
            u[i] = s / gf[i * (k + 1) + i];
        }
        for i in 0..k {
            for r in 0..cols {
                x[r] += bases[r][i] * u[i];
            }
        }
    }
    // Scatter through the column permutation and validate the solution: an
    // overflowed value is a numerical error, never a successful step.
    let mut out = vec![0.0f64; cols];
    for i in 0..cols {
        out[perm[i]] = x[i];
        if !out[perm[i]].is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    Ok((out, rank))
}

/// The result of a column-pivoted Householder COD factorization: the factored
/// upper triangle, the column permutation and the numerical rank.
struct Cod {
    /// Factored upper triangle (upper triangle of R), row-major with stride
    /// `cols`; rows at and below `rank` are numerically zero.
    work: Vec<f64>,
    /// Column permutation: permuted position `i` holds original column `perm[i]`.
    perm: Vec<usize>,
    /// Number of pivots retained (numerical rank).
    rank: usize,
    /// Column count the factorization was taken over.
    cols: usize,
}

/// Column-pivoted Householder COD factorization of `a` (row-major rows × cols).
/// The numerical rank is the number of pivots whose column norm exceeds
/// `1e-12 * max|a|` — the explicit policy shared by solving and diagnostics
/// ([`ls_solve`], [`null_space`]). `qb`, when given, is reflector-transformed
/// alongside so the caller can back-substitute the factored system. Inputs must
/// be finite — the pivot-scan maxima would otherwise erase or shuffle
/// non-finite entries; callers validate.
fn cod_factor(
    a: &[f64],
    mut qb: Option<&mut [f64]>,
    rows: usize,
    cols: usize,
) -> Result<Cod, SolverError> {
    let mut scale = 0.0f64;
    for v in &a[..rows * cols] {
        scale = scale.max(v.abs());
    }
    let eps = 1e-12 * scale;
    let mut work = a[..rows * cols].to_vec();
    let mut perm: Vec<usize> = (0..cols).collect();
    let mut rank = 0usize;
    for k in 0..rows.min(cols) {
        // Column pivot: the largest column norm among columns k..cols over the
        // remaining rows k..rows.
        let mut best = k;
        let mut best_norm = column_norm(&work, rows, cols, k, k);
        if !best_norm.is_finite() {
            return Err(SolverError::Numerical);
        }
        for j in (k + 1)..cols {
            let nrm = column_norm(&work, rows, cols, j, k);
            if !nrm.is_finite() {
                return Err(SolverError::Numerical);
            }
            if nrm > best_norm {
                best_norm = nrm;
                best = j;
            }
        }
        if best_norm <= eps {
            // Every remaining column is numerically zero over the remaining rows.
            break;
        }
        if best != k {
            // The whole column moves: the rows above `k` hold the already-factored
            // upper triangle of R, and those entries belong to the same original
            // columns — leaving them behind would splice two different columns
            // together and break the factorisation.
            for r in 0..rows {
                work.swap(r * cols + k, r * cols + best);
            }
            perm.swap(k, best);
        }
        // Householder reflection zeroing work[k+1..rows, k]: v = x - alpha·e1 with
        // alpha = -sign(x0)·‖x‖ (‖x‖ is `best_norm` after the swap). A zero v means
        // the column already lies on the axis; nothing to apply.
        let x0 = work[k * cols + k];
        let alpha = if x0 >= 0.0 { -best_norm } else { best_norm };
        let mut v = vec![0.0f64; rows - k];
        v[0] = x0 - alpha;
        for r in (k + 1)..rows {
            v[r - k] = work[r * cols + k];
        }
        let mut vv = 0.0f64;
        for &vi in &v {
            vv += vi * vi;
        }
        if !vv.is_finite() {
            return Err(SolverError::Numerical);
        }
        if vv > 0.0 {
            let beta = 2.0 / vv;
            // Apply the reflection to the remaining columns and the right-hand side.
            for j in k..cols {
                let mut dot = 0.0f64;
                for i in 0..(rows - k) {
                    dot += v[i] * work[(k + i) * cols + j];
                }
                let f = beta * dot;
                if f != 0.0 {
                    for i in 0..(rows - k) {
                        work[(k + i) * cols + j] -= f * v[i];
                    }
                }
            }
            if let Some(qb) = qb.as_deref_mut() {
                let mut dot = 0.0f64;
                for i in 0..(rows - k) {
                    dot += v[i] * qb[k + i];
                }
                let f = beta * dot;
                if f != 0.0 {
                    for i in 0..(rows - k) {
                        qb[k + i] -= f * v[i];
                    }
                }
            }
        }
        rank += 1;
    }
    Ok(Cod {
        work,
        perm,
        rank,
        cols,
    })
}

/// Null-space bases of a COD factorization, in PERMUTED column coordinates:
/// `bases[i][idx]`, one basis vector per free position `rank + idx`, with an
/// identity block at the free positions and top part `-R⁻¹·R[:, f]`. Rows at
/// and below `rank` are numerically zero for these columns — that is why the
/// pivot scan stopped — so the truncated bases are exact to the rank policy.
fn cod_null_bases(cod: &Cod) -> Vec<Vec<f64>> {
    let k = cod.cols.saturating_sub(cod.rank);
    let mut bases = vec![vec![0.0f64; k]; cod.cols];
    for (idx, f) in (cod.rank..cod.cols).enumerate() {
        bases[f][idx] = 1.0;
        for i in (0..cod.rank).rev() {
            let mut s = -cod.work[i * cod.cols + f];
            for j in (i + 1)..cod.rank {
                s -= cod.work[i * cod.cols + j] * bases[j][idx];
            }
            bases[i][idx] = s / cod.work[i * cod.cols + i];
        }
    }
    bases
}

/// Null-space basis of the COD factorization in ORIGINAL column coordinates:
/// `basis[col][idx]`, one vector per free column (nullity `cols - rank`).
/// Shares the numerical-rank policy of [`ls_solve`] (the same `1e-12 * max|a|`
/// pivot threshold); non-finite inputs are [`SolverError::Numerical`]. Used by the
/// per-body motion diagnostics: the dimension of the projection of these bases
/// onto a set of columns is how many independent directions that column set can
/// move while every row stays satisfied.
fn null_space(a: &[f64], rows: usize, cols: usize) -> Result<Vec<Vec<f64>>, SolverError> {
    for v in &a[..rows * cols] {
        if !v.is_finite() {
            return Err(SolverError::Numerical);
        }
    }
    let cod = cod_factor(a, None, rows, cols)?;
    let bases = cod_null_bases(&cod);
    let k = cod.cols.saturating_sub(cod.rank);
    let mut out = vec![vec![0.0f64; k]; cols];
    for (i, &p) in cod.perm.iter().enumerate() {
        for idx in 0..k {
            out[p][idx] = bases[i][idx];
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::{BodyPair, Local};
    use crate::rigid::RigidBody;

    fn two_bodies() -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        s
    }

    #[test]
    fn solve_pulls_bodies_to_the_target_distance() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        let report = s.solve().unwrap();
        assert!(report.converged);
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
        assert!(s.all_constraints_met());
    }

    #[test]
    fn coincident_points_meet() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        // The coincidence joins the two bodies; where they meet depends on the solver's
        // free-variable choice (the minimum-norm step splits the movement).
        assert!((b0.x - b1.x).abs() < 1e-6 && (b0.y - b1.y).abs() < 1e-6);
    }

    #[test]
    fn grounded_body_does_not_move() {
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 1.0, 1.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 5.0, 5.0, 0.0));
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 2.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        s.solve().unwrap();
        let b0 = s.body(0).unwrap();
        assert_eq!((b0.x, b0.y), (1.0, 1.0));
        let b1 = s.body(1).unwrap();
        // Distance from (1,1) to b1 is 2.
        let d = (b1.x - 1.0).hypot(b1.y - 1.0);
        assert!((d - 2.0).abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn least_motion_solve_returns_true_regardless_of_status() {
        let mut s = two_bodies();
        // A constraint that cannot be met (negative distance) still returns true.
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: -5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(s.least_motion_solve(0.0002, true));
    }

    #[test]
    fn drag_pins_the_dragged_body() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.drag(1, (7.0, 7.0, 0.0)).unwrap();
        let b1 = s.body(1).unwrap();
        assert_eq!((b1.x, b1.y), (7.0, 7.0));
        // Body 0 followed the coincidence to the drag target.
        let b0 = s.body(0).unwrap();
        assert!((b0.x - 7.0).abs() < 1e-6 && (b0.y - 7.0).abs() < 1e-6);
    }

    #[test]
    fn solve_body_moves_the_requested_body() {
        // F4: the requested body is the movable one. Ground body 0, put body 1 at
        // distance 5 from a target of 10, and solve body 1: it must move to the target
        // distance while body 0 stays put. (The old code froze body 1 and moved its
        // neighbours — here that leaves nothing movable and the solve fails.)
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        let report = s.solve_body(1).unwrap();
        assert!(report.converged);
        let b1 = s.body(1).unwrap();
        let d = (b1.x - 0.0).hypot(b1.y - 0.0);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn empty_subsets_are_empty_problems() {
        // F4: an empty subset is an empty problem, not a fall-back to the whole system.
        // Unsatisfiable constraints must NOT be pulled on by a one-body solve of a body
        // they do not touch, nor by a quick solve with no changed bodies.
        // solve_body of a body no constraint touches: empty subset, empty problem.
        let mut t = two_bodies();
        let report = t.solve_body(1).unwrap();
        assert!(report.converged);
        assert_eq!(t.body(1).unwrap().x, 3.0);
        assert_eq!(t.body(1).unwrap().y, 4.0);
        // Light solve with nothing changed: empty subset, nothing moves.
        t.arm_quick_solve();
        let report = t.quick_solve().unwrap();
        assert!(report.converged);
        assert_eq!(t.body(1).unwrap().x, 3.0);
        // An unsatisfiable distance on two GROUNDED bodies genuinely fails its own
        // solve — the empty-problem path above did not paper over a real violation.
        let mut u = two_bodies();
        u.body_mut(0).unwrap().set_grounded(true);
        u.body_mut(1).unwrap().set_grounded(true);
        u.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(u.solve().is_err());
    }

    #[test]
    fn failed_drag_clears_the_external_flag() {
        // F4: a failed drag must not leave the temporary `externally_driven` flag
        // set. Two grounded bodies with an unsatisfiable distance: the drag pins body 1,
        // nothing movable remains, the residual check fails.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().set_grounded(true);
        s.body_mut(1).unwrap().set_grounded(true);
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(s.drag(1, (7.0, 7.0, 0.0)).is_err());
        assert!(!s.body(1).unwrap().externally_driven);
    }

    #[test]
    fn drag_restores_a_preexisting_external_flag() {
        // N3/P-F4: the external-positioning flag belongs to the drag only for the
        // duration of the solve — a body the caller had already pinned must come back
        // pinned. Both starting values on both outcomes (the failed-drag test above
        // covers false+failure; the three remaining quadrants here).
        let unsatisfiable = |s: &mut ConstraintSystem| {
            s.body_mut(0).unwrap().set_grounded(true);
            s.body_mut(1).unwrap().set_grounded(true);
            s.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        };
        // Pre-pinned + success: stays pinned.
        let mut s = two_bodies();
        s.body_mut(1).unwrap().externally_driven = true;
        assert!(s.drag(1, (7.0, 7.0, 0.0)).is_ok());
        assert!(s.body(1).unwrap().externally_driven);
        // Pre-pinned + failure: stays pinned.
        let mut f = two_bodies();
        unsatisfiable(&mut f);
        f.body_mut(1).unwrap().externally_driven = true;
        assert!(f.drag(1, (7.0, 7.0, 0.0)).is_err());
        assert!(f.body(1).unwrap().externally_driven);
        // Free + success: cleared.
        let mut g = two_bodies();
        assert!(g.drag(1, (5.0, 5.0, 0.0)).is_ok());
        assert!(!g.body(1).unwrap().externally_driven);
        // Free + failure: cleared.
        let mut h = two_bodies();
        unsatisfiable(&mut h);
        assert!(h.drag(1, (7.0, 7.0, 0.0)).is_err());
        assert!(!h.body(1).unwrap().externally_driven);
    }

    #[test]
    fn drag_reports_the_dragged_body_as_changed() {
        // F4: the dragged body's own movement is part of change tracking — the snapshot
        // must be taken before the target is applied.
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        s.drag(1, (7.0, 7.0, 0.0)).unwrap();
        assert!(
            s.moved_bodies().contains(&1),
            "dragged body missing from change tracking: {:?}",
            s.moved_bodies()
        );
    }

    #[test]
    fn drag_with_priorities_changes_the_step_distribution() {
        // F4: the solve order must actually feed the solve. Two over-constrained
        // distance rows with two movable bodies: the priority weights shift which body
        // absorbs the error, so the two orders must land on different poses.
        let drag_result = |order_ids: [i32; 3]| {
            let mut s = ConstraintSystem::new();
            for (i, pos) in [(0.0, 0.0), (1.0, 0.0), (10.0, 10.0)]
                .into_iter()
                .enumerate()
            {
                let mut b = RigidBody::new(i, pos.0, pos.1, 0.0);
                b.solve_rank = order_ids[i];
                s.add_body(b);
            }
            for (g1, g2, value) in [(0, 1, 3.0), (0, 2, 3.0)] {
                s.add_constraint(Constraint2D::PointPointDistance {
                    geom: BodyPair {
                        body_a: Some(g1),
                        body_b: Some(g2),
                    },
                    local1: Local::pt(0.0, 0.0),
                    local2: Local::pt(0.0, 0.0),
                    value,
                    signed: false,
                    dir: Local::pt(1.0, 0.0),
                })
                .unwrap();
            }
            // Pin body 2 in place; bodies 0 and 1 absorb the constraint error.
            s.drag_with_priorities(2, (10.0, 10.0, 0.0)).unwrap();
            let b0 = s.body(0).unwrap();
            let b1 = s.body(1).unwrap();
            (b0.x, b0.y, b1.x, b1.y)
        };
        let first = drag_result([0, 1, 2]);
        let second = drag_result([1, 0, 2]);
        assert_ne!(first, second, "solve order had no observable effect");
    }

    #[test]
    fn solve_by_dependencies_validates_and_uses_dependencies() {
        // F4: the stored parametric dependencies drive the solve order and are validated.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().dependency_a = Some(1);
        // Out-of-range dependency id.
        s.body_mut(0).unwrap().dependency_a = Some(99);
        assert!(matches!(
            s.solve_by_dependencies(),
            Err(SolverError::InvalidHandle)
        ));
        // Dependency cycle.
        s.body_mut(0).unwrap().dependency_a = Some(1);
        s.body_mut(1).unwrap().dependency_a = Some(0);
        assert!(matches!(
            s.solve_by_dependencies(),
            Err(SolverError::InvalidHandle)
        ));
        // Valid chain with a REAL equation (P-F4: the old valid case had zero
        // equations, so the dependency order had nothing to distribute): body 0
        // depends on body 1, and the distance row pulls the pair from distance 5
        // to distance 10. The solve must converge on the constraint, not merely
        // return ok over an empty problem.
        s.body_mut(1).unwrap().dependency_a = None;
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        s.solve_by_dependencies().unwrap();
        assert!(
            s.all_constraints_met(),
            "parametric solve left the distance unsatisfied"
        );
        let (x0, y0) = (s.body(0).unwrap().x, s.body(0).unwrap().y);
        let (x1, y1) = (s.body(1).unwrap().x, s.body(1).unwrap().y);
        let d = ((x1 - x0).powi(2) + (y1 - y0).powi(2)).sqrt();
        // The convergence guarantee is the model's own row gate: every residual
        // ends within its per-row tolerance (U-TOL-1 resolved: the default linear
        // tolerance is 1e-5, so the bound tracks it rather than a literal).
        assert!(
            (d - 10.0).abs() <= s.linear_tolerance(),
            "final distance {d} outside the linear tolerance"
        );
    }

    #[test]
    fn dependency_order_changes_the_step_distribution() {
        // P-F4: the dependency order must feed the solve like the priority weights
        // do. Two dependency graphs that order the bodies differently, over the
        // same conflicting distance system, must land on different poses.
        let solve_with_chain = |dep1: Option<usize>, dep2: Option<usize>| {
            let mut s = ConstraintSystem::new();
            for (i, pos) in [(0.0, 0.0), (1.0, 0.0), (10.0, 10.0)]
                .into_iter()
                .enumerate()
            {
                let mut b = RigidBody::new(i, pos.0, pos.1, 0.0);
                b.dependency_a = if i == 1 {
                    dep1
                } else if i == 2 {
                    dep2
                } else {
                    None
                };
                s.add_body(b);
            }
            for (g1, g2, value) in [(0, 1, 3.0), (0, 2, 3.0)] {
                s.add_constraint(Constraint2D::PointPointDistance {
                    geom: BodyPair {
                        body_a: Some(g1),
                        body_b: Some(g2),
                    },
                    local1: Local::pt(0.0, 0.0),
                    local2: Local::pt(0.0, 0.0),
                    value,
                    signed: false,
                    dir: Local::pt(1.0, 0.0),
                })
                .unwrap();
            }
            s.solve_by_dependencies().map(|_| {
                (
                    s.body(0).unwrap().x,
                    s.body(0).unwrap().y,
                    s.body(1).unwrap().x,
                    s.body(1).unwrap().y,
                    s.body(2).unwrap().x,
                    s.body(2).unwrap().y,
                )
            })
        };
        // Chain 0 -> 1 -> 2 (order [0, 1, 2]) vs 0 -> 1, 0 -> 2 (order [0, 2, 1]):
        // the hub keeps the first position in both, the two leaves swap weights, so
        // the constraint error distributes differently. (A hub-at-last-position
        // ordering diverges under the weighted iteration — see the verdict report;
        // this fixture keeps both orders contractive.)
        let first = solve_with_chain(Some(0), None).unwrap();
        let second = solve_with_chain(Some(0), Some(1)).unwrap();
        assert_ne!(first, second, "parametric order had no observable effect");
    }

    #[test]
    fn fully_constrained_detects_the_dof_balance() {
        let mut s = two_bodies();
        // One body free (3 DOF), one grounded: 3 DOF total. A coincidence (2 rows) + distance (1)
        // removes all 3.
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.bodies[0] = anchored;
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        assert!(!s.is_fully_constrained().unwrap());
        s.add_constraint(Constraint2D::DirectionAngle {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            dir1: Local::pt(1.0, 0.0),
            dir2: Local::pt(1.0, 0.0),
            value: 0.0,
        })
        .unwrap();
        assert!(s.is_fully_constrained().unwrap());
    }

    #[test]
    fn angle_congruent_mod_two_pi_is_satisfied() {
        // F10: an orientation a full turn away from the target is the same angle —
        // the wrapped residual vanishes, the pose is already satisfied, and the
        // solve must not move the body.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        let value = std::f64::consts::PI - 0.3;
        let free = RigidBody::new(1, 1.0, 0.0, value - 2.0 * std::f64::consts::PI);
        s.add_body(free);
        s.add_constraint(Constraint2D::DirectionAngle {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            dir1: Local::pt(1.0, 0.0),
            dir2: Local::pt(1.0, 0.0),
            value,
        })
        .unwrap();
        assert!(s.all_constraints_met());
        let before = s.body(1).unwrap().angle;
        s.solve().unwrap();
        let after = s.body(1).unwrap().angle;
        assert!(
            (after - before).abs() < 1e-9,
            "angle moved {before} -> {after}"
        );
        assert!(s.all_constraints_met());
    }

    #[test]
    fn rigid_clusters_group_connected_bodies() {
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, 5.0, 5.0, 0.0));
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        let groups = s.rigid_clusters();
        assert_eq!(groups.len(), 2);
        assert!(groups.iter().any(|g| g == &vec![0, 1]));
        assert!(groups.iter().any(|g| g == &vec![2]));
    }

    /// P2: a long chain of sequential two-body constraints builds a parent chain
    /// as deep as the chain during the union loop (compression never runs there);
    /// the grouping pass then walks it. The iterative find keeps this off the
    /// stack — the recursive form exhausted it at this depth in debug builds.
    #[test]
    fn rigid_clusters_survive_a_long_chain() {
        const N: usize = 300_000;
        let mut s = ConstraintSystem::new();
        for i in 0..N {
            s.add_body(RigidBody::new(i, i as f64, 0.0, 0.0));
        }
        for i in 0..N - 1 {
            s.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(i),
                    body_b: Some(i + 1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        }
        let groups = s.rigid_clusters();
        assert_eq!(groups.len(), 1, "the whole chain is one rigid set");
        assert_eq!(groups[0].len(), N);
    }

    #[test]
    fn remove_body_drops_its_constraints() {
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        s.remove_body(0).unwrap();
        assert!(s.handle(h.id).is_none());
        assert_eq!(s.bodies.len(), 1);
    }

    #[test]
    fn remove_body_renumbers_surviving_indices() {
        // Three bodies; the constraint touches bodies 1 and 2 only. Deleting body 0 must
        // shift the constraint's indices down to 0 and 1, and the residual must then be
        // evaluated against the surviving bodies.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 9.0, 9.0, 0.0)); // deleted; not referenced
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, 4.0, 0.0, 0.0));
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(1),
                    body_b: Some(2),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        s.remove_body(0).unwrap();
        assert_eq!(s.bodies.len(), 2);
        let hc = s.handle(h.id).unwrap();
        assert_eq!(hc.body_a, Some(0));
        assert_eq!(hc.body_b, Some(1));
        // The constraint now enforces distance 1 between the surviving bodies (was 4).
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 1.0).abs() < 1e-6, "distance {d}");
        assert!(s.all_constraints_met());
    }

    #[test]
    fn remove_body_renumbers_extra_body_fields() {
        // A point-on-line constraint carries body indices outside the geom pair; the
        // renumber must cover them too. Point on body 2, line from bodies 1 and 2.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 7.0, 7.0, 0.0)); // deleted; not referenced
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0)); // line point 1
        s.add_body(RigidBody::new(2, 0.0, 0.0, 0.0)); // point body + line point 2
        let c = Constraint2D::PointOnLine {
            geom: BodyPair {
                body_a: Some(2),
                body_b: Some(1),
            },
            point: Local::pt(0.0, 1.0),
            line1: Local::pt(0.0, 0.0),
            line2: Local::pt(1.0, 0.0),
        };
        let h = s.add_constraint(c).unwrap();
        s.remove_body(0).unwrap();
        assert_eq!(s.constraints.len(), 1);
        // After the shift the point is on body 1 and the line spans bodies 0 and 1.
        let Constraint2D::PointOnLine { geom, .. } = &s.constraints[0].1 else {
            panic!("expected a point-on-line constraint")
        };
        assert_eq!(geom.body_a, Some(1));
        assert_eq!(geom.body_b, Some(0));
        assert_eq!(s.handle(h.id).unwrap().body_a, Some(1));
        assert_eq!(s.handle(h.id).unwrap().body_b, Some(0));
        assert!(s.constraints[0].1.bodies().contains(&0));
        assert!(s.constraints[0].1.bodies().contains(&1));
        assert!(!s.constraints[0].1.bodies().contains(&2));
    }

    #[test]
    fn add_constraint_rejects_missing_or_out_of_range_operands() {
        // F6: insertion validates operands — a missing geometry pair or an out-of-range
        // body index would panic residual evaluation later.
        let mut s = two_bodies();
        let out_of_range = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(7),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap_err();
        assert!(matches!(out_of_range, SolverError::InvalidHandle));
        let missing_pair = s
            .add_constraint(Constraint2D::DirectionAngle {
                geom: BodyPair {
                    body_a: None,
                    body_b: Some(1),
                },
                dir1: Local::pt(1.0, 0.0),
                dir2: Local::pt(1.0, 0.0),
                value: 0.0,
            })
            .unwrap_err();
        assert!(matches!(missing_pair, SolverError::InvalidHandle));
        let out_of_range_field = s
            .add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 9,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .unwrap_err();
        assert!(matches!(out_of_range_field, SolverError::InvalidHandle));
        // A valid constraint is still accepted, and a PointLineDistance whose stored pair is
        // metadata (unused by evaluation) passes on its explicit fields alone.
        assert!(
            s.add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .is_ok()
        );
        assert!(
            s.add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: None,
                    body_b: None,
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .is_ok()
        );
        // P-F6: the OPTIONAL metadata indices are validated too — a PointLineDistance whose
        // stored (unevaluated) geom pair carries an out-of-range index is rejected,
        // while a present IN-RANGE metadata index is accepted.
        let out_of_range_metadata = s
            .add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(7),
                    body_b: None,
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .unwrap_err();
        assert!(matches!(out_of_range_metadata, SolverError::InvalidHandle));
        assert!(
            s.add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(1),
                    body_b: Some(0),
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .is_ok()
        );
        assert_eq!(s.constraints.len(), 3);
    }

    #[test]
    fn remove_body_rebuilds_handle_metadata_and_updates_groups() {
        // F6: a PointLineDistance whose stored geometry pair references the deleted body while its
        // explicit operands survive must keep its constraint but never keep stale handle
        // metadata; the cached body-index collections are remapped in the same operation.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, 2.0, 0.0, 0.0)); // deleted
        let h = s
            .add_constraint(Constraint2D::PointLineDistance {
                geom: BodyPair {
                    body_a: Some(2),
                    body_b: None,
                },
                point: Local::pt(0.0, 0.0),
                point_body: 0,
                line1: Local::pt(0.0, 0.0),
                line1_body: 1,
                line2: Local::pt(1.0, 0.0),
                line2_body: 1,
                value: 1.0,
            })
            .unwrap();
        let gid = s.add_group(vec![0, 1, 2]);
        let empty_gid = s.add_group(vec![2]);
        s.remove_body(2).unwrap();
        // The constraint survives (its evaluated bodies do not include the deletion)...
        assert_eq!(s.constraints.len(), 1);
        // ...and the handle metadata is rebuilt from the remapped constraint: the stored
        // pair entry that referenced the deleted body is gone, never stale.
        let hc = s.handle(h.id).unwrap();
        assert_eq!(hc.body_a, None);
        assert_eq!(hc.body_b, None);
        // The groups cache was updated in the same operation. The group emptied by the
        // deletion keeps its slot with an empty membership (N5: slots are stable).
        assert_eq!(s.group_bodies(gid), Some([0, 1].as_slice()));
        assert_eq!(s.group_bodies(empty_gid), Some(<&[usize]>::default()));
        // The surviving constraint still evaluates without panicking.
        let mut rows = Vec::new();
        let c = &s.constraints[0].1;
        let pose = crate::constraints::pose_fn(&s.bodies, &s.radii);
        c.residuals(0, pose, &mut rows);
        assert!(rows.iter().all(|r| r.is_finite()));
    }

    #[test]
    fn group_ids_survive_deletions() {
        // N5: the dispatch vector — groups 0=[0], 1=[1]; deleting body 0 used to drop
        // the (now empty) group 0 and shift group 1 into its slot, so group_bodies(1)
        // returned None even though group 1 still existed.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 1.0, 0.0, 0.0));
        let g0 = s.add_group(vec![0]);
        let g1 = s.add_group(vec![1]);
        assert_eq!(g0, 0);
        assert_eq!(g1, 1);
        s.remove_body(0).unwrap();
        // Group 1 kept its id and now addresses the renumbered body 0.
        assert_eq!(s.group_bodies(g1), Some([0].as_slice()));
        // The emptied group 0 keeps its slot with an empty membership.
        assert_eq!(s.group_bodies(g0), Some(<&[usize]>::default()));
        // Deleting group 0 empties its slot without moving group 1.
        s.remove_group(g0).unwrap();
        assert_eq!(s.group_bodies(g0), None);
        assert_eq!(s.group_bodies(g1), Some([0].as_slice()));
        // A second delete of the same id is InvalidHandle.
        assert_eq!(s.remove_group(g0), Err(SolverError::InvalidHandle));
        // A new group takes a fresh slot; deleted ids are never reused.
        let g2 = s.add_group(vec![0]);
        assert_eq!(g2, 2);
    }

    #[test]
    fn quick_solve_arms_against_the_saved_pose() {
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 2.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        // Snapshot body 1, then move it: it counts as changed.
        s.body_mut(1).unwrap().save_pose();
        s.body_mut(1).unwrap().set_transform(9.0, 0.0, 0.0);
        s.arm_quick_solve();
        // Not armed without the init call.
        let mut fresh = two_bodies();
        assert!(fresh.quick_solve().is_err());
        // The quick solve pulls the changed body back to the target distance.
        let report = s.quick_solve().unwrap();
        assert!(report.converged);
        let b1 = s.body(1).unwrap();
        let d = b1.x.abs();
        assert!((d - 2.0).abs() < 1e-6, "distance {d}");
        // A second quick solve without re-arming fails.
        assert!(s.quick_solve().is_err());
    }

    #[test]
    fn transcript_journals_when_activated() {
        let mut s = two_bodies();
        s.set_journaling(true);
        s.solve().unwrap();
        s.explode(0.5);
        // F8: structured records — call name plus arguments/affected bodies.
        let t = s.transcript();
        assert_eq!(t.len(), 2);
        assert!(t[0].starts_with("solve"), "{}", t[0]);
        assert!(t[1].starts_with("explode") && t[1].contains('1'), "{t:?}");
        s.set_journaling(false);
        s.solve().unwrap();
        assert_eq!(s.transcript().len(), 2);
    }

    /// P-F8: typed records carry the complete call arguments and object identities —
    /// two creations with different targets no longer produce identical records, and
    /// the calls HEAD dropped arguments from (drag, one-body solve) or never journaled
    /// (activation) are recorded with their arguments. The legacy string projection
    /// still renders, so string consumers keep working.
    #[test]
    fn journal_records_carry_complete_typed_arguments() {
        let mut s = two_bodies();
        s.set_journaling(true);
        let mk = |value: f64| Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        let h1 = s.add_constraint(mk(5.0)).unwrap();
        let h2 = s.add_constraint(mk(7.0)).unwrap();
        s.set_handle_active(h1.id, false).unwrap();
        // The solve outcomes are not the subject here — the records are journaled
        // before the solve runs, whatever its convergence.
        let _ = s.drag(1, (0.5, -1.5, 0.25));
        let _ = s.solve_body(0);
        s.set_value(h2.id, 9.0).unwrap();
        let t = s.transcript();
        let rec = |name: &str| {
            t.iter()
                .find(|r| r.call == name)
                .unwrap_or_else(|| panic!("no {name} record in {t:?}"))
        };
        // Creation records differ in their typed arguments, not just the handle id.
        let creations: Vec<&JournalRecord> =
            t.iter().filter(|r| r.call == "add_constraint").collect();
        assert_eq!(creations.len(), 2);
        assert_ne!(creations[0].args, creations[1].args);
        assert_eq!(creations[0].args[0], JournalArg::Handle(h1.id));
        assert_eq!(creations[0].args[1], JournalArg::Text("PointPointDistance"));
        assert!(creations[0].args.contains(&JournalArg::Body(0)));
        assert!(creations[0].args.contains(&JournalArg::Body(1)));
        assert!(creations[0].args.contains(&JournalArg::Number(5.0)));
        assert!(creations[1].args.contains(&JournalArg::Number(7.0)));
        // Activation — a call HEAD never journaled.
        assert_eq!(
            rec("set_handle_active").args,
            vec![JournalArg::Handle(h1.id), JournalArg::Flag(false)]
        );
        // Drag — body plus the full target.
        assert_eq!(
            rec("drag").args,
            vec![
                JournalArg::Body(1),
                JournalArg::Number(0.5),
                JournalArg::Number(-1.5),
                JournalArg::Number(0.25),
            ]
        );
        // One-body solve — the body operand.
        assert_eq!(rec("solve1body").args, vec![JournalArg::Body(0)]);
        // Value change — handle plus the new target.
        assert_eq!(
            rec("change_value").args,
            vec![JournalArg::Handle(h2.id), JournalArg::Number(9.0)]
        );
        // The legacy projection still renders the HEAD string shapes.
        assert!(
            t.iter()
                .any(|r| r.call == "change_value"
                    && r.to_string().starts_with("change_value(handle=")),
            "{t:?}"
        );
    }

    /// P-F9: the begin record's typed arguments — handle collection, excluded-body collection, the additional-option input
    /// (modelled as the disturbed handles), redundancy flag, tolerance, restore flag
    /// (the journal write order).
    #[test]
    fn least_motion_begin_record_arguments_follow_the_journal_order() {
        let mut s = two_bodies();
        s.set_journaling(true);
        assert!(s.least_motion_solve_with(&[0], &[1], true, &[0], 0.0002, false));
        let t = s.transcript();
        assert_eq!(t.len(), 1);
        let r = &t[0];
        assert_eq!(r.call, "min_movement_solve");
        assert_eq!(
            r.args,
            vec![
                JournalArg::Handle(0),
                JournalArg::Body(1),
                JournalArg::Handle(0),
                JournalArg::Flag(true),
                JournalArg::Number(0.0002),
                JournalArg::Flag(false),
            ]
        );
    }

    #[test]
    fn change_value_moves_the_target() {
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 5.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        s.set_value(h.id, 8.0).unwrap();
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 8.0).abs() < 1e-6);
    }

    // ------------------------------------------------------- review fixes: group A

    #[test]
    fn inactive_constraints_do_not_drive_solves_or_rank() {
        let mut s = two_bodies();
        let h = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        s.set_handle_active(h.id, false).unwrap();
        let before = (
            s.body(0).unwrap().x,
            s.body(0).unwrap().y,
            s.body(1).unwrap().x,
            s.body(1).unwrap().y,
        );
        // A disabled dimension must not move the geometry: the solve sees an empty
        // problem and leaves the pose untouched.
        let report = s.solve().unwrap();
        assert!(report.converged);
        let now = (
            s.body(0).unwrap().x,
            s.body(0).unwrap().y,
            s.body(1).unwrap().x,
            s.body(1).unwrap().y,
        );
        assert_eq!(now, before, "a disabled constraint moved the geometry");
        // Diagnostics ignore the inactive row, and the rank query excludes it too.
        // P-F1: the numeric rank pin — the `!is_fully_constrained()` assertion below
        // passes even if a disabled row leaked into the Jacobian (6 free DOF), so pin
        // the rank itself: disabled means rank 0, not rank 1.
        assert!(s.all_constraints_met());
        assert_eq!(
            s.jacobian_rank().unwrap(),
            0,
            "disabled row leaked into rank"
        );
        assert!(!s.is_fully_constrained().unwrap());
        // Re-enabling restores the solve and the rank.
        s.set_handle_active(h.id, true).unwrap();
        s.solve().unwrap();
        assert_eq!(s.jacobian_rank().unwrap(), 1);
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
    }

    #[test]
    fn disabling_the_last_independent_row_unconstrains_the_fixture() {
        // P-F1: the fully constrained fixture (grounded body + free body; the coincidence
        // removes the two translation DOF, the angle the last one). Disabling the
        // last independent row must flip the check — an implementation that kept the
        // disabled row in the Jacobian selection would still read rank 3 and stay
        // "fully constrained", so every step pins the numeric rank as well.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        let h_coincident = s
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        let h_angle = s
            .add_constraint(Constraint2D::DirectionAngle {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                dir1: Local::pt(1.0, 0.0),
                dir2: Local::pt(1.0, 0.0),
                value: 0.0,
            })
            .unwrap();
        assert_eq!(s.jacobian_rank().unwrap(), 3);
        assert!(s.is_fully_constrained().unwrap());
        // Disable the last independent row: rank drops to 2, the check flips.
        s.set_handle_active(h_angle.id, false).unwrap();
        assert_eq!(s.jacobian_rank().unwrap(), 2);
        assert!(!s.is_fully_constrained().unwrap());
        // Disable the coincidence and re-enable the angle: the angle row alone has rank 1.
        s.set_handle_active(h_coincident.id, false).unwrap();
        s.set_handle_active(h_angle.id, true).unwrap();
        assert_eq!(s.jacobian_rank().unwrap(), 1);
        assert!(!s.is_fully_constrained().unwrap());
        // No active rows at all: rank 0.
        s.set_handle_active(h_angle.id, false).unwrap();
        assert_eq!(s.jacobian_rank().unwrap(), 0);
        assert!(!s.is_fully_constrained().unwrap());
    }

    #[test]
    fn zero_dof_solve_evaluates_its_residual() {
        let grounded = |id: usize, x: f64| {
            let mut b = RigidBody::new(id, x, 0.0, 0.0);
            b.set_grounded(true);
            b
        };
        let dist = |value: f64| Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        // Two grounded bodies with an unsatisfied dimension: zero DOF cannot reduce the
        // residual, so the solve must fail rather than report success at residual 0.
        let mut s = ConstraintSystem::new();
        s.add_body(grounded(0, 0.0));
        s.add_body(grounded(1, 3.0));
        s.add_constraint(dist(10.0)).unwrap();
        assert!(
            s.solve().is_err(),
            "unsatisfied zero-DOF system reported success"
        );
        // The satisfied variant converges at the current pose.
        let mut ok = ConstraintSystem::new();
        ok.add_body(grounded(0, 0.0));
        ok.add_body(grounded(1, 3.0));
        ok.add_constraint(dist(3.0)).unwrap();
        ok.solve().unwrap();
        assert!(ok.all_constraints_met());
    }

    #[test]
    fn nan_residual_is_not_swallowed() {
        let mut s = two_bodies();
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(f64::NAN, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        // `f64::max` skips NaN, so a plain fold reported 0.0 and "converged"; the
        // NaN-propagating maximum must reject the invalid geometry.
        assert!(s.solve().is_err(), "NaN residual reported as convergence");
    }

    #[test]
    fn a_nan_row_is_not_erased_by_later_finite_rows() {
        // P-F2: the multi-row fixture the one-row NaN test misses — the poisoned row
        // is followed by finite, satisfied rows, the exact order where a plain max
        // fold (NaN.max(finite) -> finite) reported a finite residual for a broken
        // system. The solve must reject, the diagnostics must not bless the pose.
        let mut s = two_bodies();
        let h_bad = s
            .add_constraint(Constraint2D::PointPointDistance {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(f64::NAN, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 10.0,
                signed: false,
                dir: Local::pt(1.0, 0.0),
            })
            .unwrap();
        // Added after the poisoned row: finite and satisfied (the bodies are exactly
        // 5 apart), so the residual vector is [NaN, 0] — the erasure order.
        s.add_constraint(Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 5.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        })
        .unwrap();
        assert!(s.solve().is_err(), "NaN + finite rows reported convergence");
        assert!(!s.all_constraints_met());
        assert!(s.unmet_constraints().iter().any(|h| h.id == h_bad.id));
    }

    #[test]
    fn a_poisoned_pose_is_rejected_before_evaluation() {
        // P-F2: the evaluation-bypass paths. A solve with no active constraints used
        // to return success over a NaN pose without evaluating anything; pose
        // validation now rejects before evaluation at every solve entry.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.body_mut(0).unwrap().x = f64::NAN;
        assert_eq!(s.solve(), Err(SolverError::Numerical));
        // Drag over a poisoned NEIGHBOUR rejects too, before writing the target.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().x = f64::NAN;
        assert_eq!(s.drag(1, (1.0, 1.0, 0.0)), Err(SolverError::Numerical));
        assert_eq!((s.body(1).unwrap().x, s.body(1).unwrap().y), (3.0, 4.0));
        // The dragged body's own pose is excluded: the target replaces it, so a drag
        // onto a poisoned dragged body with a finite target repairs the state.
        let mut s = two_bodies();
        s.body_mut(1).unwrap().angle = f64::NAN;
        s.drag(1, (3.0, 4.0, 0.0)).unwrap();
        let b = s.body(1).unwrap();
        assert!((b.x - 3.0).abs() < 1e-12 && (b.y - 4.0).abs() < 1e-12 && b.angle == 0.0);
    }

    #[test]
    fn ls_solve_pivots_later_columns() {
        // Column 0's pivot lies in the second row: [[0, 5], [1, 2]] x = [1, 2]. The
        // old elimination swapped the wrong cells for columns after the first.
        let (x, rank) = ls_solve(&[0.0, 5.0, 1.0, 2.0], &[1.0, 2.0], 2, 2).unwrap();
        assert_eq!(rank, 2);
        assert!((x[0] - 1.6).abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 0.2).abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_splits_duplicate_rows() {
        // Duplicate rows: the minimum-norm solution splits the correction over both
        // variables instead of concentrating it on one pivot column.
        let (x, rank) = ls_solve(&[1.0, 1.0, 1.0, 1.0], &[2.0, 2.0], 2, 2).unwrap();
        assert_eq!(rank, 1);
        assert!((x[0] - 1.0).abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 1.0).abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_spreads_an_inconsistent_pair() {
        // Inconsistent duplicate rows: the least-squares solution splits the violation
        // evenly (0.5 per row) instead of discarding one row.
        let (x, rank) = ls_solve(&[1.0, 0.0, 1.0, 0.0], &[2.0, 3.0], 2, 2).unwrap();
        assert_eq!(rank, 1);
        assert!((x[0] - 2.5).abs() < 1e-12, "x0 {}", x[0]);
        assert!(x[1].abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_keeps_a_weak_but_independent_direction() {
        // N1: A = diag(1, 1e-7), b = [0, 1e-7] — the second direction is ten million
        // times weaker than the first but perfectly independent. The normal-equations
        // path squared the condition number (G = diag(1, 1e-14)) and the 1e-12 cutoff
        // dropped it: rank 1, x = [0, 0] — a silent wrong answer. Eliminating on A
        // directly keeps the condition number unsquared: rank 2, x = [0, 1].
        let (x, rank) = ls_solve(&[1.0, 0.0, 0.0, 1e-7], &[0.0, 1e-7], 2, 2).unwrap();
        assert_eq!(rank, 2);
        assert!(x[0].abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 1.0).abs() < 1e-12, "x1 {}", x[1]);
    }

    #[test]
    fn ls_solve_pivots_beyond_the_first_column() {
        // N6: forces the pivot to land beyond column 0 (the strongest column, 2, is
        // pivoted first; the old fixture only ever swapped at column zero).
        // A = [[1,0,0],[0,0,5],[0,1,2]], b = [1,1,2] → rank 3, exact x = [1, 1.6, 0.2].
        let (x, rank) = ls_solve(
            &[1.0, 0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 1.0, 2.0],
            &[1.0, 1.0, 2.0],
            3,
            3,
        )
        .unwrap();
        assert_eq!(rank, 3);
        assert!((x[0] - 1.0).abs() < 1e-12, "x0 {}", x[0]);
        assert!((x[1] - 1.6).abs() < 1e-12, "x1 {}", x[1]);
        assert!((x[2] - 0.2).abs() < 1e-12, "x2 {}", x[2]);
    }

    #[test]
    fn ls_solve_rejects_non_finite_inputs() {
        // N2: a non-finite entry is a numerical error, never a result. The old path
        // erased a NaN matrix entry behind a scan maximum and returned Some([0, 0])
        // with rank 0 — silent success on a poisoned system.
        assert_eq!(
            ls_solve(&[f64::NAN, 1.0], &[1.0], 1, 2),
            Err(SolverError::Numerical)
        );
        assert_eq!(
            ls_solve(&[f64::INFINITY, 1.0], &[1.0], 1, 2),
            Err(SolverError::Numerical)
        );
        assert_eq!(
            ls_solve(&[1.0, 1.0], &[f64::NAN], 1, 2),
            Err(SolverError::Numerical)
        );
        // A legitimate rank-deficient system is still Ok (rank 0, zero solution) —
        // numerically distinct from a non-finite input.
        let (x, rank) = ls_solve(&[0.0, 0.0], &[0.0], 1, 2).unwrap();
        assert_eq!(rank, 0);
        assert_eq!(x, vec![0.0, 0.0]);
    }

    #[test]
    fn max_abs_residual_is_nan_terminal() {
        // N2: `f64::max` returns the non-NaN operand, so the old fold erased a NaN as
        // soon as a later finite row arrived (max_abs_residual([NaN, 0]) == 0.0) and
        // reported a finite residual for a poisoned pose. A NaN is now terminal; an
        // infinity dominates every finite maximum.
        assert!(max_abs_residual(&[f64::NAN, 0.0]).is_nan());
        assert!(max_abs_residual(&[0.0, f64::NAN, 3.0]).is_nan());
        assert_eq!(max_abs_residual(&[1.0, 2.0, 3.0]), 3.0);
        assert_eq!(max_abs_residual(&[f64::INFINITY, 1.0]), f64::INFINITY);
    }

    #[test]
    fn drag_rejects_a_non_finite_target() {
        // N2: with no active rows the empty-problem path never evaluates the pose, so
        // the old code wrote the NaN target and returned success. The target must be
        // validated before it is written; the rejected drag leaves the pose untouched.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        let b1 = s.body(1).unwrap();
        let before = (b1.x, b1.y, b1.angle);
        assert_eq!(s.drag(1, (f64::NAN, 0.0, 0.0)), Err(SolverError::Numerical));
        assert_eq!(
            s.drag(1, (1.0, f64::INFINITY, 0.0)),
            Err(SolverError::Numerical)
        );
        let b1 = s.body(1).unwrap();
        assert_eq!(
            (b1.x, b1.y, b1.angle),
            before,
            "a rejected drag moved the body"
        );
    }

    #[test]
    fn redundant_duplicate_constraints_still_solve() {
        let mut s = two_bodies();
        let c = Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value: 10.0,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        };
        s.add_constraint(c.clone()).unwrap();
        s.add_constraint(c).unwrap();
        s.solve().unwrap();
        let (b0, b1) = (s.body(0).unwrap(), s.body(1).unwrap());
        let d = (b1.x - b0.x).hypot(b1.y - b0.y);
        assert!((d - 10.0).abs() < 1e-6, "distance {d}");
        assert!(s.all_constraints_met());
    }

    // --------------------------------------------------------------------- F7

    fn f7_dist(value: f64) -> Constraint2D {
        Constraint2D::PointPointDistance {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
            value,
            signed: false,
            dir: Local::pt(1.0, 0.0),
        }
    }

    #[test]
    fn solve_flips_handle_statuses_from_the_outcome() {
        // F7: a successful solve marks every satisfied active constraint Met.
        let mut s = two_bodies();
        let h = s.add_constraint(f7_dist(10.0)).unwrap();
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::Unsolved);
        s.solve().unwrap();
        assert_eq!(s.handle(h.id).unwrap().status, ConstraintStatus::Met);

        // A failed solve records the unsatisfied constraint as Conflict at the system
        // level (the crate's recorded abort outcome resets statuses — the abort
        // boundary).
        let mut bad = two_bodies();
        let hb = bad.add_constraint(f7_dist(-5.0)).unwrap();
        assert!(bad.solve().is_err());
        assert_eq!(
            bad.handle(hb.id).unwrap().status,
            ConstraintStatus::Conflict
        );
    }

    #[test]
    fn freedom_report_uses_active_constraints_and_exclusions() {
        // F7/P-F7: the analysis counts INDEPENDENT rows from ACTIVE, non-excluded
        // constraints. Body 0 is grounded so the counts stay body-local; the distance
        // and the coincidence address the same point pair, so the distance row is a radial
        // combination of the coincidence rows and counts as ONE dependent row, not two.
        let mut s = two_bodies();
        s.body_mut(0).unwrap().set_grounded(true);
        let h_coincident = s
            .add_constraint(Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
            })
            .unwrap();
        let h_dist = s.add_constraint(f7_dist(10.0)).unwrap();
        let full = s.body_freedom_report(false).unwrap();
        // coincidence rank 2 (the dist row adds nothing) -> 1 DOF of motion retained.
        assert_eq!(full[1].independent_constraints, 2);
        assert!(!full[1].constrained);
        // An inactive constraint contributes no rows.
        s.set_handle_active(h_coincident.id, false).unwrap();
        let after = s.body_freedom_report(true).unwrap();
        assert_eq!(after[1].independent_constraints, 1);
        assert!(!after[1].constrained); // distance alone leaves 2 DOF
        // Exclusions drop the same rows.
        s.set_handle_active(h_coincident.id, true).unwrap();
        let excluded = s.body_freedom_report_excluding(&[h_coincident.id]).unwrap();
        assert_eq!(excluded[1].independent_constraints, 1);
        let excluded_dist = s.body_freedom_report_excluding(&[h_dist.id]).unwrap();
        assert_eq!(excluded_dist[1].independent_constraints, 2);
    }

    #[test]
    fn one_body_conflict_query_returns_only_unsatisfied_touching_constraints() {
        // F7: satisfied (including redundant) touching constraints are not conflicts.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        s.add_constraint(f7_dist(5.0)).unwrap(); // satisfied: distance is 5
        let bad = s.add_constraint(f7_dist(-5.0)).unwrap(); // unsatisfiable
        let conflicts = s.conflicts_for_body(1);
        assert_eq!(conflicts.len(), 1);
        assert_eq!(conflicts[0].id, bad.id);
        // Deactivating the conflict leaves none for the body.
        s.set_handle_active(bad.id, false).unwrap();
        assert!(s.conflicts_for_body(1).is_empty());
        // The satisfied constraint is not failed either.
        assert!(s.unmet_constraints().is_empty());
    }

    #[test]
    fn retained_motion_is_the_full_jacobian_null_space_projection() {
        // F7/P-F7: retained motion = dimension of the projection of the FULL active
        // Jacobian's null space onto the body's own DOF columns — the other bodies
        // are free to compensate, so coupled motion counts.
        let mut s = two_bodies();
        assert_eq!(s.retained_motion(1).unwrap(), Some(3)); // no constraints
        assert_eq!(s.retained_motion(9).unwrap(), None); // unknown body
        // A distance between two free bodies removes no direction from either body:
        // the partner translates along, keeping the distance (the old frozen-partner
        // query reported 2).
        s.add_constraint(f7_dist(10.0)).unwrap();
        assert_eq!(s.retained_motion(1).unwrap(), Some(3));
        assert_eq!(s.retained_motion(0).unwrap(), Some(3));
        // A coincidence between two free bodies: they translate together and each rotates
        // about its own origin — 3 directions retained, not just the partner's
        // frozen rotation (the dispatch vector).
        let mut m = ConstraintSystem::new();
        m.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        m.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        m.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        assert_eq!(m.retained_motion(1).unwrap(), Some(3));
        assert_eq!(m.retained_motion(0).unwrap(), Some(3));
        // With a GROUNDED partner there is nothing to compensate: the coincidence removes
        // both translations and only the body's own rotation is retained.
        let mut g = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        g.add_body(anchored);
        g.add_body(RigidBody::new(1, 5.0, 0.0, 0.0));
        g.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        assert_eq!(g.retained_motion(1).unwrap(), Some(1));
        // A grounded body retains nothing.
        let mut h = ConstraintSystem::new();
        let mut anchored2 = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored2.set_grounded(true);
        h.add_body(anchored2);
        assert_eq!(h.retained_motion(0).unwrap(), Some(0));
    }

    #[test]
    fn redundant_rows_do_not_count_as_independent_constraints() {
        // P-F7: three copies of one satisfied distance mark a free 3-DOF body
        // constrained under the old row count; rank-wise the three identical rows
        // are ONE independent constraint and the body keeps 2 DOF.
        let mut s = ConstraintSystem::new();
        let mut anchored = RigidBody::new(0, 0.0, 0.0, 0.0);
        anchored.set_grounded(true);
        s.add_body(anchored);
        s.add_body(RigidBody::new(1, 3.0, 4.0, 0.0));
        for _ in 0..3 {
            s.add_constraint(f7_dist(5.0)).unwrap(); // satisfied: distance is 5
        }
        let full = s.body_freedom_report(false).unwrap();
        let quick = s.body_freedom_report(true).unwrap();
        assert_eq!(full, quick); // both modes share the rank computation
        assert_eq!(full[1].independent_constraints, 1);
        assert!(!full[1].constrained);
        // The same system through retained_motion agrees: 2 DOF retained.
        assert_eq!(s.retained_motion(1).unwrap(), Some(2));
    }

    #[test]
    fn coupled_motion_keeps_both_bodies_of_a_free_pair_constrained_free() {
        // P-F7: two free bodies joined at their origins translate together; the
        // freedom report must not freeze the partner — neither body is
        // constrained, and each retains all 3 of its DOF.
        let mut s = ConstraintSystem::new();
        s.add_body(RigidBody::new(0, 0.0, 0.0, 0.0));
        s.add_body(RigidBody::new(1, 0.0, 0.0, 0.0));
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(0.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        let statuses = s.body_freedom_report(false).unwrap();
        assert!(!statuses[0].constrained);
        assert!(!statuses[1].constrained);
        assert_eq!(statuses[0].independent_constraints, 0);
        assert_eq!(s.retained_motion(0).unwrap(), Some(3));
        assert_eq!(s.retained_motion(1).unwrap(), Some(3));
    }

    #[test]
    fn motion_queries_reject_a_non_finite_jacobian() {
        // P-F7/N2: a poisoned pose makes the Jacobian non-finite; the rank-wise
        // queries propagate the numerical error instead of answering silently.
        let mut s = two_bodies();
        s.add_constraint(f7_dist(10.0)).unwrap();
        s.body_mut(1).unwrap().x = f64::NAN;
        assert_eq!(s.retained_motion(1), Err(SolverError::Numerical));
        assert_eq!(s.body_freedom_report(false), Err(SolverError::Numerical));
        assert_eq!(
            s.body_freedom_report_excluding(&[]),
            Err(SolverError::Numerical)
        );
    }

    #[test]
    fn rows_satisfied_rejects_non_finite_rows() {
        // F6/F7: poisoned (NaN) rows are unsatisfied, never silently met.
        let s = two_bodies();
        let c = f7_dist(10.0);
        assert!(s.rows_satisfied(&c, &[0.0]));
        assert!(!s.rows_satisfied(&c, &[f64::NAN]));
        assert!(!s.rows_satisfied(&c, &[11.0])); // beyond linear_tolerance
    }
}
