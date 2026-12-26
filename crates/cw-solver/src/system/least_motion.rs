//! The least-motion solve (one or two new constraints moved in with as little motion as
//! possible) and the assembly solve with relaxation.
//!
//! The least-motion solve, in order:
//!
//! 1. With the redundancy check off, a new angle constraint whose target is at least 89°
//!    (plus the angular tolerance) away from the current angle is reached in at most six
//!    equal steps of under 89° each (a step landing within the tolerance of 0 is nudged by
//!    0.5°); the walk stops at the first step that cannot be solved and puts the target
//!    back.
//! 2. With the redundancy check off, when exactly one side of the new constraint lies in a
//!    free cluster (bodies tied together by the other active constraints, none of them
//!    grounded), only that cluster moves — every other body is held, and the radii of the
//!    new constraint's bodies stay fixed.
//! 3. Otherwise the main path: a constraint between bodies that cannot move and that is
//!    unmet ends the call as inconsistent with nothing moved; with the check on a new
//!    constraint already marked redundant returns redundant, and new constraints that are
//!    already met are tested for redundancy (a single new constraint first through the
//!    quick checks of [`super::quick_checks`]; then by rank: implied by the others:
//!    redundant; independent: solved with nothing moved; met only at a singular configuration: the disturbance test
//!    perturbs the target by the disturbance tolerance both ways and reports redundant when
//!    both perturbed solves are inconsistent). Then the movable region grows from the new
//!    constraint's bodies — excluded bodies are skipped — trying, in order, the side not
//!    attached to ground, the other side, the bodies one and two constraints away, and
//!    the whole system. The first region whose solve meets every active constraint wins
//!    ([`ConstraintStatus::Solved`]); every failed attempt puts the poses back whatever
//!    the restore flag says, and when every region fails the result is
//!    [`ConstraintStatus::Inconsistent`].
//!
//! The restore flag only matters after a disturbance test: on, the poses from before the
//! test come back; off, the perturbed solution stays. The constraints a successful solve
//! processed (those touching the moved region) are marked solved; a redundancy finding of
//! the disturbance test or of a pair of new constraints marks them
//! [`ConstraintStatus::Redundant`]; a verdict of the quick checks or of the rank (redundant
//! or independent) changes no status; nothing else changes a status.

use super::body_kinds::{self, BodyKind, code};
use super::{ConstraintStatus, ConstraintSystem, JournalArg, SolverError, sorted_unique};
use crate::constraints::Constraint2D;
use crate::constraints::Ctx as _;

/// The fewest bodies a side must have for the rank to decide whether a met constraint is
/// redundant when one of its bodies is neither a point body nor a line body.
pub(super) const RANK_VERDICT_MIN_SIDE: usize = 200;

/// The outcome of a least-motion solve: the status and, when the caller asked for them,
/// the constraints the disturbance test perturbed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LeastMotionOutcome {
    pub status: ConstraintStatus,
    pub disturbed: [Option<usize>; 2],
}

/// The assembly state after an assembly solve.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum AssemblyState {
    /// No system.
    Null = 0,
    /// Still inconsistent after relaxation (or retry not allowed); a warning.
    Inconsistent = 1,
    /// Every other outcome.
    Solved = 2,
}

impl AssemblyState {
    /// The assembly state a solve status maps to: no system → `Null`, inconsistent →
    /// `Inconsistent`, anything else → `Solved`.
    #[must_use]
    pub fn from_status(status: ConstraintStatus) -> Self {
        match status {
            ConstraintStatus::Null => Self::Null,
            ConstraintStatus::Inconsistent => Self::Inconsistent,
            _ => Self::Solved,
        }
    }
}

/// The largest angle one stepping step may turn (89°).
const MAX_ANGLE_STEP: f64 = 89.0 * std::f64::consts::PI / 180.0;

/// Steps the angle stepping may take.
const MAX_ANGLE_STEPS: usize = 6;

/// The nudge for a stepping target within the tolerance of 0 (0.5°).
const ANGLE_NUDGE: f64 = 0.5 * std::f64::consts::PI / 180.0;

/// The priority below which a constraint may be relaxed.
const RELAXABLE_BELOW: u8 = 4;

impl ConstraintSystem {
    /// Least-motion solve of one new constraint with the crate defaults: no excluded
    /// bodies, the current solve mode, redundancy check on, no disturbed-constraint
    /// output.
    pub fn least_motion_solve(
        &mut self,
        new_con: Option<usize>,
        disturbance_tolerance: f64,
        restore: bool,
    ) -> ConstraintStatus {
        let mode = self.solve_mode;
        self.least_motion_solve_with(
            new_con,
            &[],
            mode,
            true,
            false,
            disturbance_tolerance,
            restore,
        )
        .status
    }

    /// Least-motion solve of one new constraint (see the module docs). The begin record
    /// carries, in order: the new constraint, the excluded bodies, the mode word, the
    /// redundancy-check flag, the disturbed-constraint output slot (null when not wanted),
    /// the disturbance tolerance and the restore flag. `mode` replaces the solve mode for
    /// the call.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_with(
        &mut self,
        new_con: Option<usize>,
        excluded_bodies: &[usize],
        mode: u32,
        check_redundancy: bool,
        want_disturbed: bool,
        disturbance_tolerance: f64,
        restore: bool,
    ) -> LeastMotionOutcome {
        let mut args = vec![new_con.map_or(JournalArg::Null, JournalArg::Handle)];
        args.extend(excluded_bodies.iter().map(|&b| JournalArg::Body(b)));
        args.push(JournalArg::Integer(i64::from(mode)));
        args.push(JournalArg::Flag(check_redundancy));
        args.push(slot(want_disturbed));
        args.push(JournalArg::Number(disturbance_tolerance));
        args.push(JournalArg::Flag(restore));
        let rendered = format!(
            "least_motion_solve(new_constraint={new_con:?}, excluded_bodies={excluded_bodies:?}, mode={mode}, check_redundancy={check_redundancy}, disturbed={want_disturbed}, disturbance_tolerance={disturbance_tolerance}, restore={restore})"
        );
        self.least_motion_entry(
            "least_motion_solve",
            args,
            rendered,
            &[new_con],
            excluded_bodies,
            mode,
            check_redundancy,
            want_disturbed,
            disturbance_tolerance,
            restore,
        )
    }

    /// Least-motion solve of two new constraints together with the crate defaults.
    pub fn least_motion_solve_equal(
        &mut self,
        new_cons: [Option<usize>; 2],
        disturbance_tolerance: f64,
    ) -> ConstraintStatus {
        let mode = self.solve_mode;
        self.least_motion_solve_equal_with(
            new_cons,
            &[],
            mode,
            true,
            false,
            disturbance_tolerance,
            true,
        )
        .status
    }

    /// Least-motion solve of two new constraints together. The begin record carries the
    /// two new constraints, the excluded bodies, the mode word, the redundancy-check flag,
    /// two output slots, the disturbance tolerance and the restore flag.
    #[allow(clippy::too_many_arguments)]
    pub fn least_motion_solve_equal_with(
        &mut self,
        new_cons: [Option<usize>; 2],
        excluded_bodies: &[usize],
        mode: u32,
        check_redundancy: bool,
        want_disturbed: bool,
        disturbance_tolerance: f64,
        restore: bool,
    ) -> LeastMotionOutcome {
        let mut args: Vec<JournalArg> = new_cons
            .iter()
            .map(|c| c.map_or(JournalArg::Null, JournalArg::Handle))
            .collect();
        args.extend(excluded_bodies.iter().map(|&b| JournalArg::Body(b)));
        args.push(JournalArg::Integer(i64::from(mode)));
        args.push(JournalArg::Flag(check_redundancy));
        args.push(slot(want_disturbed));
        args.push(slot(want_disturbed));
        args.push(JournalArg::Number(disturbance_tolerance));
        args.push(JournalArg::Flag(restore));
        let rendered = format!(
            "least_motion_solve_equal(new_constraints={new_cons:?}, excluded_bodies={excluded_bodies:?}, mode={mode}, check_redundancy={check_redundancy}, disturbed={want_disturbed}, disturbance_tolerance={disturbance_tolerance}, restore={restore})"
        );
        self.least_motion_entry(
            "least_motion_solve_equal",
            args,
            rendered,
            &new_cons,
            excluded_bodies,
            mode,
            check_redundancy,
            want_disturbed,
            disturbance_tolerance,
            restore,
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn least_motion_entry(
        &mut self,
        call: &'static str,
        args: Vec<JournalArg>,
        rendered: String,
        new_cons: &[Option<usize>],
        excluded: &[usize],
        mode: u32,
        check: bool,
        want_disturbed: bool,
        tol: f64,
        restore: bool,
    ) -> LeastMotionOutcome {
        self.begin(call, args, rendered);
        let saved_mode = self.solve_mode;
        self.solve_mode = mode;
        self.solve_count += 1;
        let before = self.poses();
        let news: Vec<usize> = new_cons.iter().flatten().copied().collect();
        let mut outcome = if news.iter().any(|&id| self.handle(id).is_none()) {
            LeastMotionOutcome {
                status: ConstraintStatus::Failed,
                disturbed: [None, None],
            }
        } else {
            self.least_motion_active = true;
            let run = self.least_motion_run(&news, excluded, check, tol, restore);
            self.least_motion_active = false;
            match run {
                Ok(o) => o,
                Err(e) => LeastMotionOutcome {
                    status: e.status(),
                    disturbed: [None, None],
                },
            }
        };
        if !want_disturbed {
            outcome.disturbed = [None, None];
        }
        self.solve_mode = saved_mode;
        self.track_changes(&before);
        self.end(call, outcome.status.as_i32());
        outcome
    }

    fn least_motion_run(
        &mut self,
        news: &[usize],
        excluded: &[usize],
        check: bool,
        tol: f64,
        restore: bool,
    ) -> Result<LeastMotionOutcome, SolverError> {
        self.validate_poses(None)?;
        // Build the distance helpers before choosing a solve path. In
        // particular a coincident pair has no distance gradient until the
        // two local endpoints of its distance helper are separated.
        self.prepare();
        let plain = |status| LeastMotionOutcome {
            status,
            disturbed: [None, None],
        };
        if !check && news.len() == 1 {
            if let Some(status) = self.angle_stepping(news[0], excluded)? {
                return Ok(plain(status));
            }
            if let Some(status) = self.free_cluster_path(news, excluded)? {
                return Ok(plain(status));
            }
        }
        self.main_path(news, excluded, check, tol, restore)
    }

    /// Step 1 of the module docs. `None` when the new constraint needs no stepping.
    fn angle_stepping(
        &mut self,
        new: usize,
        excluded: &[usize],
    ) -> Result<Option<ConstraintStatus>, SolverError> {
        let Some(
            c @ Constraint2D::Angle {
                geom, dir1, dir2, ..
            },
        ) = self.constraint(new).cloned()
        else {
            return Ok(None);
        };
        let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
            return Ok(None);
        };
        let Some(spec) = c.angle_spec() else {
            return Ok(None);
        };
        let angular_tol = self.tol.angular_tolerance();
        let lin = self.tol.linear_tolerance();
        let (w1, w2) = {
            let st = self.state();
            let ctx = st.ctx();
            (ctx.pose(a).dir(dir1), ctx.pose(b).dir(dir2))
        };
        // Stepping starts when the error is at least the step plus the tolerance.
        let error = crate::angle::error(&spec, w1, w2, lin, angular_tol);
        if angular_tol > error.abs() - MAX_ANGLE_STEP {
            return Ok(None);
        }
        let value = spec.value;
        let current = crate::angle::measure(spec.ty, w1, w2, lin);
        // The walk heads for the value wrapped into (−π, π], or the value itself when that
        // is nearer the current angle.
        let wrapped = crate::angle::wrap_pi(value);
        let target = if (wrapped - current).abs() > (value - current).abs() {
            value
        } else {
            wrapped
        };
        let change = target - current;
        let sign = if target < current { -1.0 } else { 1.0 };
        let steps = ((change.abs() / MAX_ANGLE_STEP).floor() as usize + 1).min(MAX_ANGLE_STEPS);
        let mut status = ConstraintStatus::Solved;
        for i in 1..=steps {
            let mut step_target = i as f64 * (change.abs() * sign / steps as f64) + current;
            if i != steps && step_target.abs() < angular_tol {
                step_target += ANGLE_NUDGE;
            }
            self.write_value(new, step_target);
            status = match self.free_cluster_path(&[new], excluded)? {
                Some(s) => s,
                None => self.main_path(&[new], excluded, false, 0.0, true)?.status,
            };
            if !status.is_success() {
                break;
            }
        }
        // The value itself goes back at the end of the walk.
        self.write_value(new, value);
        Ok(Some(status))
    }

    /// Writes a constraint's target value without journaling it.
    fn write_value(&mut self, id: usize, value: f64) {
        for (h, c) in self.constraints.iter_mut() {
            if h.id != id {
                continue;
            }
            if let Some(v) = c.value_mut() {
                *v = value;
            }
        }
    }

    /// The clusters of the bodies over the active constraints other than `news`.
    fn side_clusters(&self, news: &[usize]) -> Vec<Vec<usize>> {
        self.clusters_where(|h| h.active && !news.contains(&h.id))
    }

    /// Whether a body may move in a least-motion solve.
    pub(super) fn movable_body(&self, b: usize) -> bool {
        let body = &self.bodies[b];
        !body.grounded && !body.externally_driven && body.state().dof > 0
    }

    /// The clusters holding each side of the new constraints, in body order.
    fn sides(&self, news: &[usize]) -> Vec<Vec<usize>> {
        let clusters = self.side_clusters(news);
        let mut out: Vec<Vec<usize>> = Vec::new();
        for &id in news {
            if let Some(c) = self.constraint(id) {
                for b in c.bodies() {
                    if let Some(cl) = clusters.iter().find(|cl| cl.contains(&b))
                        && !out.contains(cl)
                    {
                        out.push(cl.clone());
                    }
                }
            }
        }
        out
    }

    /// Step 2 of the module docs. `None` when the path does not apply.
    fn free_cluster_path(
        &mut self,
        news: &[usize],
        excluded: &[usize],
    ) -> Result<Option<ConstraintStatus>, SolverError> {
        let sides = self.sides(news);
        let free: Vec<&Vec<usize>> = sides
            .iter()
            .filter(|cl| cl.iter().all(|&b| self.movable_body(b)))
            .collect();
        if sides.len() < 2 || free.len() != 1 {
            return Ok(None);
        }
        let region: Vec<usize> = free[0]
            .iter()
            .copied()
            .filter(|b| !excluded.contains(b))
            .collect();
        // The radii of the new constraint's bodies stay fixed on this path.
        let new_bodies: Vec<usize> = news
            .iter()
            .filter_map(|&id| self.constraint(id).map(Constraint2D::bodies))
            .flatten()
            .collect();
        let saved: Vec<(usize, bool)> = new_bodies
            .iter()
            .map(|&b| (b, self.radius_variable[b]))
            .collect();
        for &b in &new_bodies {
            self.radius_variable[b] = false;
        }
        let cons = self.active_solve_list();
        let result = self.do_solve(&cons, Some(&region), None);
        for (b, v) in saved {
            self.radius_variable[b] = v;
        }
        match result {
            Ok(_) if self.all_constraints_met() => {
                self.mark_region(&region);
                Ok(Some(ConstraintStatus::Solved))
            }
            Ok(_) | Err(SolverError::Inconsistent { .. }) => {
                Ok(Some(ConstraintStatus::Inconsistent))
            }
            Err(e) => Err(e),
        }
    }

    /// Marks the active constraints touching `region` with their outcome.
    fn mark_region(&mut self, region: &[usize]) {
        let ids: Vec<usize> = self
            .active_iter(&[])
            .filter(|(_, c)| c.bodies().iter().any(|b| region.contains(b)))
            .map(|(h, _)| h.id)
            .collect();
        self.mark_processed(&ids);
    }

    /// Step 3 of the module docs.
    fn main_path(
        &mut self,
        news: &[usize],
        excluded: &[usize],
        check: bool,
        tol: f64,
        restore: bool,
    ) -> Result<LeastMotionOutcome, SolverError> {
        let plain = |status| LeastMotionOutcome {
            status,
            disturbed: [None, None],
        };
        // The preparation check: an unmet constraint no body of which can move.
        let stuck = self.active_iter(&[]).any(|(h, c)| {
            c.bodies().iter().all(|&b| !self.movable_body(b)) && !self.handle_met(h.id, c)
        });
        if stuck {
            return Ok(plain(ConstraintStatus::Inconsistent));
        }
        if check
            && news.iter().any(|&id| {
                self.handle(id)
                    .is_some_and(|h| h.status == ConstraintStatus::Redundant)
            })
        {
            return Ok(plain(ConstraintStatus::Redundant));
        }
        let all_met = !news.is_empty()
            && news
                .iter()
                .all(|&id| self.constraint(id).is_some_and(|c| self.handle_met(id, c)));
        if all_met && let Some(outcome) = self.redundancy_check(news, check, tol, restore)? {
            return Ok(outcome);
        }
        let regions = self.regions(news, excluded);
        let start = self.poses();
        let cons = self.active_solve_list();
        for region in regions {
            let movable: Option<&[usize]> = region.as_deref();
            match self.do_solve(&cons, movable, None) {
                Ok(_) if self.all_constraints_met() => {
                    let moved: Vec<usize> = match &region {
                        Some(r) => r.clone(),
                        None => (0..self.bodies.len()).collect(),
                    };
                    self.mark_region(&moved);
                    return Ok(plain(ConstraintStatus::Solved));
                }
                Ok(_) | Err(SolverError::Inconsistent { .. }) => self.restore_poses(&start),
                Err(e) => {
                    self.restore_poses(&start);
                    return Err(e);
                }
            }
        }
        Ok(plain(ConstraintStatus::Inconsistent))
    }

    /// The movable regions the main path tries, in order (`None` = the whole system).
    fn regions(&self, news: &[usize], excluded: &[usize]) -> Vec<Option<Vec<usize>>> {
        let keep = |bodies: &[usize]| -> Vec<usize> {
            sorted_unique(
                bodies
                    .iter()
                    .copied()
                    .filter(|b| !excluded.contains(b) && self.movable_body(*b))
                    .collect(),
            )
        };
        let mut out: Vec<Option<Vec<usize>>> = Vec::new();
        let push = |r: Vec<usize>, out: &mut Vec<Option<Vec<usize>>>| {
            if !r.is_empty() && !out.contains(&Some(r.clone())) {
                out.push(Some(r));
            }
        };
        let sides = self.sides(news);
        let grounded_side = |cl: &Vec<usize>| cl.iter().any(|&b| !self.movable_body(b));
        let free: Vec<&Vec<usize>> = sides.iter().filter(|cl| !grounded_side(cl)).collect();
        let attached: Vec<&Vec<usize>> = sides.iter().filter(|cl| grounded_side(cl)).collect();
        if let Some(side) = free.first() {
            push(keep(side), &mut out);
        }
        if let Some(side) = attached.first() {
            push(keep(side), &mut out);
        }
        let seed: Vec<usize> = news
            .iter()
            .filter_map(|&id| self.constraint(id).map(Constraint2D::bodies))
            .flatten()
            .collect();
        let mut hood = sorted_unique(seed);
        for _ in 0..2 {
            let mut grown = hood.clone();
            for (_, c) in self.active_iter(&[]) {
                let bs = c.bodies();
                if bs.iter().any(|b| hood.contains(b)) {
                    grown.extend(bs);
                }
            }
            hood = sorted_unique(grown);
            push(keep(&hood), &mut out);
        }
        out.push(None);
        out
    }

    /// The redundancy check of new constraints that are already met. `None` when the
    /// main path must go on (the check is off).
    fn redundancy_check(
        &mut self,
        news: &[usize],
        check: bool,
        tol: f64,
        restore: bool,
    ) -> Result<Option<LeastMotionOutcome>, SolverError> {
        let all = self.active_solve_list();
        let without = |sys: &Self, drop: &[usize]| sys.active_solve_list_without(drop);
        let full_rank = self.rank_of(&all)?;
        if news.len() == 2 {
            let r0 = self.rank_of(&without(self, &[news[0]]))?;
            let r1 = self.rank_of(&without(self, &[news[1]]))?;
            if r0 == full_rank || r1 == full_rank {
                // One of the pair adds nothing the other does not: mutually redundant.
                let mutual = self.rank_of(&without(self, news))? == r0.min(r1);
                if mutual {
                    self.mark_redundant(news);
                    return Ok(Some(LeastMotionOutcome {
                        status: ConstraintStatus::Redundant,
                        disturbed: [None, None],
                    }));
                }
            }
            if !check {
                return Ok(Some(LeastMotionOutcome {
                    status: ConstraintStatus::Solved,
                    disturbed: [None, None],
                }));
            }
            let both = self.disturbance_test(news[0], tol, restore)?
                && self.disturbance_test(news[1], tol, restore)?;
            if both {
                self.mark_redundant(news);
                return Ok(Some(LeastMotionOutcome {
                    status: ConstraintStatus::Redundant,
                    disturbed: [Some(news[0]), Some(news[1])],
                }));
            }
            return Ok(Some(LeastMotionOutcome {
                status: ConstraintStatus::Solved,
                disturbed: [Some(news[0]), Some(news[1])],
            }));
        }
        if !check {
            return Ok(None);
        }
        let new = news[0];
        // The quick checks first: implied (redundant), then free (solved, no rank test).
        // A verdict here leaves the statuses as they are.
        if self.quick_implied(new) {
            return Ok(Some(LeastMotionOutcome {
                status: ConstraintStatus::Redundant,
                disturbed: [None, None],
            }));
        }
        if self.quick_free(new) {
            return Ok(Some(LeastMotionOutcome {
                status: ConstraintStatus::Solved,
                disturbed: [None, None],
            }));
        }
        match self.rank_verdict(new, full_rank)? {
            Some(true) => {
                return Ok(Some(LeastMotionOutcome {
                    status: ConstraintStatus::Redundant,
                    disturbed: [None, None],
                }));
            }
            Some(false) => {
                // Independent: already met, nothing moves.
                return Ok(Some(LeastMotionOutcome {
                    status: ConstraintStatus::Solved,
                    disturbed: [None, None],
                }));
            }
            None => {}
        }
        if self.value(new).is_none() {
            // No rank verdict and no target to perturb: taken as met.
            self.mark_processed(&[new]);
            return Ok(Some(LeastMotionOutcome {
                status: ConstraintStatus::Solved,
                disturbed: [None, None],
            }));
        }
        // No rank verdict: perturb the target.
        if self.disturbance_test(new, tol, restore)? {
            self.mark_redundant(&[new]);
            return Ok(Some(LeastMotionOutcome {
                status: ConstraintStatus::Redundant,
                disturbed: [Some(new), None],
            }));
        }
        Ok(Some(LeastMotionOutcome {
            status: ConstraintStatus::Solved,
            disturbed: [Some(new), None],
        }))
    }

    /// The rank verdict on a new constraint that is already met: `Some(true)` when it is
    /// redundant (leaving it out keeps the rank of the active constraint equations),
    /// `Some(false)` when it is independent, `None` when the rank does not decide and the
    /// target is perturbed instead. There is no verdict when a dimension variable drives
    /// the constraint; when its two bodies lie on different sides (each body's related
    /// bodies without the constraint, see [`Self::related_bodies`], must hold the other
    /// and be as many); when a constraint touching the side involves an ellipse, a
    /// B-spline or a host curve; when the side has fewer than [`RANK_VERDICT_MIN_SIDE`]
    /// bodies and one of them is neither a point body nor a line body (see
    /// [`BodyKind`]); and when the rank of the active equations is zero.
    fn rank_verdict(&self, new: usize, full_rank: usize) -> Result<Option<bool>, SolverError> {
        if self.dimension_variable(new).is_some() {
            return Ok(None);
        }
        let Some(c) = self.constraint(new) else {
            return Ok(None);
        };
        let bodies = c.bodies();
        let (Some(b1), Some(b2)) = (bodies.iter().copied().min(), bodies.iter().copied().max())
        else {
            return Ok(None);
        };
        let side1 = self.related_bodies(b1, new);
        let side2 = self.related_bodies(b2, new);
        if side1.len() != side2.len() || !side2.contains(&b1) || !side1.contains(&b2) {
            return Ok(None);
        }
        for (_, k) in self.active_iter(&[new]) {
            if k.bodies().iter().any(|b| side1.contains(b)) && on_curve(k) {
                return Ok(None);
            }
        }
        let simple = side1
            .iter()
            .all(|&b| matches!(self.body_kind(b), BodyKind::Point | BodyKind::Line));
        if !simple && side1.len() < RANK_VERDICT_MIN_SIDE {
            return Ok(None);
        }
        if full_rank == 0 {
            return Ok(None);
        }
        let without = self.active_solve_list_without(&[new]);
        Ok(Some(self.rank_of(&without)? == full_rank))
    }

    /// The disturbance test of a value constraint: its target is tried at `+tol`, then at
    /// `-tol`, each through the minimum-movement solve of an unmet constraint; true when
    /// both perturbed solves are inconsistent (the constraint is implied). The target is put back; the poses come back when `restore` is on (off,
    /// the last perturbed solution stays).
    fn disturbance_test(
        &mut self,
        id: usize,
        tol: f64,
        restore: bool,
    ) -> Result<bool, SolverError> {
        let Some(value) = self.value(id) else {
            return Ok(true);
        };
        let start = self.poses();
        let mut inconsistent = 0;
        for delta in [tol, -tol] {
            self.write_value(id, value + delta);
            match self.min_movement_solve(id) {
                Ok(ConstraintStatus::Inconsistent) => inconsistent += 1,
                Ok(_) => {}
                Err(e) => {
                    self.write_value(id, value);
                    self.restore_poses(&start);
                    return Err(e);
                }
            }
            if inconsistent == 0 {
                break;
            }
        }
        self.write_value(id, value);
        if restore {
            self.restore_poses(&start);
        }
        Ok(inconsistent == 2)
    }

    fn mark_redundant(&mut self, ids: &[usize]) {
        for (h, _) in self.constraints.iter_mut() {
            if ids.contains(&h.id) {
                h.status = if h.allow_redundant {
                    ConstraintStatus::Solved
                } else {
                    ConstraintStatus::Redundant
                };
            }
        }
    }

    /// Whether the constraint behind `id` is implied by the other active constraints:
    /// leaving it out does not lower the rank of the constraint equations at the current
    /// pose.
    pub fn is_implied(&self, id: usize) -> Result<bool, SolverError> {
        let mut with = self.active_solve_list();
        if let Some(c) = self
            .handle(id)
            .filter(|h| !h.active)
            .and_then(|_| self.constraint(id))
        {
            with.extend(self.expand([(id, c)]));
        }
        let without = self.active_solve_list_without(&[id]);
        Ok(self.rank_of(&without)? == self.rank_of(&with)?)
    }

    /// Solves the parts of the system the constraints `cons` touch: every cluster of
    /// bodies (tied together by active constraints) that holds a body of one of them, with
    /// all of that cluster's constraints; the other clusters are left alone — their bodies
    /// do not move and their statuses stay. An empty `cons` means the whole system. An
    /// unknown handle fails the call before anything changes.
    ///
    /// The constraints in those clusters that are not met yet are set aside and then put
    /// back one at a time, in creation order, each through the least-motion solve
    /// (disturbance tolerance 0.0002, restore on, redundancy check off); the first one that
    /// fails stops the pass. When more than one constraint is still pending at that point,
    /// every pending constraint is put back and one full solve of the clusters runs. On
    /// failure the poses go back to where they were, the failed constraints are marked
    /// [`ConstraintStatus::Inconsistent`] and recorded in
    /// [`Self::rejected_constraints`] — all the pending ones after the full solve, otherwise
    /// the pending one plus every other unmet constraint of the clusters.
    pub fn solve_constraint_set(
        &mut self,
        cons: &[usize],
    ) -> Result<super::SolveReport, SolverError> {
        self.begin(
            "solve_constraint_set",
            cons.iter().map(|&h| JournalArg::Handle(h)).collect(),
            format!("solve_constraint_set({cons:?})"),
        );
        let result = self.solve_constraint_set_inner(cons);
        self.end(
            "solve_constraint_set",
            match &result {
                Ok(r) => r.status.as_i32(),
                Err(e) => e.status().as_i32(),
            },
        );
        result
    }

    fn solve_constraint_set_inner(
        &mut self,
        cons: &[usize],
    ) -> Result<super::SolveReport, SolverError> {
        if cons.iter().any(|&id| self.handle(id).is_none()) {
            return Err(SolverError::InvalidHandle);
        }
        self.validate_poses(None)?;
        self.solve_count += 1;
        let before = self.poses();
        // The clusters in scope.
        let scope: Vec<usize> = if cons.is_empty() {
            (0..self.bodies.len()).collect()
        } else {
            let seeds: Vec<usize> = cons
                .iter()
                .filter_map(|&id| self.constraint(id).map(Constraint2D::bodies))
                .flatten()
                .collect();
            sorted_unique(
                self.clusters_where(|h| h.active)
                    .into_iter()
                    .filter(|cl| cl.iter().any(|b| seeds.contains(b)))
                    .flatten()
                    .collect(),
            )
        };
        let in_scope: Vec<usize> = self
            .active_iter(&[])
            .filter(|(_, c)| c.bodies().iter().all(|b| scope.contains(b)))
            .map(|(h, _)| h.id)
            .collect();
        // Bodies outside the scope are not part of the problem.
        let outside: Vec<(usize, bool)> = (0..self.bodies.len())
            .filter(|b| !scope.contains(b))
            .map(|b| (b, self.bodies[b].externally_driven))
            .collect();
        for &(b, _) in &outside {
            self.bodies[b].externally_driven = true;
        }
        let pending: Vec<usize> = in_scope
            .iter()
            .copied()
            .filter(|&id| self.constraint(id).is_some_and(|c| !self.handle_met(id, c)))
            .collect();
        for (h, _) in self.constraints.iter_mut() {
            if pending.contains(&h.id) {
                h.active = false;
            }
        }
        let mut left = pending.len();
        let mut iterations = 0;
        for (i, &id) in pending.iter().enumerate() {
            if let Ok(h) = self.handle_mut(id) {
                h.active = true;
            }
            let outcome = self.least_motion_solve_with(
                Some(id),
                &[],
                self.solve_mode,
                false,
                false,
                0.0002,
                true,
            );
            if !outcome.status.is_success() {
                left = pending.len() - i;
                break;
            }
            left = pending.len() - i - 1;
            iterations += 1;
        }
        for (h, _) in self.constraints.iter_mut() {
            if pending.contains(&h.id) {
                h.active = true;
            }
        }
        let mut result = if left == 0 {
            Ok(())
        } else {
            Err(pending[pending.len() - left..].to_vec())
        };
        if let Err(waiting) = &result
            && waiting.len() > 1
        {
            let waiting = waiting.clone();
            let problem = self.solve_list_of(&in_scope);
            match self.newton_solve_with(&problem, Some(&scope), None) {
                Ok(_) if problem.iter().all(|(_, c)| self.constraint_met(c)) => result = Ok(()),
                Ok(_) | Err(SolverError::Inconsistent { .. }) => {
                    self.restore_poses(&before);
                    for (h, _) in self.constraints.iter_mut() {
                        if waiting.contains(&h.id) {
                            h.status = ConstraintStatus::Inconsistent;
                        }
                    }
                    self.set_failed(waiting);
                    result = Err(Vec::new());
                }
                Err(e) => {
                    self.restore_poses(&before);
                    for &(b, flag) in &outside {
                        self.bodies[b].externally_driven = flag;
                    }
                    return Err(e);
                }
            }
        }
        for &(b, flag) in &outside {
            self.bodies[b].externally_driven = flag;
        }
        self.track_changes(&before);
        match result {
            Ok(()) => {
                self.mark_processed(&in_scope);
                self.failed.clear();
                Ok(super::SolveReport {
                    iterations,
                    converged: true,
                    final_residual: 0.0,
                    attempts: 0,
                    status: self.success_status(),
                })
            }
            Err(waiting) => {
                if !waiting.is_empty() {
                    self.restore_poses(&before);
                    self.track_changes(&before);
                    let mut failed = waiting.clone();
                    failed.extend(in_scope.iter().copied().filter(|&id| {
                        self.constraint(id).is_some_and(|c| !self.handle_met(id, c))
                    }));
                    for (h, _) in self.constraints.iter_mut() {
                        if failed.contains(&h.id) {
                            h.status = ConstraintStatus::Inconsistent;
                        }
                    }
                    self.set_failed(failed);
                }
                Err(SolverError::Inconsistent { iterations })
            }
        }
    }

    /// The assembly solve: one full solve of every active constraint (joints and assembly
    /// constraints together). When it is inconsistent and `retry` is on, constraints are
    /// relaxed (deactivated) and the solve repeats: first, for each unmet value
    /// constraint, every other relaxable value constraint of the same kind; when that
    /// relaxes nothing, the whole lowest occupied priority level among the relaxable
    /// constraints. Only active constraints below priority 4 are relaxable. Once the
    /// solve is consistent the relaxed constraints are deleted; when nothing is left to
    /// relax the state is [`AssemblyState::Inconsistent`]. With `remove` the alternate
    /// mode runs instead: the constraints the inconsistency analysis flags are deleted in
    /// ascending priority, up to the first one above the last deleted priority, and the
    /// solve runs once more.
    pub fn solve_assembly(
        &mut self,
        retry: bool,
        remove: bool,
    ) -> (ConstraintStatus, AssemblyState) {
        let mut status = status_of_solve(self.solve());
        if status != ConstraintStatus::Inconsistent {
            return (status, AssemblyState::from_status(status));
        }
        if !retry {
            return (status, AssemblyState::Inconsistent);
        }
        if remove {
            let mut flagged: Vec<(u8, usize)> = self
                .inconsistent_constraints()
                .iter()
                .map(|h| (h.priority, h.id))
                .collect();
            flagged.sort_by_key(|&(p, _)| p);
            let mut last: Option<u8> = None;
            for (p, id) in flagged {
                if last.is_some_and(|l| p > l) {
                    break;
                }
                let _ = self.remove_constraint(id);
                last = Some(p);
            }
            status = status_of_solve(self.solve());
            return (status, AssemblyState::from_status(status));
        }
        let mut relaxed: Vec<usize> = Vec::new();
        while status == ConstraintStatus::Inconsistent {
            let round = self.relax_round();
            if round.is_empty() {
                // Nothing left to relax: put the relaxed constraints back.
                for &id in &relaxed {
                    let _ = self.set_handle_active(id, true);
                }
                return (status, AssemblyState::Inconsistent);
            }
            relaxed.extend(round);
            status = status_of_solve(self.solve());
        }
        for id in relaxed {
            let _ = self.remove_constraint(id);
        }
        (status, AssemblyState::from_status(status))
    }

    /// One relaxation round; returns the constraints it deactivated.
    fn relax_round(&mut self) -> Vec<usize> {
        let relaxable = |h: &super::ConstraintHandle| h.active && h.priority < RELAXABLE_BELOW;
        let failing: Vec<(usize, &'static str)> = self
            .constraints
            .iter()
            .filter(|(h, c)| {
                h.active && h.status == ConstraintStatus::Inconsistent && c.has_value()
            })
            .map(|(h, c)| (h.id, c.kind_name()))
            .collect();
        let mut picked: Vec<usize> = Vec::new();
        for (id, kind) in &failing {
            for (h, c) in &self.constraints {
                if h.id != *id
                    && relaxable(h)
                    && c.has_value()
                    && c.kind_name() == *kind
                    && !picked.contains(&h.id)
                {
                    picked.push(h.id);
                }
            }
        }
        if picked.is_empty() {
            let mut order: Vec<(u8, usize, bool)> = self
                .constraints
                .iter()
                .map(|(h, _)| (h.priority, h.id, relaxable(h)))
                .collect();
            order.sort_by_key(|&(p, _, _)| p);
            let mut last: Option<u8> = None;
            for (p, id, can) in order {
                match last {
                    None if p >= RELAXABLE_BELOW => break,
                    Some(l) if p > l => break,
                    _ => {}
                }
                if can {
                    picked.push(id);
                    last = Some(p);
                }
            }
        }
        for &id in &picked {
            let _ = self.set_handle_active(id, false);
        }
        picked
    }

    /// The bodies related to `seed` for the minimum-movement solve: the solve-level body
    /// graph (one vertex per body, helper bodies included; one edge per pair of bodies of
    /// each piece of every active constraint and of every group child, see
    /// [`Self::side_pieces`]) is split into its biconnected blocks; the walk starts at the blocks holding `seed` (when it is not
    /// grounded) and passes from a block to the other blocks of an articulation body
    /// unless that body is grounded, or is a line body (see [`BodyKind`]) held on the
    /// block it comes from by a single piece of a zero point-line distance or of an angle,
    /// or on the block it goes into by a single piece of a zero point-line distance. The
    /// side is `seed` and every body of the blocks reached that is not grounded.
    fn related_bodies(&self, seed: usize, new: usize) -> Vec<usize> {
        let n = self.bodies.len() + self.helpers.len();
        let pieces = self.side_pieces(new);
        let mut edges: Vec<(usize, usize, usize)> = Vec::new();
        for (k, (_, p)) in pieces.iter().enumerate() {
            let bs = sorted_unique(p.bodies().into_iter().filter(|&b| b < n).collect());
            for i in 0..bs.len() {
                for j in i + 1..bs.len() {
                    edges.push((bs[i], bs[j], k));
                }
            }
        }
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        for (k, &(a, b, _)) in edges.iter().enumerate() {
            adj[a].push(k);
            adj[b].push(k);
        }
        // Tarjan's biconnected components over the edges.
        let mut disc = vec![0usize; n];
        let mut low = vec![0usize; n];
        let mut time = 0usize;
        let mut stack: Vec<usize> = Vec::new();
        let mut blocks: Vec<Vec<usize>> = Vec::new();
        for root in 0..n {
            if disc[root] != 0 {
                continue;
            }
            time += 1;
            disc[root] = time;
            low[root] = time;
            // (vertex, edge it was entered by, next adjacency index)
            let mut dfs: Vec<(usize, usize, usize)> = vec![(root, usize::MAX, 0)];
            while let Some(&mut (v, via, ref mut next)) = dfs.last_mut() {
                if *next < adj[v].len() {
                    let k = adj[v][*next];
                    *next += 1;
                    if k == via {
                        continue;
                    }
                    let (a, b, _) = edges[k];
                    let w = if a == v { b } else { a };
                    if disc[w] == 0 {
                        stack.push(k);
                        time += 1;
                        disc[w] = time;
                        low[w] = time;
                        dfs.push((w, k, 0));
                    } else if disc[w] < disc[v] {
                        stack.push(k);
                        low[v] = low[v].min(disc[w]);
                    }
                } else {
                    dfs.pop();
                    if let Some(&(u, _, _)) = dfs.last() {
                        low[u] = low[u].min(low[v]);
                        if low[v] >= disc[u] {
                            let mut members: Vec<usize> = Vec::new();
                            while let Some(k) = stack.pop() {
                                members.push(edges[k].0);
                                members.push(edges[k].1);
                                if k == via {
                                    break;
                                }
                            }
                            blocks.push(sorted_unique(members));
                        }
                    }
                }
            }
        }
        // A body without edges is a block of its own.
        for (b, a) in adj.iter().enumerate() {
            if a.is_empty() {
                blocks.push(vec![b]);
            }
        }
        let users = self.bodies.len();
        let grounded = |b: usize| {
            if b < users {
                !self.movable_body(b)
            } else {
                self.helpers[b - users].body.grounded
            }
        };
        let lin = self.linear_tolerance();
        // The constraint owning the one piece joining `v` to block `blk`, if there is
        // exactly one such piece and it belongs to a constraint rather than a group.
        let single_into = |v: usize, blk: &[usize]| -> Option<usize> {
            let joins: Vec<Option<usize>> = pieces
                .iter()
                .filter(|(_, p)| {
                    p.bodies().contains(&v)
                        && Self::other_body(p, v).is_some_and(|o| blk.contains(&o))
                })
                .map(|&(owner, _)| owner)
                .collect();
            if joins.len() == 1 { joins[0] } else { None }
        };
        let plain = |id: usize, code: u16| {
            self.constraint(id).is_some_and(|c| {
                body_kinds::type_code(c) == Some(code)
                    && self.constraint_mode(id, c) == 0
                    && !self.driven_by_variable(id, c)
            })
        };
        let zero_on_line =
            |id: usize| plain(id, code::POINT_LINE) && self.value_or_zero(id).abs() < lin;
        // Whether the walk passes through articulation body `v` from block `from` into
        // block `to`: never through a grounded body; a line body stops it when a single
        // zero point-line distance or a single angle joins it to `from`, or a single zero
        // point-line distance joins it to `to`.
        let passes = |v: usize, from: usize, to: usize| -> bool {
            if grounded(v) {
                return false;
            }
            if self.body_kind(v) != BodyKind::Line {
                return true;
            }
            if let Some(id) = single_into(v, &blocks[from])
                && (zero_on_line(id) || plain(id, code::ANGLE))
            {
                return false;
            }
            !single_into(v, &blocks[to]).is_some_and(zero_on_line)
        };
        let mut reached = vec![false; blocks.len()];
        let mut queue: Vec<usize> = Vec::new();
        if !grounded(seed) {
            for (i, blk) in blocks.iter().enumerate() {
                if blk.contains(&seed) {
                    reached[i] = true;
                    queue.push(i);
                }
            }
        }
        while let Some(i) = queue.pop() {
            for &v in &blocks[i] {
                for (j, blk) in blocks.iter().enumerate() {
                    if !reached[j] && blk.contains(&v) && passes(v, i, j) {
                        reached[j] = true;
                        queue.push(j);
                    }
                }
            }
        }
        let mut out: Vec<usize> = vec![seed];
        for (i, blk) in blocks.iter().enumerate() {
            if reached[i] {
                out.extend(blk.iter().copied().filter(|&b| !grounded(b)));
            }
        }
        sorted_unique(out)
    }
    /// The pieces the side walk of [`Self::related_bodies`] builds its graph from, each
    /// with the constraint owning it (`None` for a group child): the solve list of every
    /// active constraint (helper bodies at their global index), then the group children.
    /// The new constraint `new` is left out unless it is a symmetry, or a tangency of a
    /// line or an ellipse to a circle with a tangent point.
    fn side_pieces(&self, new: usize) -> Vec<(Option<usize>, Constraint2D)> {
        use Constraint2D as C;
        let keep_new = self.constraint(new).is_some_and(|c| {
            matches!(
                c,
                C::MirroredPoints { .. }
                    | C::SymmetricDirections { .. }
                    | C::SymmetricLines { .. }
                    | C::SymmetricCircles { .. }
                    | C::SymmetricEllipses { .. }
                    | C::TangentLineCircle {
                        tangent_point: Some(_),
                        ..
                    }
                    | C::TangentCircleEllipse {
                        tangent_point: Some(_),
                        ..
                    }
            )
        });
        let mut out: Vec<(Option<usize>, Constraint2D)> = Vec::new();
        for (h, c) in self.active_iter(&[]) {
            if h.id == new && !keep_new {
                continue;
            }
            for (_, p) in self.expand([(h.id, c)]) {
                out.push((Some(h.id), p));
            }
        }
        out.extend(self.group_children().into_iter().map(|(_, p)| (None, p)));
        out
    }

    /// The number of constraints, active or not, that act on `body`.
    fn constraint_count(&self, body: usize) -> usize {
        self.constraints
            .iter()
            .filter(|(_, c)| c.bodies().contains(&body))
            .count()
    }

    /// The number of distinct bodies joined to `body` by an active constraint.
    fn neighbour_count(&self, body: usize) -> usize {
        let mut seen: Vec<usize> = Vec::new();
        for (_, c) in self.active_iter(&[]) {
            let bs = c.bodies();
            if !bs.contains(&body) {
                continue;
            }
            for b in bs {
                if b != body && !seen.contains(&b) {
                    seen.push(b);
                }
            }
        }
        seen.len()
    }

    /// The minimum-movement solve of the new constraint `new`: every body starts held
    /// except the start body, and each failed solve frees one more ring of the bodies
    /// sharing an active constraint with a free one (at most 20 rings, 5 when the system
    /// holds more than 249 bodies). The first trial starts from the constraint's second
    /// body with its first body held; when that fails the second trial starts from the
    /// first body with the second held; when both fail the whole system is solved once.
    /// Grounded and externally driven bodies never move. On failure every body is back at
    /// its pose from before the call.
    ///
    /// When the new constraint is a signed point-line or line-line distance, or a
    /// point-point distance above the linear tolerance that no dimension variable drives,
    /// every numeric solve of the call starts with the least-motion descent (see
    /// [`least_motion_descent`](super::least_motion_descent)).
    ///
    /// # Errors
    /// [`SolverError::InvalidHandle`] for an unknown handle; numerical failures of the
    /// solve.
    pub fn min_movement_solve(&mut self, new: usize) -> Result<ConstraintStatus, SolverError> {
        let lin = self.tol.linear_tolerance();
        let descent = match self.constraint(new) {
            Some(Constraint2D::SignedPointLineDistance { .. })
            | Some(Constraint2D::SignedLineLineDistance { .. }) => true,
            Some(Constraint2D::PointPointDistance { value, .. }) => {
                value.abs() > lin && self.dimension_variable(new).is_none()
            }
            _ => false,
        };
        let prior = std::mem::replace(&mut self.descent, descent);
        let result = self.min_movement_trials(new);
        self.descent = prior;
        result
    }

    /// The trials of [`Self::min_movement_solve`].
    fn min_movement_trials(&mut self, new: usize) -> Result<ConstraintStatus, SolverError> {
        let bodies = self
            .constraint(new)
            .ok_or(SolverError::InvalidHandle)?
            .bodies();
        self.validate_poses(None)?;
        let start = self.poses();
        self.prepare();
        let cons = self.active_solve_list();
        let first = bodies.iter().copied().min();
        let second = bodies.iter().copied().max();
        let max_rings = if self.bodies.len() > 249 { 5 } else { 20 };
        let mut trials: Vec<(usize, Option<usize>)> = Vec::new();
        if let (Some(b1), Some(b2)) = (first, second)
            && b1 != b2
        {
            // A body with a single neighbour moves and nothing is held; otherwise the
            // body carrying fewer constraints moves and the other is held, the second
            // body moving on a tie.
            let (n1, n2) = (self.neighbour_count(b1), self.neighbour_count(b2));
            if n1 == 1 && n2 >= 2 {
                trials.push((b1, None));
            } else if n1 >= 2 && n2 == 1 {
                trials.push((b2, None));
            } else if self.constraint_count(b1) < self.constraint_count(b2) {
                trials.push((b1, Some(b2)));
                trials.push((b2, Some(b1)));
            } else {
                trials.push((b2, Some(b1)));
                trials.push((b1, Some(b2)));
            }
        } else if let Some(b) = second {
            trials.push((b, None));
        }
        for (from, held) in trials {
            if !self.movable_body(from) {
                continue;
            }
            // Only the bodies related to the start body may be freed.
            let freeable: Vec<usize> = self
                .related_bodies(from, new)
                .into_iter()
                .filter(|&b| b < self.bodies.len() && Some(b) != held)
                .collect();
            let mut free: Vec<usize> = vec![from];
            for _ in 0..=max_rings {
                match self.do_solve(&cons, Some(&free), None) {
                    Ok(_) if self.all_constraints_met() => {
                        self.mark_region(&free);
                        return Ok(ConstraintStatus::Solved);
                    }
                    Ok(_) | Err(SolverError::Inconsistent { .. }) => self.restore_poses(&start),
                    Err(e) => {
                        self.restore_poses(&start);
                        return Err(e);
                    }
                }
                let mut ring: Vec<usize> = Vec::new();
                // Two bodies are neighbours when an active constraint joins them.
                for (_, c) in self.active_iter(&[]) {
                    let bs = c.bodies();
                    if !bs.iter().any(|b| free.contains(b)) {
                        continue;
                    }
                    for b in bs {
                        if !free.contains(&b)
                            && !ring.contains(&b)
                            && Some(b) != held
                            && freeable.contains(&b)
                            && self.movable_body(b)
                        {
                            ring.push(b);
                        }
                    }
                }
                if ring.is_empty() {
                    break;
                }
                ring.sort_unstable();
                free.extend(ring);
                free.sort_unstable();
            }
        }
        match self.do_solve(&cons, None, None) {
            Ok(_) if self.all_constraints_met() => {
                let all: Vec<usize> = (0..self.bodies.len()).collect();
                self.mark_region(&all);
                Ok(ConstraintStatus::Solved)
            }
            Ok(_) | Err(SolverError::Inconsistent { .. }) => {
                self.restore_poses(&start);
                Ok(ConstraintStatus::Inconsistent)
            }
            Err(e) => {
                self.restore_poses(&start);
                Err(e)
            }
        }
    }
}

/// Whether a constraint involves an ellipse, a B-spline or a host curve.
fn on_curve(c: &Constraint2D) -> bool {
    matches!(
        c,
        Constraint2D::SymmetricEllipses { .. }
            | Constraint2D::PointOnEllipse { .. }
            | Constraint2D::PerpendicularLineEllipse { .. }
            | Constraint2D::TangentLineEllipse { .. }
            | Constraint2D::TangentCircleEllipse { .. }
            | Constraint2D::EqualEllipses { .. }
            | Constraint2D::TangentEllipses { .. }
            | Constraint2D::TangentEllipseCurve { .. }
            | Constraint2D::PointOnBSpline { .. }
            | Constraint2D::PerpendicularLineBSpline { .. }
            | Constraint2D::TangentLineBSpline { .. }
            | Constraint2D::PointOnCurve { .. }
            | Constraint2D::TangentCircleCurve { .. }
    )
}

/// The status of a solve result.
fn status_of_solve(result: Result<super::SolveReport, SolverError>) -> ConstraintStatus {
    match result {
        Ok(r) => r.status,
        Err(e) => e.status(),
    }
}

/// The journal argument of an output slot: null when the caller does not want it.
fn slot(wanted: bool) -> JournalArg {
    if wanted {
        JournalArg::Output
    } else {
        JournalArg::Null
    }
}
