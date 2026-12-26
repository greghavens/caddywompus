//! The one-body solver and the quick solve that calls it.
//!
//! **The one-body solver** places a single body from the constraints listed for it, in
//! order, each by a closed form. The body's state (see `body_state`) is first reset to
//! free in translation, retaining any rotation lock. Each constraint then either moves the body and fixes
//! part of its freedom, finds it already met (redundant) or cannot be met (inconsistent),
//! or is left undecided (no closed form for the state the body is in). An undecided
//! constraint is tried once more after the others, when the last of them was solved. An
//! inconsistent one ends the solve unless the solve mode keeps going on failure. While the
//! body is held, each constraint is only tested.
//!
//! Of the closed forms, the angle between directions is ported: with the rotation free it
//! turns the body about the state's origin (see [`plane_math::angle_rotation`]) and fixes
//! the rotation. Point-on-line and point-line distances remove translation
//! along the normal. A coincidence pins a point and a second
//! distinct pin fixes the rotation about the first.
//!
//! **The quick solve** runs before the staged solve. It gives up (no verdict) when any
//! constraint is held in the exact directed mode. Otherwise it collects the bodies that
//! may move and carry an unmet constraint; a body every other such body is joined to by
//! an unmet constraint is a candidate. For the first candidate, in descending body order,
//! its neighbours are held and the one-body solver places it from the active constraints
//! on its edges, in order of precedence. The quick solve succeeds when afterwards every
//! constraint is met, the pieces of compounds and the children of groups included;
//! otherwise the body goes back and the next candidate is tried. With no unmet system
//! constraint it succeeds when every group is met too.
//!
//! [`plane_math::angle_rotation`]: super::plane_math::angle_rotation

use super::ConstraintSystem;
use super::body_kinds::{self, code};
use super::body_state::{
    BodyState, ROTATION_FIXED, ROTATION_FREE, TRANSLATION_FIXED, TRANSLATION_FREE, TRANSLATION_LINE,
};
use super::edges::multiple_of_pi;
use super::plane_math::{AngleRotation, Mat2, angle_rotation};
use crate::angle::AngleMode;
use crate::constraints::{Constraint2D, Ctx};
use crate::system::ConstraintStatus;

/// A result of the closed-form solvers: solved, redundant, inconsistent or undecided.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Placed {
    /// The constraint is met and the body's freedom reduced.
    Solved,
    /// The constraint was already met.
    Redundant,
    /// The constraint cannot be met.
    Inconsistent,
    /// No closed form applies.
    Undecided,
}

/// Solve mode bit: an inconsistent constraint does not end a one-body solve.
const KEEP_GOING: u32 = 4;

impl ConstraintSystem {
    /// The placement state of body `b`, made on first use.
    pub(super) fn body_state_mut(&mut self, b: usize) -> &mut BodyState {
        if self.body_states.len() <= b {
            self.body_states.resize(b + 1, BodyState::default());
        }
        &mut self.body_states[b]
    }

    /// Body `b`'s transform as a matrix.
    fn body_matrix(&self, b: usize) -> Mat2 {
        let st = self.state();
        let p = st.ctx().pose(b);
        Mat2 {
            m: [p.a00, p.a01, p.tx, p.a10, p.a11, p.ty, 0.0, 0.0, 1.0],
        }
    }

    /// Applies `m` to body `b`'s transform (the new transform is `m` times the old).
    fn apply_to_body(&mut self, b: usize, m: &Mat2) {
        let t = m.mul(&self.body_matrix(b));
        let body = &mut self.bodies[b];
        body.x = t.m[2];
        body.y = t.m[5];
        body.set_rotation_exact(t.m[0], t.m[3]);
    }

    /// Whether body `b` is held for the one-body solver: it may not move in this solve.
    fn held_for_placement(&self, b: usize, movable: Option<&[usize]>) -> bool {
        !self.movable_body(b) || movable.is_some_and(|m| !m.contains(&b))
    }

    /// The one-body solver: places body `b` from the constraints `list` (system
    /// constraint ids, in order), under solve mode `mode`. Returns
    /// [`ConstraintStatus::Solved`] or [`ConstraintStatus::Inconsistent`].
    pub(super) fn place_one_body(
        &mut self,
        b: usize,
        list: &[usize],
        mode: u32,
        held: bool,
    ) -> ConstraintStatus {
        let locked = self.bodies[b].rotation_locked;
        self.body_state_mut(b).reset(locked, false, false);
        let mut status = ConstraintStatus::Solved;
        let mut deferred: Option<usize> = None;
        let mut last = Placed::Undecided;
        let mut queue: Vec<usize> = list.to_vec();
        let mut i = 0;
        loop {
            let id = if i < queue.len() {
                queue[i]
            } else {
                match deferred.take() {
                    Some(d) if last == Placed::Solved => {
                        queue.push(d);
                        d
                    }
                    _ => break,
                }
            };
            i += 1;
            let Some(c) = self.constraint(id).cloned() else {
                continue;
            };
            let r = if held {
                if self.handle_met(id, &c) {
                    Placed::Redundant
                } else {
                    Placed::Inconsistent
                }
            } else {
                match body_kinds::type_code(&c) {
                    Some(code::POINT_ON_LINE | code::SIGNED_POINT_LINE | code::POINT_LINE) => {
                        self.place_on_line(b, id, &c)
                    }
                    Some(code::SYMMETRIC_POINTS | code::EQUAL_POINT_LINE) => {
                        self.place_by_equal_distance(b, id, &c)
                    }
                    Some(code::COINCIDENT) => self.place_by_pin(b, id, &c),
                    Some(code::ANGLE) => self.place_by_angle(b, id, &c),
                    _ => Placed::Undecided,
                }
            };
            if r == Placed::Undecided && deferred.is_none() && i <= list.len() {
                deferred = Some(id);
            }
            last = r;
            if r == Placed::Inconsistent {
                status = ConstraintStatus::Inconsistent;
                if mode & KEEP_GOING == 0 {
                    break;
                }
            }
        }
        status
    }

    /// With the other point and both lines held, equal distances reduce
    /// to a single offset. A symmetry stores both orders of the pair.
    fn place_by_equal_distance(&mut self, b: usize, id: usize, c: &Constraint2D) -> Placed {
        use crate::constraints::BodyPair;
        let piece = if matches!(c, Constraint2D::MirroredPoints { .. }) {
            let Some(piece) = self.prepared.get(&id).and_then(|p| {
                p.pieces.iter().find_map(|(_, piece)| match piece {
                    Constraint2D::EqualPointLineDistances { point1_body, .. }
                        if *point1_body == b =>
                    {
                        Some(piece)
                    }
                    _ => None,
                })
            }) else {
                return Placed::Undecided;
            };
            piece
        } else {
            c
        };
        let Constraint2D::EqualPointLineDistances {
            point1,
            point1_body,
            line1a,
            line1b,
            line1_body,
            point2,
            point2_body,
            line2a,
            line2b,
            line2_body,
            absolute,
            ..
        } = *piece
        else {
            return Placed::Undecided;
        };
        let mut own = (point1_body, point1, line1_body, line1a, line1b);
        let mut other = (point2_body, point2, line2_body, line2a, line2b);
        if other.0 == b {
            std::mem::swap(&mut own, &mut other);
        }
        if own.0 != b || other.0 == b || own.2 == b || other.2 == b {
            return Placed::Undecided;
        }
        let a = self.world_point(other.2, other.3);
        let d = self.world_point(other.2, other.4).minus(a);
        if d.len() <= self.tol.linear_tolerance() {
            return Placed::Undecided;
        }
        let value = d.unit().cross(self.world_point(other.0, other.1).minus(a));
        let (point_body, point, line_body, line1, line2) = own;
        let geom = BodyPair {
            body_a: Some(point_body),
            body_b: Some(line_body),
        };
        let offset = if absolute {
            Constraint2D::PointLineDistance {
                geom,
                point,
                point_body,
                line1,
                line1_body: line_body,
                line2,
                line2_body: line_body,
                value,
            }
        } else {
            Constraint2D::SignedPointLineDistance {
                geom,
                point,
                line1,
                line2,
                value,
            }
        };
        self.place_on_line(b, id, &offset)
    }

    /// Project the moving point or line along the line normal. A second
    /// independent normal fixes the remaining translation along the first line.
    fn place_on_line(&mut self, b: usize, id: usize, c: &Constraint2D) -> Placed {
        let (i, j, p, l1, l2, value) = match c {
            Constraint2D::PointLineDistance {
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                value,
                ..
            } if line1_body == line2_body => (
                Some(*point_body),
                Some(*line1_body),
                *point,
                *line1,
                *line2,
                *value,
            ),
            Constraint2D::PointOnLine {
                geom,
                point,
                line1,
                line2,
            } => (geom.body_a, geom.body_b, *point, *line1, *line2, 0.),
            Constraint2D::SignedPointLineDistance {
                geom,
                point,
                line1,
                line2,
                value,
            } => (geom.body_a, geom.body_b, *point, *line1, *line2, *value),
            _ => return Placed::Undecided,
        };
        let (Some(i), Some(j)) = (i, j) else {
            return Placed::Undecided;
        };
        if i == j || (b != i && b != j) {
            return Placed::Undecided;
        }
        let state = *self.body_state_mut(b);
        if state.flag != 0 {
            return Placed::Undecided;
        }
        let p = self.world_point(i, p);
        let a = self.world_point(j, l1);
        let d = self.world_point(j, l2).minus(a);
        let tol = self.tol.linear_tolerance();
        if d.len() <= tol {
            return Placed::Undecided;
        }
        let dir = d.unit();
        let normal = dir.perp();
        let measured = p.minus(a).dot(normal);
        let target = if matches!(c, Constraint2D::PointLineDistance { .. }) {
            if measured < 0. {
                -value.abs()
            } else {
                value.abs()
            }
        } else {
            value
        };
        let error = target - measured;
        let travel = if b == i { error } else { -error };
        match state.translation {
            TRANSLATION_FREE => {
                let delta = normal.scale(travel);
                self.apply_to_body(b, &Mat2::translation(delta));
                let s = self.body_state_mut(b);
                s.translation = TRANSLATION_LINE;
                s.d = dir;
                s.d_fixed = b == i || state.rotation == ROTATION_FIXED;
                if !s.d_fixed {
                    s.d = crate::geom::V2::new(l2.x - l1.x, l2.y - l1.y).unit();
                }
                s.o = if b == i { p.plus(delta) } else { p };
                s.o_fixed = true;
                Placed::Solved
            }
            TRANSLATION_FIXED if state.o_fixed => {
                // In the moving line's frame the held point turns by the
                // opposite angle about the same pin.
                let arm = p.minus(state.o);
                let r = arm.len();
                if state.rotation == ROTATION_FIXED || r <= tol {
                    return if self.handle_met(id, c) {
                        Placed::Redundant
                    } else {
                        Placed::Inconsistent
                    };
                }
                let offset = state.o.minus(a).dot(normal);
                let mut height = target - offset;
                if height.abs() > r + tol && matches!(c, Constraint2D::PointLineDistance { .. }) {
                    height = -target - offset;
                }
                if height.abs() > r + tol {
                    return Placed::Inconsistent;
                }
                // Of the two intersections, retain the closest to the old pose.
                height = height.clamp(-r, r);
                let along = ((r - height.abs()) * (r + height.abs()))
                    .sqrt()
                    .copysign(arm.dot(dir));
                let goal = normal.scale(height).plus(dir.scale(along));
                let turn = arm.cross(goal).atan2(arm.dot(goal));
                self.apply_to_body(
                    b,
                    &Mat2::rotation(if b == i { turn } else { -turn }, state.o),
                );
                self.fix_rotation(b);
                Placed::Solved
            }
            TRANSLATION_LINE if state.d_fixed => {
                let slope = state.d.dot(normal);
                if slope.abs() <= self.tol.angular_tolerance() {
                    return if self.handle_met(id, c) {
                        Placed::Redundant
                    } else {
                        Placed::Undecided
                    };
                }
                // Without a fixed orientation, only two lines acting on the
                // same moving point can be reduced to a pin this way.
                if state.rotation != ROTATION_FIXED && (b != i || p.minus(state.o).len() > tol) {
                    return Placed::Undecided;
                }
                let delta = state.d.scale(travel / slope);
                self.apply_to_body(b, &Mat2::translation(delta));
                let s = self.body_state_mut(b);
                s.translation = TRANSLATION_FIXED;
                s.o = s.o.plus(delta);
                Placed::Solved
            }
            _ => Placed::Undecided,
        }
    }

    fn place_by_pin(&mut self, b: usize, id: usize, c: &Constraint2D) -> Placed {
        let Constraint2D::CoincidentPoints {
            geom,
            local1,
            local2,
        } = c
        else {
            return Placed::Undecided;
        };
        let (Some(i), Some(j)) = (geom.body_a, geom.body_b) else {
            return Placed::Undecided;
        };
        if i == j || (b != i && b != j) {
            return Placed::Undecided;
        }
        let (p, q) = {
            let st = self.state();
            let ctx = st.ctx();
            let first = ctx.pose(i).point(*local1);
            let second = ctx.pose(j).point(*local2);
            if b == i {
                (first, second)
            } else {
                (second, first)
            }
        };
        let state = *self.body_state_mut(b);
        if state.flag != 0 {
            return Placed::Undecided;
        }
        match state.translation {
            TRANSLATION_FREE => {
                self.apply_to_body(b, &Mat2::translation(q.minus(p)));
                let state = self.body_state_mut(b);
                state.o = q;
                state.o_fixed = true;
                state.translation = TRANSLATION_FIXED;
                Placed::Solved
            }
            TRANSLATION_FIXED if state.o_fixed => {
                let u = p.minus(state.o);
                let v = q.minus(state.o);
                let tol = self.tol.linear_tolerance();
                if state.rotation == ROTATION_FIXED || u.len() <= tol || v.len() <= tol {
                    return if self.handle_met(id, c) {
                        Placed::Redundant
                    } else {
                        Placed::Inconsistent
                    };
                }
                if (u.len() - v.len()).abs() > tol {
                    return Placed::Inconsistent;
                }
                let angle = u.cross(v).atan2(u.dot(v));
                self.apply_to_body(b, &Mat2::rotation(angle, state.o));
                self.fix_rotation(b);
                Placed::Solved
            }
            _ => Placed::Undecided,
        }
    }

    /// The angle form of the one-body solver for body `b` and angle `c` (handle `id`).
    fn place_by_angle(&mut self, b: usize, id: usize, c: &Constraint2D) -> Placed {
        let Constraint2D::Angle {
            geom,
            dir1,
            dir2,
            ty,
            value,
            ..
        } = c
        else {
            return Placed::Undecided;
        };
        let (Some(a1), Some(a2)) = (geom.body_a, geom.body_b) else {
            return Placed::Undecided;
        };
        let state = *self.body_state_mut(b);
        if state.flag != 0 {
            return Placed::Undecided;
        }
        match state.rotation {
            ROTATION_FIXED => {
                if self.handle_met(id, c) {
                    Placed::Redundant
                } else {
                    Placed::Inconsistent
                }
            }
            ROTATION_FREE => {
                let lin = self.tol.linear_tolerance();
                let ang = self.tol.angular_tolerance();
                let (w1, w2) = {
                    let st = self.state();
                    let ctx = st.ctx();
                    (ctx.pose(a1).dir(*dir1), ctx.pose(a2).dir(*dir2))
                };
                // The body carrying the first direction turns it; the angle reads the
                // other way round then.
                let reversed = a1 != b;
                let (v1, v2) = if reversed { (w1, w2) } else { (w2, w1) };
                let kind = i32::from(ty.code());
                let mut a = *value;
                if !reversed && !multiple_of_pi(a, ang) && kind != 3 {
                    a = -a;
                }
                let t = self.body_matrix(b);
                let centre = if state.o_fixed {
                    state.o
                } else {
                    t.point(state.o)
                };
                match angle_rotation(centre, v1, v2, a, kind != 3, kind, reversed, lin, ang) {
                    AngleRotation::Solved(m) => {
                        self.apply_to_body(b, &m);
                        self.fix_rotation(b);
                        Placed::Solved
                    }
                    AngleRotation::Redundant => Placed::Redundant,
                    AngleRotation::Inconsistent => {
                        self.fix_rotation(b);
                        Placed::Inconsistent
                    }
                }
            }
            _ => Placed::Undecided,
        }
    }

    /// Fixes body `b`'s rotation in its state, keeping the line direction in world
    /// coordinates.
    fn fix_rotation(&mut self, b: usize) {
        let t = self.body_matrix(b);
        let s = self.body_state_mut(b);
        s.rotation = ROTATION_FIXED;
        if s.flag == 3 {
            s.flag = 0;
        }
        if !s.d_fixed {
            s.d = super::plane_math::normal(t.vector(s.d));
        }
        s.d_fixed = true;
        s.d = super::plane_math::normal(s.d);
    }

    /// The second quick solve over the bodies `movable` may move (all when `None`):
    /// [`ConstraintStatus::Solved`] when it met every constraint, otherwise
    /// [`ConstraintStatus::Failed`] (no verdict).
    pub(super) fn quick_solve_two(&mut self, movable: Option<&[usize]>) -> ConstraintStatus {
        let ids: Vec<usize> = self
            .constraints
            .iter()
            .filter(|(h, _)| h.active)
            .map(|(h, _)| h.id)
            .collect();
        // Any constraint held in the exact directed mode: no verdict.
        if ids.iter().any(|&id| {
            matches!(
                self.constraint(id),
                Some(Constraint2D::Angle {
                    mode: AngleMode::Exact,
                    ..
                })
            )
        }) {
            return ConstraintStatus::Failed;
        }
        // The bodies that may move and carry an unmet constraint, in descending order.
        let mut unsatisfied: Vec<usize> = Vec::new();
        for &id in &ids {
            let Some(c) = self.constraint(id).cloned() else {
                continue;
            };
            if self.handle_met(id, &c) {
                continue;
            }
            for b in [c.geom().body_a, c.geom().body_b].into_iter().flatten() {
                if !self.held_for_placement(b, movable) && !unsatisfied.contains(&b) {
                    unsatisfied.push(b);
                }
            }
        }
        unsatisfied.sort_unstable_by(|x, y| y.cmp(x));
        let candidates: Vec<usize> = unsatisfied
            .iter()
            .copied()
            .filter(|&b| {
                let near = self.unmet_neighbours(b);
                unsatisfied.iter().all(|&o| o == b || near.contains(&o))
            })
            .collect();
        let mut status = if unsatisfied.is_empty() {
            ConstraintStatus::Solved
        } else {
            ConstraintStatus::Inconsistent
        };
        for &b in &candidates {
            let list = self.placement_list(b);
            let saved = self.poses();
            let r = self.place_one_body(b, &list, self.solve_mode, false);
            if r == ConstraintStatus::Solved {
                for &id in &list {
                    self.align_line_stick(id);
                }
            }
            status = if r == ConstraintStatus::Solved && self.everything_met() {
                ConstraintStatus::Solved
            } else {
                ConstraintStatus::Inconsistent
            };
            if status == ConstraintStatus::Solved {
                break;
            }
            self.restore_poses(&saved);
        }
        if status == ConstraintStatus::Solved && self.everything_met() {
            ConstraintStatus::Solved
        } else {
            ConstraintStatus::Failed
        }
    }

    /// Whether every active constraint is met, with the pieces of compounds and the
    /// children of groups.
    fn everything_met(&self) -> bool {
        self.active_solve_list()
            .iter()
            .all(|(_, c)| self.constraint_met(c))
            && self.all_constraints_met()
    }

    /// The bodies joined to body `b` by an active constraint that is not met.
    fn unmet_neighbours(&self, b: usize) -> Vec<usize> {
        let mut out = Vec::new();
        for (h, c) in &self.constraints {
            if !h.active || self.handle_met(h.id, c) {
                continue;
            }
            let bs = [c.geom().body_a, c.geom().body_b];
            if !bs.contains(&Some(b)) {
                continue;
            }
            for o in bs.into_iter().flatten() {
                if o != b && !out.contains(&o) {
                    out.push(o);
                }
            }
        }
        out
    }

    /// The constraints the one-body solver places body `b` from: the active system
    /// constraints on its edges, in ascending precedence (edge order, then attach order,
    /// on a tie); none when every one of them is already decided.
    fn placement_list(&self, b: usize) -> Vec<usize> {
        let links = self.links();
        let mut out: Vec<(u8, usize)> = Vec::new();
        for (_, on_edge) in links.edges(b) {
            for &k in on_edge {
                let l = &links.all[k];
                let (false, Some(o)) = (l.piece, l.owner) else {
                    continue;
                };
                if !self.link_active(l) || out.iter().any(|&(_, x)| x == o) {
                    continue;
                }
                let at = out.partition_point(|&(p, _)| p <= l.prec);
                out.insert(at, (l.prec, o));
            }
        }
        let undecided = out.iter().any(|&(_, id)| {
            !matches!(
                self.handle(id).map(|h| h.status),
                Some(
                    ConstraintStatus::Solved
                        | ConstraintStatus::Redundant
                        | ConstraintStatus::Inconsistent
                )
            )
        });
        if undecided {
            out.into_iter().map(|(_, id)| id).collect()
        } else {
            Vec::new()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::constraints::{BodyPair, Local};
    use crate::rigid::RigidBody;
    #[test]
    fn changed_symmetry_offset_moves_only_the_later_point() {
        let mut s = ConstraintSystem::new();
        for id in 0..3 {
            let mut body = RigidBody::new(id, 0., 0., 0.);
            body.set_grounded(id == 2);
            s.add_body(body);
        }
        let h = s
            .add_constraint(Constraint2D::MirroredPoints {
                geom: BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                },
                local1: Local::pt(1., 0.5),
                local2: Local::pt(-1., 0.),
                line1: Local::pt(0., 0.),
                line2: Local::pt(0., 1.),
                line1_body: 2,
                line2_body: 2,
                value: 0.,
            })
            .unwrap();
        s.set_value(h.id, 0.5).unwrap();
        assert_eq!(s.solve().unwrap().iterations, 0);
        for (id, x) in [(0, 0.), (1, -0.5)] {
            let body = s.body(id).unwrap();
            assert_eq!((body.x, body.y, body.angle), (x, 0., 0.));
        }
        assert!(s.everything_met());
    }

    #[test]
    fn unsigned_distance_preserves_side_for_a_moving_line_or_point() {
        for moving in [0, 1] {
            for side in [-1., 1.] {
                let mut s = ConstraintSystem::new();
                for i in [0, 1] {
                    let mut body = RigidBody::new(i, 0., if i == 0 { side } else { 0. }, 0.);
                    body.set_grounded(i != moving);
                    s.add_body(body);
                }
                s.add_constraint(Constraint2D::PointLineDistance {
                    geom: BodyPair {
                        body_a: Some(0),
                        body_b: Some(1),
                    },
                    point: Local::pt(0., 0.),
                    point_body: 0,
                    line1: Local::pt(0., 0.),
                    line1_body: 1,
                    line2: Local::pt(1., 0.),
                    line2_body: 1,
                    value: -3.,
                })
                .unwrap();
                assert_eq!(s.solve().unwrap().iterations, 0);
                assert_eq!(s.body(0).unwrap().y - s.body(1).unwrap().y, 3. * side);
            }
        }
    }

    #[test]
    fn intersect_a_line_and_a_signed_offset() {
        let mut s = ConstraintSystem::new();
        let mut fixed = RigidBody::new(0, 0., 0., 0.);
        fixed.set_grounded(true);
        s.add_body(fixed);
        s.add_body(RigidBody::new(1, 3., 4., 0.));
        let geom = BodyPair {
            body_a: Some(1),
            body_b: Some(0),
        };
        let point = Local::pt(1., 2.);
        s.add_constraint(Constraint2D::PointOnLine {
            geom,
            point,
            line1: Local::pt(2., 1.),
            line2: Local::pt(2., 2.),
        })
        .unwrap();
        s.add_constraint(Constraint2D::SignedPointLineDistance {
            geom,
            point,
            line1: Local::pt(0., 1.),
            line2: Local::pt(1., 1.),
            value: -3.,
        })
        .unwrap();
        assert_eq!(s.solve().unwrap().iterations, 0);
        let body = s.body(1).unwrap();
        assert_eq!((body.x, body.y), (1., -4.));
        assert!(s.everything_met());
    }

    #[test]
    fn a_pinned_point_or_line_turns_to_the_nearer_offset_intersection() {
        for moving in [0, 1] {
            for side in [-1., 1.] {
                let mut s = ConstraintSystem::new();
                for i in [0, 1] {
                    let mut body = RigidBody::new(i, 3., 4., 0.);
                    body.set_grounded(i != moving);
                    s.add_body(body);
                }
                let geom = BodyPair {
                    body_a: Some(0),
                    body_b: Some(1),
                };
                let o = Local::pt(0., 0.);
                s.add_constraint(Constraint2D::CoincidentPoints {
                    geom,
                    local1: o,
                    local2: o,
                })
                .unwrap();
                s.add_constraint(Constraint2D::SignedPointLineDistance {
                    geom,
                    point: Local::pt(2. * side, 0.),
                    line1: o,
                    line2: Local::pt(1., 0.),
                    value: 1.,
                })
                .unwrap();
                assert_eq!(s.solve().unwrap().iterations, 0);
                let angle = side * std::f64::consts::FRAC_PI_6 * if moving == 0 { 1. } else { -1. };
                assert!((s.body(moving).unwrap().angle - angle).abs() < 1e-10);
                assert!(s.everything_met());
            }
        }
    }

    #[test]
    fn two_pins_turn_about_the_first_without_numeric_iterations() {
        for reversed in [false, true] {
            let mut s = ConstraintSystem::new();
            let mut fixed = RigidBody::new(0, 3., 4., 0.);
            fixed.set_grounded(true);
            s.add_body(fixed);
            s.add_body(RigidBody::new(1, 0., 0., 0.));
            for x in [0., 2.] {
                let (a, b) = (Local::pt(0., x), Local::pt(1. + x, 0.));
                let (i, j, local1, local2) = if reversed { (1, 0, b, a) } else { (0, 1, a, b) };
                s.add_constraint(Constraint2D::CoincidentPoints {
                    geom: BodyPair {
                        body_a: Some(i),
                        body_b: Some(j),
                    },
                    local1,
                    local2,
                })
                .unwrap();
            }
            let result = s.solve().unwrap();
            assert_eq!(result.iterations, 0);
            let b = s.body(1).unwrap();
            assert!((b.x - 3.).abs() < 1e-10 && (b.y - 3.).abs() < 1e-10);
            assert!(s.everything_met());
        }
    }
}
