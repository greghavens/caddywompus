//! Group constraints: constraints over a set of points that the system expands into a
//! helper body and plain child constraints of its own.
//!
//! A circular point pattern keeps its member points on equally turned copies of the first
//! member about a centre point. At the start of a solve, before any constraint is prepared,
//! every group that needs it is (re)built: its old children and helper are dropped, a new
//! helper body is placed at the centre, one coincidence ties each member to its slot on the
//! helper (slot `k` is the first member turned about the centre by
//! `(order[k] − order[first]) · angle`), and one coincidence ties the centre to the
//! helper. The children join the solve after every constraint that existed when they
//! were made.
//!
//! A pattern is built once and kept; under [`solve_mode::RADII_AS_FIXED`] a pattern that
//! allows scaling is rebuilt when its helper's scaling must change or when a fixed member
//! now sits at another radius from a fixed centre.
//!
//! [`solve_mode::RADII_AS_FIXED`]: super::solve_mode::RADII_AS_FIXED

use super::ConstraintSystem;
use super::compound::HELPER_BASE;
use crate::constraints::{BodyPair, Constraint2D, Ctx, DimVar, DistanceMode, Local};
use crate::geom::V2;

/// The owner ids of group helpers start here (above nested compound ids).
pub(super) const GROUP_BASE: usize = usize::MAX / 8;

/// A circular pattern of points.
#[derive(Clone, Debug)]
pub(super) struct CircularPattern {
    /// The member points, each on its body.
    pub members: Vec<(usize, Local)>,
    /// The centre point and its body.
    pub centre: (usize, Local),
    /// The angle between neighbouring slots.
    pub angle: f64,
    /// The slot number of each member.
    pub order: Vec<u32>,
    /// Whether the pattern may scale (its radius left to the solve).
    pub allow_scale: bool,
    /// Whether a member on the centre's body sits on the centre.
    pub member_at_centre: bool,
    /// Whether it was ever built.
    pub built: bool,
    /// The member the slots are measured from.
    pub first: usize,
    /// The radius the helper was built at when it may not scale, else −1.
    pub radius: f64,
    /// The helper key, while built.
    pub helper: Option<usize>,
    /// The children with their attach order.
    pub children: Vec<(u64, Constraint2D)>,
    /// The dimension variable driving the turn between neighbouring slots, if any.
    pub var: Option<DimVar>,
}

impl ConstraintSystem {
    /// Adds a circular pattern of `members` about `centre` on `centre_body`: `count`
    /// copies (`count` = number of members), neighbours `angle` apart, member `k` in slot
    /// `order[k]` (slot `k` when `order` is `None`). With `allow_scale` the pattern
    /// radius is left to the solve.
    ///
    /// Returns the group id, or `None` (nothing added) for fewer than two members or an
    /// angle within the linear tolerance of zero.
    ///
    /// A member on the centre's body sitting on the centre makes the pattern collapse
    /// (see [`Self::build_centre_pattern`]).
    ///
    /// Not modelled yet: a pattern driven by a dimension variable, and a helper that
    /// scales (it stays rigid).
    pub fn add_circular_point_pattern(
        &mut self,
        members: &[(usize, Local)],
        centre_body: usize,
        centre: Local,
        angle: f64,
        order: Option<&[u32]>,
        allow_scale: bool,
    ) -> Option<usize> {
        let count = members.len();
        let lin = self.tol.linear_tolerance();
        if count < 2 || (angle - 0.0).abs() < lin {
            return None;
        }
        let n = self.bodies.len();
        if centre_body >= n || members.iter().any(|&(b, _)| b >= n) {
            return None;
        }
        let order: Vec<u32> = match order {
            Some(o) if o.len() == count => o.to_vec(),
            Some(_) => return None,
            None => (0..count as u32).collect(),
        };
        let c = self.world_point(centre_body, centre);
        let member_at_centre = members
            .iter()
            .any(|&(b, l)| b == centre_body && self.world_point(b, l).minus(c).len() < lin);
        self.patterns.push(CircularPattern {
            members: members.to_vec(),
            centre: (centre_body, centre),
            angle,
            order,
            allow_scale,
            member_at_centre,
            built: false,
            first: 0,
            radius: -1.0,
            helper: None,
            children: Vec::new(),
            var: None,
        });
        let gi = self.patterns.len() - 1;
        if member_at_centre {
            self.build_centre_pattern(gi);
        }
        Some(gi)
    }

    /// The build of a pattern with a member on the centre, made once when it is added
    /// and never rebuilt: every member on another body than the centre's keeps its
    /// point at the centre's position coincident with the centre; the pattern may no
    /// longer scale.
    ///
    /// Not modelled: when two or more such member bodies are free, the product also joins
    /// them into one rigid set.
    fn build_centre_pattern(&mut self, gi: usize) {
        let g = self.patterns[gi].clone();
        let (cb, cl) = g.centre;
        let c = self.world_point(cb, cl);
        let mut children = Vec::new();
        for &(mb, _) in &g.members {
            if mb == cb {
                continue;
            }
            let at = self.state().ctx().pose(mb).inverse_point(c);
            self.next_seq += 1;
            children.push((
                self.next_seq,
                Constraint2D::CoincidentPoints {
                    geom: BodyPair {
                        body_a: Some(cb),
                        body_b: Some(mb),
                    },
                    local1: cl,
                    local2: Local::pt(at.x, at.y),
                },
            ));
        }
        let gm = &mut self.patterns[gi];
        gm.children = children;
        gm.allow_scale = false;
        gm.built = true;
    }

    /// Adds a circular pattern as [`Self::add_circular_point_pattern`] does, with the
    /// turn between neighbouring slots driven by dimension variable `var` (`angle` is
    /// still checked, then unused).
    ///
    /// Returns the group id, or `None` as [`Self::add_circular_point_pattern`] does or
    /// for an unknown variable.
    #[allow(clippy::too_many_arguments)]
    pub fn add_driven_circular_point_pattern(
        &mut self,
        members: &[(usize, Local)],
        centre_body: usize,
        centre: Local,
        angle: f64,
        order: Option<&[u32]>,
        allow_scale: bool,
        var: DimVar,
    ) -> Option<usize> {
        let (eqs, v) = match var {
            DimVar::Host(v) => (&self.equations, v),
            DimVar::Own(v) => (&self.own_equations, v),
        };
        if v >= eqs.variable_count() {
            return None;
        }
        let gi = self.add_circular_point_pattern(
            members,
            centre_body,
            centre,
            angle,
            order,
            allow_scale,
        )?;
        self.patterns[gi].var = Some(var);
        Some(gi)
    }

    /// Whether a body counts as fixed for a pattern: grounded or driven from outside.
    fn fixed_body(&self, b: usize) -> bool {
        self.bodies[b].grounded || self.bodies[b].externally_driven
    }

    /// Whether a pattern may scale: allowed, and the centre is not on the first member's
    /// body.
    fn scale_allowed(g: &CircularPattern) -> bool {
        g.allow_scale && g.centre.0 != g.members[0].0
    }

    /// Whether the radius of pattern `g` is pinned: it may not scale; or the centre and a
    /// member are both fixed; or a member is tied to the centre by an active zero
    /// point-point distance (no dimension variable, not at-most or at-least) between the
    /// two bodies.
    fn radius_pinned(&self, g: &CircularPattern) -> bool {
        if !Self::scale_allowed(g) {
            return true;
        }
        let lin = self.tol.linear_tolerance();
        let (cb, cl) = g.centre;
        if self.fixed_body(cb) && g.members.iter().any(|&(b, _)| self.fixed_body(b)) {
            return true;
        }
        let c = self.world_point(cb, cl);
        let same = |p: V2<f64>, q: V2<f64>| {
            let d = p.minus(q);
            d.y * d.y + d.x * d.x <= lin * lin
        };
        for &(mb, ml) in &g.members {
            let p = self.world_point(mb, ml);
            for (h, k) in &self.constraints {
                if !h.active {
                    continue;
                }
                let (geom, l1, l2) = match k {
                    Constraint2D::PointPointDistance {
                        geom,
                        local1,
                        local2,
                        value,
                        signed: false,
                        ..
                    } if (value - 0.0).abs() < lin
                        && !self.dim_vars.contains_key(&h.id)
                        && self
                            .modes
                            .get(&h.id)
                            .is_none_or(|(m, _)| *m == DistanceMode::Equal) =>
                    {
                        (geom, local1, local2)
                    }
                    Constraint2D::CoincidentPoints {
                        geom,
                        local1,
                        local2,
                    } => (geom, local1, local2),
                    _ => continue,
                };
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    continue;
                };
                if !((a == cb && b == mb) || (a == mb && b == cb)) {
                    continue;
                }
                let (q1, q2) = (self.world_point(a, *l1), self.world_point(b, *l2));
                if (same(q1, c) && same(q2, p)) || (same(q2, c) && same(q1, p)) {
                    return true;
                }
            }
        }
        false
    }

    /// Whether pattern `gi` must be (re)built now; may update its first member and its
    /// helper's scaling on the way.
    fn pattern_needs_build(&mut self, gi: usize) -> bool {
        let g = self.patterns[gi].clone();
        if !g.built {
            return true;
        }
        if g.var.is_some() {
            return false;
        }
        let pinned = self.radius_pinned(&g);
        let helper = g
            .helper
            .and_then(|k| self.helpers.iter().position(|h| h.key == k));
        let radii_fixed = self.solve_mode & super::solve_mode::RADII_AS_FIXED != 0;
        if !radii_fixed || !Self::scale_allowed(&g) {
            if let Some(i) = helper
                && self.helpers[i].body.scalable == pinned
            {
                self.helpers[i].body.scalable = !pinned;
            }
            return false;
        }
        if let Some(i) = helper
            && self.helpers[i].body.scalable == pinned
        {
            return true;
        }
        let first_fixed = g.members.iter().position(|&(b, _)| self.fixed_body(b));
        if let Some(f) = first_fixed
            && self.fixed_body(g.centre.0)
        {
            let lin = self.tol.linear_tolerance();
            let c = self.world_point(g.centre.0, g.centre.1);
            let p = self.world_point(g.members[f].0, g.members[f].1);
            if lin <= (g.radius - p.minus(c).len()).abs() {
                self.patterns[gi].first = f;
                return true;
            }
        }
        false
    }

    /// Builds every group that needs it, before the constraints are prepared.
    pub(super) fn build_groups(&mut self) {
        for gi in 0..self.patterns.len() {
            if self.patterns[gi].member_at_centre || !self.pattern_needs_build(gi) {
                continue;
            }
            if self.patterns[gi].var.is_some() {
                self.build_driven_pattern(gi);
            } else {
                self.build_pattern(gi);
            }
        }
    }

    /// (Re)builds driven pattern `gi`: a helper at the centre carrying a circle through
    /// the first member, each member at its slot of that circle (turned by
    /// `(order[k] − order[first])·v` from the helper's x axis, the slot difference taken
    /// as an unsigned 32-bit number), the centre coincident with the helper's centre.
    ///
    /// Not modelled: a radius left to the solve when the pattern may scale (the circle
    /// keeps the radius it was built with).
    fn build_driven_pattern(&mut self, gi: usize) {
        let owner = GROUP_BASE + gi;
        self.helpers.retain(|h| h.owner != owner);
        let g = self.patterns[gi].clone();
        let Some(var) = g.var else {
            return;
        };
        let c = self.world_point(g.centre.0, g.centre.1);
        let (fb, fl) = g.members[g.first];
        let p = self.world_point(fb, fl);
        let d = {
            let e = c.minus(p);
            (e.y * e.y + e.x * e.x).sqrt()
        };
        let key = self.new_helper_at(owner, false, c);
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.group = true;
        }
        let hb = HELPER_BASE + key;
        let k0 = g.order[g.first];
        let mut children = Vec::new();
        for (&(mb, ml), &k) in g.members.iter().zip(&g.order) {
            self.next_seq += 1;
            children.push((
                self.next_seq,
                Constraint2D::PatternSlot {
                    geom: BodyPair {
                        body_a: Some(mb),
                        body_b: Some(hb),
                    },
                    point: ml,
                    centre: Local::pt(0.0, 0.0),
                    k: f64::from(k.wrapping_sub(k0)),
                    radius: d,
                    var,
                },
            ));
        }
        self.next_seq += 1;
        children.push((
            self.next_seq,
            Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(g.centre.0),
                    body_b: Some(hb),
                },
                local1: g.centre.1,
                local2: Local::pt(0.0, 0.0),
            },
        ));
        let gm = &mut self.patterns[gi];
        gm.built = true;
        gm.radius = d;
        gm.helper = Some(key);
        gm.children = children;
    }

    /// The dimension variables of the driven patterns.
    pub(super) fn pattern_vars(&self) -> Vec<DimVar> {
        self.patterns.iter().filter_map(|g| g.var).collect()
    }

    /// (Re)builds pattern `gi`: a helper at the centre, each member coincident with its
    /// slot on the helper, the centre coincident with the helper's centre.
    fn build_pattern(&mut self, gi: usize) {
        let owner = GROUP_BASE + gi;
        self.helpers.retain(|h| h.owner != owner);
        let g = self.patterns[gi].clone();
        let c = self.world_point(g.centre.0, g.centre.1);
        let (fb, fl) = g.members[g.first];
        let p = self.world_point(fb, fl);
        let u = p.minus(c);
        let l = (u.y * u.y + u.x * u.x).sqrt();
        let inv = if l != 0.0 { 1.0 / l } else { 0.0 };
        let u = V2::new(u.x * inv, u.y * inv);
        let d = {
            let e = p.minus(c);
            (e.y * e.y + e.x * e.x).sqrt()
        };
        let k0 = f64::from(g.order[g.first]);
        let slots: Vec<V2<f64>> = g
            .order
            .iter()
            .map(|&k| {
                let a = (f64::from(k) - k0) * g.angle;
                let (s, co) = a.sin_cos();
                let r = V2::new(co * u.x - s * u.y, co * u.y + s * u.x);
                V2::new(r.x * d + c.x, r.y * d + c.y)
            })
            .collect();
        let key = self.new_helper_at(owner, false, c);
        let pinned = self.radius_pinned(&g);
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.group = true;
            h.body.scalable = !pinned;
        }
        let radius = if pinned { d } else { -1.0 };
        let on_helper = |w: V2<f64>| Local::pt(w.x - c.x, w.y - c.y);
        let hb = HELPER_BASE + key;
        let mut children = Vec::new();
        for (&(mb, ml), &slot) in g.members.iter().zip(&slots) {
            // A zero point-point distance: built as the coincidence of the two points.
            self.next_seq += 1;
            children.push((
                self.next_seq,
                Constraint2D::CoincidentPoints {
                    geom: BodyPair {
                        body_a: Some(mb),
                        body_b: Some(hb),
                    },
                    local1: ml,
                    local2: on_helper(slot),
                },
            ));
        }
        self.next_seq += 1;
        children.push((
            self.next_seq,
            Constraint2D::CoincidentPoints {
                geom: BodyPair {
                    body_a: Some(g.centre.0),
                    body_b: Some(hb),
                },
                local1: g.centre.1,
                local2: on_helper(c),
            },
        ));
        let gm = &mut self.patterns[gi];
        gm.built = true;
        gm.radius = radius;
        gm.helper = Some(key);
        gm.children = children;
    }

    /// The children of every built group, helper references resolved, with their attach
    /// order.
    pub(super) fn group_children(&self) -> Vec<(u64, Constraint2D)> {
        self.patterns
            .iter()
            .flat_map(|g| g.children.iter())
            .filter_map(|(s, c)| self.resolved(c).map(|c| (*s, c)))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigid::RigidBody;

    fn world(s: &ConstraintSystem, b: usize) -> (f64, f64) {
        let p = s.body(b).unwrap();
        (p.x, p.y)
    }

    /// A grounded centre at the origin and three free point bodies near 120° apart.
    fn three_points() -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        let mut c = RigidBody::new(0, 0.0, 0.0, 0.0);
        c.set_grounded(true);
        s.add_body(c);
        s.add_body(RigidBody::new(1, 2.0, 0.0, 0.0));
        s.add_body(RigidBody::new(2, -1.2, 1.5, 0.0));
        s.add_body(RigidBody::new(3, -0.8, -1.9, 0.0));
        s
    }

    fn members() -> Vec<(usize, Local)> {
        (1..=3).map(|b| (b, Local::pt(0.0, 0.0))).collect()
    }

    #[test]
    fn the_members_land_on_turned_copies_of_the_first() {
        let mut s = three_points();
        let third = 2.0 * std::f64::consts::PI / 3.0;
        let g =
            s.add_circular_point_pattern(&members(), 0, Local::pt(0.0, 0.0), third, None, false);
        assert_eq!(g, Some(0));
        s.solve().unwrap();
        let p1 = world(&s, 1);
        let r = p1.0.hypot(p1.1);
        assert!(
            (r - 2.0).abs() < 1e-6,
            "radius kept at the first member's: {r}"
        );
        for (b, k) in [(2, 1.0), (3, 2.0)] {
            let a = k * third + p1.1.atan2(p1.0);
            let (x, y) = world(&s, b);
            assert!((x - r * a.cos()).abs() < 1e-6 && (y - r * a.sin()).abs() < 1e-6);
        }
    }

    #[test]
    fn the_order_picks_each_members_slot() {
        let mut s = three_points();
        let third = 2.0 * std::f64::consts::PI / 3.0;
        // Member 2 takes slot 2 and member 3 slot 1.
        s.add_circular_point_pattern(
            &members(),
            0,
            Local::pt(0.0, 0.0),
            third,
            Some(&[0, 2, 1]),
            false,
        );
        s.solve().unwrap();
        let (x, y) = world(&s, 3);
        let p1 = world(&s, 1);
        let a = third + p1.1.atan2(p1.0);
        assert!((x - 2.0 * a.cos()).abs() < 1e-6 && (y - 2.0 * a.sin()).abs() < 1e-6);
    }

    #[test]
    fn a_pattern_needs_two_members_and_a_turn() {
        let mut s = three_points();
        let one = [(1, Local::pt(0.0, 0.0))];
        assert_eq!(
            s.add_circular_point_pattern(&one, 0, Local::pt(0.0, 0.0), 1.0, None, false),
            None
        );
        assert_eq!(
            s.add_circular_point_pattern(&members(), 0, Local::pt(0.0, 0.0), 1e-9, None, false),
            None
        );
    }

    #[test]
    fn a_member_tied_to_the_centre_pins_the_radius() {
        let mut s = three_points();
        s.add_body(RigidBody::new(4, 0.0, 0.0, 0.0));
        let mut ms = members();
        ms.push((4, Local::pt(0.0, 0.0)));
        // The centre is not on the first member's body, so the pattern may scale.
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(2.0, 0.0),
            local2: Local::pt(0.0, 0.0),
        })
        .unwrap();
        let g = CircularPattern {
            members: ms,
            centre: (0, Local::pt(2.0, 0.0)),
            angle: 1.0,
            order: vec![0, 1, 2, 3],
            allow_scale: true,
            member_at_centre: false,
            built: false,
            first: 0,
            radius: -1.0,
            helper: None,
            children: Vec::new(),
            var: None,
        };
        assert!(s.radius_pinned(&g));
        let free = CircularPattern {
            centre: (0, Local::pt(5.0, 5.0)),
            ..g
        };
        assert!(!s.radius_pinned(&free));
    }

    #[test]
    fn a_member_on_the_centre_ties_the_other_members_to_the_centre() {
        let mut s = three_points();
        // Member 1 is on the centre's body, at the centre.
        let mut ms = members();
        ms[0] = (0, Local::pt(0.0, 0.0));
        s.add_circular_point_pattern(&ms, 0, Local::pt(0.0, 0.0), 1.0, None, true)
            .unwrap();
        let g = &s.patterns[0];
        assert!(g.built && !g.allow_scale && g.helper.is_none());
        assert_eq!(g.children.len(), 2);
        // Each other member body keeps its point under the centre on the centre.
        s.solve().unwrap();
        assert_eq!(world(&s, 2), (-1.2, 1.5));
        assert_eq!(world(&s, 3), (-0.8, -1.9));
    }

    #[test]
    fn a_driven_pattern_turns_its_slots_by_the_variable() {
        let mut s = three_points();
        let (v, _) = s.equations_mut().create_variable("a", 1.0);
        s.equations_mut().add_equation("a = 1.5").unwrap();
        let g = s.add_driven_circular_point_pattern(
            &members(),
            0,
            Local::pt(0.0, 0.0),
            1.0,
            None,
            false,
            DimVar::Host(v),
        );
        assert_eq!(g, Some(0));
        s.solve().unwrap();
        let p1 = world(&s, 1);
        let r = p1.0.hypot(p1.1);
        assert!((r - 2.0).abs() < 1e-6);
        for (b, k) in [(2, 1.0), (3, 2.0)] {
            let a = k * 1.5 + p1.1.atan2(p1.0);
            let (x, y) = world(&s, b);
            assert!((x - r * a.cos()).abs() < 1e-6 && (y - r * a.sin()).abs() < 1e-6);
        }
    }

    #[test]
    fn a_driven_pattern_needs_a_known_variable() {
        let mut s = three_points();
        let g = s.add_driven_circular_point_pattern(
            &members(),
            0,
            Local::pt(0.0, 0.0),
            1.0,
            None,
            false,
            DimVar::Host(3),
        );
        assert_eq!(g, None);
    }
}
