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

/// A rectangular pattern of points.
#[derive(Clone, Debug)]
pub(super) struct RectPattern {
    /// The member points, each on its body.
    pub members: Vec<(usize, Local)>,
    /// The first direction and its body.
    pub dir1: (usize, Local),
    /// The second direction and its body.
    pub dir2: (usize, Local),
    /// The spacing along each direction.
    pub spacing: [f64; 2],
    /// The grid cell of each member (index along the first, then the second direction).
    pub cells: Vec<(i32, i32)>,
    /// Whether the pattern may scale.
    pub allow_scale: bool,
    /// The variables driving the spacings, if any.
    pub vars: [Option<DimVar>; 2],
    /// Whether it was ever built.
    pub built: bool,
    /// Solver spacing columns of the two-axis pattern.
    steps: Option<[usize; 2]>,
    /// The signed angle between the directions at the last rigid build.
    pub angle: f64,
    /// The helper key, while built.
    pub helper: Option<usize>,
    /// The children with their attach order.
    pub children: Vec<(u64, Constraint2D)>,
}

/// A group in creation order.
#[derive(Clone, Copy, Debug)]
pub(super) enum GroupRef {
    Circular(usize),
    Rect(usize),
}

/// The signed angle from `a` to `b` in `[0, 2π)` (zero when either is within the linear
/// tolerance of zero length).
fn angle_to(a: V2<f64>, b: V2<f64>, lin: f64) -> f64 {
    let (la, lb) = (a.len(), b.len());
    if la <= lin || lb <= lin {
        return 0.0;
    }
    let c = a.dot(b) / (lb * la);
    let ang = if c > 1.0 {
        0.0
    } else if c < -1.0 {
        std::f64::consts::PI
    } else {
        c.acos()
    };
    if a.cross(b) < 0.0 {
        2.0 * std::f64::consts::PI - ang
    } else {
        ang
    }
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
    /// For a variable angle see [`Self::add_driven_circular_point_pattern`].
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
        self.group_order.push(GroupRef::Circular(gi));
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
    /// Free members share the pivot and retain their relative orientation.
    /// A second shared point leaves one common rotation.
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
        let mut seen = std::collections::BTreeSet::new();
        let free = g
            .members
            .iter()
            .map(|&(b, _)| b)
            .filter(|&b| b != cb && !self.fixed_body(b) && seen.insert(b))
            .collect::<Vec<_>>();
        let st = self.state();
        let second = |b| {
            let q = st.ctx().pose(b).inverse_point(c.plus(V2::new(1., 0.)));
            Local::pt(q.x, q.y)
        };
        if let Some((&first, others)) = free.split_first() {
            for &other in others {
                self.next_seq += 1;
                children.push((
                    self.next_seq,
                    Constraint2D::CoincidentPoints {
                        geom: BodyPair {
                            body_a: Some(first),
                            body_b: Some(other),
                        },
                        local1: second(first),
                        local2: second(other),
                    },
                ));
            }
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

    /// A fixed centre and member determine the radius before the first
    /// solve. Keep the slot origin unchanged for driven angular offsets.
    fn radius_member(&self, g: &CircularPattern) -> usize {
        if Self::scale_allowed(g)
            && self.fixed_body(g.centre.0)
            && let Some(k) = g.members.iter().position(|&(b, _)| self.fixed_body(b))
        {
            return k;
        }
        g.first
    }

    /// Whether pattern `gi` needs a fresh helper or slot radius.
    fn pattern_needs_build(&mut self, gi: usize) -> bool {
        let g = self.patterns[gi].clone();
        if !g.built {
            return true;
        }
        let pinned = self.radius_pinned(&g);
        let helper = g
            .helper
            .and_then(|k| self.helpers.iter().position(|h| h.key == k));
        let radii_fixed = self.solve_mode & super::solve_mode::RADII_AS_FIXED != 0;
        // Rebuild the slots at the current radius when switching to a rigid helper.
        if helper.is_some_and(|i| self.helpers[i].body.scalable == pinned) {
            return true;
        }
        if !radii_fixed || !Self::scale_allowed(&g) {
            return false;
        }
        let f = self.radius_member(&g);
        if self.fixed_body(g.members[f].0) && self.fixed_body(g.centre.0) {
            let c = self.world_point(g.centre.0, g.centre.1);
            let (body, local) = g.members[f];
            let p = self.world_point(body, local);
            return (g.radius - p.minus(c).len()).abs() >= self.tol.linear_tolerance();
        }
        false
    }

    /// Builds every group that needs it, before the constraints are prepared.
    pub(super) fn build_groups(&mut self) {
        for k in 0..self.group_order.len() {
            let gi = match self.group_order[k] {
                GroupRef::Circular(gi) => gi,
                GroupRef::Rect(ri) => {
                    self.build_rect_if_needed(ri);
                    continue;
                }
            };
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
    fn build_driven_pattern(&mut self, gi: usize) {
        let owner = GROUP_BASE + gi;
        self.helpers.retain(|h| h.owner != owner);
        let g = self.patterns[gi].clone();
        let Some(var) = g.var else {
            return;
        };
        let c = self.world_point(g.centre.0, g.centre.1);
        let (fb, fl) = g.members[self.radius_member(&g)];
        let p = self.world_point(fb, fl);
        let d = {
            let e = c.minus(p);
            (e.y * e.y + e.x * e.x).sqrt()
        };
        let key = self.new_helper_at(owner, false, c);
        let stands: Vec<usize> = g
            .members
            .iter()
            .map(|&(b, _)| b)
            .chain(std::iter::once(g.centre.0))
            .collect();
        self.set_stands_for(key, &stands);
        let pinned = self.radius_pinned(&g);
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.group = true;
            h.body.scalable = !pinned;
            if !pinned {
                h.body.norm = d;
            }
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
                    radius: if pinned { d } else { 1. },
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
        gm.radius = if pinned { d } else { -1.0 };
        gm.helper = Some(key);
        gm.children = children;
    }

    /// The dimension variables of the driven patterns.
    pub(super) fn pattern_vars(&self) -> Vec<DimVar> {
        self.patterns
            .iter()
            .filter_map(|g| g.var)
            .chain(
                self.rect_patterns
                    .iter()
                    .flat_map(|g| g.vars.into_iter().flatten()),
            )
            .collect()
    }

    /// Adds a rectangular pattern of `members`: member `k` sits in grid cell
    /// `cells[k] = (i, j)`, offset from the first member by `(i − i₀)·spacing[0]` along
    /// direction `dir1` and `(j − j₀)·spacing[1]` along `dir2` (each a direction on its
    /// body). `vars` drive the spacings when given. With `allow_scale` the spacings may
    /// be left to the solve.
    ///
    /// Returns the group id, or `None` (nothing added) for fewer than two members, a
    /// cell list of another length, or, when the members differ along a direction, a
    /// direction within the angular tolerance of zero length or a spacing within the
    /// linear tolerance of zero.
    ///
    /// Separate direction bodies can turn independently when scaling is
    /// enabled and the members span both axes.
    #[allow(clippy::too_many_arguments)]
    pub fn add_rectangular_point_pattern(
        &mut self,
        members: &[(usize, Local)],
        dir1: (usize, Local),
        dir2: (usize, Local),
        spacing: [f64; 2],
        cells: &[(i32, i32)],
        allow_scale: bool,
        vars: [Option<DimVar>; 2],
    ) -> Option<usize> {
        let count = members.len();
        let n = self.bodies.len();
        if count < 2 || cells.len() != count {
            return None;
        }
        if dir1.0 >= n || dir2.0 >= n || members.iter().any(|&(b, _)| b >= n) {
            return None;
        }
        for var in vars.into_iter().flatten() {
            let (eqs, v) = match var {
                DimVar::Host(v) => (&self.equations, v),
                DimVar::Own(v) => (&self.own_equations, v),
            };
            if v >= eqs.variable_count() {
                return None;
            }
        }
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        let zero = |d: Local| d.y * d.y + d.x * d.x <= ang * ang;
        if cells[1..].iter().any(|c| c.0 != cells[0].0)
            && (zero(dir1.1) || (spacing[0] - 0.0).abs() < lin)
        {
            return None;
        }
        if cells[1..].iter().any(|c| c.1 != cells[0].1)
            && (zero(dir2.1) || (spacing[1] - 0.0).abs() < lin)
        {
            return None;
        }
        self.rect_patterns.push(RectPattern {
            members: members.to_vec(),
            dir1,
            dir2,
            spacing,
            cells: cells.to_vec(),
            allow_scale,
            vars,
            built: false,
            angle: 1e9,
            steps: None,
            helper: None,
            children: Vec::new(),
        });
        let ri = self.rect_patterns.len() - 1;
        self.group_order.push(GroupRef::Rect(ri));
        Some(ri)
    }

    /// The number of distinct first (`second == false`) or second cell indices.
    fn distinct_cells(g: &RectPattern, second: bool) -> usize {
        let mut seen: Vec<i32> = Vec::new();
        for c in &g.cells {
            let v = if second { c.1 } else { c.0 };
            if !seen.contains(&v) {
                seen.push(v);
            }
        }
        seen.len()
    }

    /// Whether a rectangular pattern may scale: allowed, more than one cell along each
    /// direction, and the directions on two bodies.
    fn rect_scale_allowed(g: &RectPattern) -> bool {
        g.allow_scale
            && Self::distinct_cells(g, false) != 1
            && Self::distinct_cells(g, true) != 1
            && g.dir1.0 != g.dir2.0
    }

    /// The world unit directions of a rectangular pattern.
    fn rect_dirs(&self, g: &RectPattern) -> (V2<f64>, V2<f64>) {
        let w = |(b, d): (usize, Local)| {
            let st = self.state();
            let pose = st.ctx().pose(b);
            let v: V2<f64> = pose.point(d).minus(pose.point(Local::pt(0.0, 0.0)));
            let l = (v.y * v.y + v.x * v.x).sqrt();
            let inv = if l != 0.0 { 1.0 / l } else { 0.0 };
            V2::new(v.x * inv, v.y * inv)
        };
        (w(g.dir1), w(g.dir2))
    }

    /// Builds rectangular pattern `ri` when it needs it: never built yet, or under
    /// [`solve_mode::RADII_AS_FIXED`] (spacing allowed to scale) with a scaling helper or
    /// with both direction bodies fixed and the angle between the directions moved by
    /// at least the linear tolerance.
    ///
    /// [`solve_mode::RADII_AS_FIXED`]: super::solve_mode::RADII_AS_FIXED
    fn build_rect_if_needed(&mut self, ri: usize) {
        let g = self.rect_patterns[ri].clone();
        let lin = self.tol.linear_tolerance();
        let radii_fixed = self.solve_mode & super::solve_mode::RADII_AS_FIXED != 0;
        let needs = !g.built || {
            radii_fixed
                && Self::rect_scale_allowed(&g)
                && self.fixed_body(g.dir1.0)
                && self.fixed_body(g.dir2.0)
                && {
                    let (d1, d2) = self.rect_dirs(&g);
                    lin <= (g.angle - angle_to(d1, d2, lin)).abs()
                }
        };
        if needs {
            self.build_rect(ri);
        }
    }

    /// Two frames share the first member's position. Their directions
    /// follow the two source bodies, so an oblique grid may change angle.
    fn build_scaling_grid(&mut self, ri: usize, owner: usize, g: &RectPattern) {
        let (d1, d2) = self.rect_dirs(g);
        let origin = self.world_point(g.members[0].0, g.members[0].1);
        let steps = g.steps.unwrap_or_else(|| {
            let i = self.aux.len();
            self.aux.extend(g.spacing);
            [i, i + 1]
        });
        let zero = Local::pt(0., 0.);
        let stands: Vec<_> = g.members.iter().map(|m| m.0).collect();
        let mut children = Vec::new();
        let mut axes = [0; 2];
        let dirs = [Local::dir(d1.x, d1.y), Local::dir(d2.x, d2.y)];
        for (k, (body, dir)) in [g.dir1, g.dir2].into_iter().enumerate() {
            let key = self.new_helper_at(owner, false, origin);
            self.set_stands_for(key, &stands);
            if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
                h.group = true;
            }
            axes[k] = HELPER_BASE + key;
            let pair = |b| BodyPair {
                body_a: Some(b),
                body_b: Some(axes[k]),
            };
            self.next_seq += 1;
            children.push((
                self.next_seq,
                Constraint2D::CoincidentPoints {
                    geom: pair(g.members[0].0),
                    local1: g.members[0].1,
                    local2: zero,
                },
            ));
            self.next_seq += 1;
            children.push((
                self.next_seq,
                Constraint2D::angle(pair(body), dir, dirs[k], 0, 0., 0),
            ));
        }
        let (i0, j0) = g.cells[0];
        for (&(body, point), &(i, j)) in g.members.iter().zip(&g.cells).skip(1) {
            self.next_seq += 1;
            children.push((
                self.next_seq,
                Constraint2D::PatternAxesSlot {
                    geom: BodyPair {
                        body_a: Some(body),
                        body_b: Some(axes[0]),
                    },
                    second: axes[1],
                    point,
                    dirs,
                    cell: [f64::from(i) - f64::from(i0), f64::from(j) - f64::from(j0)],
                    vars: g.vars,
                    aux: steps,
                },
            ));
        }
        let g = &mut self.rect_patterns[ri];
        g.steps = Some(steps);
        g.helper = Some(axes[0] - HELPER_BASE);
        g.angle = angle_to(d1, d2, self.tol.linear_tolerance());
        g.built = true;
        g.children = children;
    }

    /// (Re)builds rectangular pattern `ri` rigid: one helper; each member coincident with
    /// its cell on the helper (or, with a spacing variable, at its cell `P₀ + Δi·s₁·d₁ +
    /// Δj·s₂·d₂` with each driven spacing read from its variable; a member in the first
    /// member's cell coincident); each direction along which the members differ kept on
    /// the helper at a zero angle.
    fn build_rect(&mut self, ri: usize) {
        let owner = GROUP_BASE + usize::MAX / 16 + ri;
        self.helpers.retain(|h| h.owner != owner);
        let g = self.rect_patterns[ri].clone();
        if Self::rect_scale_allowed(&g) {
            self.build_scaling_grid(ri, owner, &g);
            return;
        }
        let lin = self.tol.linear_tolerance();
        let (d1, d2) = self.rect_dirs(&g);
        let p0 = self.world_point(g.members[0].0, g.members[0].1);
        let (i0, j0) = g.cells[0];
        let key = self.new_helper_at(owner, false, V2::new(0.0, 0.0));
        let stands: Vec<usize> = g.members.iter().map(|&(b, _)| b).collect();
        self.set_stands_for(key, &stands);
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.group = true;
        }
        let hb = HELPER_BASE + key;
        let driven = g.vars.iter().any(Option::is_some);
        let mut children = Vec::new();
        for (&(mb, ml), &(i, j)) in g.members.iter().zip(&g.cells) {
            let (di, dj) = (i - i0, j - j0);
            let a = f64::from(di) * g.spacing[0];
            let b = f64::from(dj) * g.spacing[1];
            let slot = V2::new(a * d1.x + p0.x + b * d2.x, a * d1.y + p0.y + b * d2.y);
            self.next_seq += 1;
            let child = if driven && (di != 0 || dj != 0) {
                Constraint2D::PatternGridSlot {
                    geom: BodyPair {
                        body_a: Some(mb),
                        body_b: Some(hb),
                    },
                    point: ml,
                    origin: Local::pt(p0.x, p0.y),
                    dir1: Local::dir(d1.x, d1.y),
                    dir2: Local::dir(d2.x, d2.y),
                    cell: [f64::from(di), f64::from(dj)],
                    spacing: g.spacing,
                    vars: g.vars,
                }
            } else {
                // A zero point-point distance: built as the coincidence of the two points.
                Constraint2D::CoincidentPoints {
                    geom: BodyPair {
                        body_a: Some(mb),
                        body_b: Some(hb),
                    },
                    local1: ml,
                    local2: Local::pt(slot.x, slot.y),
                }
            };
            children.push((self.next_seq, child));
        }
        let at_zero = |sys: &Self, (b, _): (usize, Local), d: V2<f64>| {
            let pose = sys.state().ctx().pose(b);
            let l = pose
                .inverse_point(d)
                .minus(pose.inverse_point(V2::new(0.0, 0.0)));
            Constraint2D::angle(
                BodyPair {
                    body_a: Some(b),
                    body_b: Some(hb),
                },
                Local::dir(l.x, l.y),
                Local::dir(d.x, d.y),
                0,
                0.0,
                0,
            )
        };
        if Self::distinct_cells(&g, false) > 1 {
            self.next_seq += 1;
            children.push((self.next_seq, at_zero(self, g.dir1, d1)));
        }
        if Self::distinct_cells(&g, true) > 1 {
            self.next_seq += 1;
            children.push((self.next_seq, at_zero(self, g.dir2, d2)));
        }
        let gm = &mut self.rect_patterns[ri];
        gm.built = true;
        gm.angle = angle_to(d1, d2, lin);
        gm.helper = Some(key);
        gm.children = children;
    }

    /// (Re)builds pattern `gi`: a helper at the centre, each member coincident with its
    /// slot on the helper, the centre coincident with the helper's centre.
    fn build_pattern(&mut self, gi: usize) {
        let owner = GROUP_BASE + gi;
        self.helpers.retain(|h| h.owner != owner);
        let g = self.patterns[gi].clone();
        let c = self.world_point(g.centre.0, g.centre.1);
        let first = self.radius_member(&g);
        let (fb, fl) = g.members[first];
        let p = self.world_point(fb, fl);
        let u = p.minus(c);
        let d = u.len();
        let pinned = self.radius_pinned(&g);
        // Unit slots keep the scale derivative even at a zero initial radius.
        let u = if pinned {
            u
        } else if d == 0. {
            V2::new(1., 0.)
        } else {
            u.unit()
        };
        let k0 = f64::from(g.order[first]);
        let slots: Vec<V2<f64>> = g
            .order
            .iter()
            .map(|&k| {
                let a = (f64::from(k) - k0) * g.angle;
                let (s, co) = a.sin_cos();
                V2::new(co * u.x - s * u.y, co * u.y + s * u.x)
            })
            .collect();
        let key = self.new_helper_at(owner, false, c);
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.group = true;
            h.body.scalable = !pinned;
            if !pinned {
                h.body.norm = d;
            }
        }
        // The helper stands for the members' bodies, then the centre's.
        let stands: Vec<usize> = g
            .members
            .iter()
            .map(|&(b, _)| b)
            .chain(std::iter::once(g.centre.0))
            .collect();
        self.set_stands_for(key, &stands);
        let radius = if pinned { d } else { -1.0 };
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
                    local2: Local::pt(slot.x, slot.y),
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
                local2: Local::pt(0., 0.),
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
        let mut all: Vec<&(u64, Constraint2D)> = self
            .patterns
            .iter()
            .flat_map(|g| g.children.iter())
            .chain(self.rect_patterns.iter().flat_map(|g| g.children.iter()))
            .collect();
        all.sort_by_key(|(s, _)| *s);
        all.into_iter()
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
    fn a_fixed_later_member_sets_the_first_solve_radius() {
        for driven in [false, true] {
            let mut s = three_points();
            s.set_grounded(2, true).unwrap();
            let o = Local::pt(0., 0.);
            let angle = std::f64::consts::TAU / 3.;
            if driven {
                let (v, _) = s.equations_mut().create_variable("turn", angle);
                s.equations_mut().add_equation("turn = 2").unwrap();
                s.add_driven_circular_point_pattern(
                    &members(),
                    0,
                    o,
                    angle,
                    None,
                    true,
                    DimVar::Host(v),
                )
                .unwrap();
            } else {
                s.add_circular_point_pattern(&members(), 0, o, angle, None, true)
                    .unwrap();
            }
            let (x, y) = world(&s, 2);
            s.solve().unwrap();
            assert_eq!(world(&s, 2), (x, y));
            let step = if driven { 2. } else { angle };
            for b in [1, 3] {
                let a = y.atan2(x) + (b as f64 - 2.) * step;
                let (u, v) = world(&s, b);
                let r = x.hypot(y);
                assert!((u - r * a.cos()).hypot(v - r * a.sin()) < 1e-6);
            }
        }
    }

    #[test]
    fn a_free_pattern_can_expand_from_zero_radius() {
        let mut s = three_points();
        for i in 1..=3 {
            s.body_mut(i).unwrap().set_transform(0., 0., 0.);
        }
        let o = Local::pt(0., 0.);
        s.add_circular_point_pattern(&members(), 0, o, std::f64::consts::FRAC_PI_2, None, true)
            .unwrap();
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(1),
            },
            local1: Local::pt(2., 0.),
            local2: o,
        })
        .unwrap();
        s.solve().unwrap();
        let (x, y) = world(&s, 2);
        assert!(x.hypot(y - 2.) < 1e-6);
    }

    #[test]
    fn scalable_circles_follow_radius_edits_with_constant_or_driven_angles() {
        for driven in [false, true] {
            let mut s = three_points();
            let o = Local::pt(0.0, 0.0);
            let angle = std::f64::consts::TAU / 3.0;
            if driven {
                let (v, _) = s.equations_mut().create_variable("a", angle);
                s.equations_mut().add_equation("a = 2.0").unwrap();
                s.add_driven_circular_point_pattern(
                    &members(),
                    0,
                    o,
                    angle,
                    None,
                    true,
                    DimVar::Host(v),
                )
                .unwrap();
            } else {
                s.add_circular_point_pattern(&members(), 0, o, angle, None, true)
                    .unwrap();
            }
            let h = s
                .add_constraint(Constraint2D::PointPointDistance {
                    geom: BodyPair {
                        body_a: Some(0),
                        body_b: Some(1),
                    },
                    local1: o,
                    local2: o,
                    value: 3.0,
                    signed: false,
                    dir: Local::pt(1.0, 0.0),
                })
                .unwrap();
            for radius in [3.0, 1.25, 1.25] {
                s.set_value(h.id, radius).unwrap();
                s.solve().unwrap();
                let (x, y) = world(&s, 1);
                for b in 1..=3 {
                    let a = y.atan2(x) + (b - 1) as f64 * if driven { 2.0 } else { angle };
                    let (u, v) = world(&s, b);
                    assert!(
                        (u - radius * a.cos()).hypot(v - radius * a.sin()) < 1e-6,
                        "driven={driven}, radius={radius}, member={b}, ({u},{v})"
                    );
                }
            }
        }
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
    fn collapsed_members_turn_together_about_the_centre() {
        let mut s = three_points();
        s.body_mut(3).unwrap().angle = 0.25;
        let o = Local::pt(0., 0.);
        s.add_circular_point_pattern(&[(0, o), (2, o), (3, o)], 0, o, 1., None, true)
            .unwrap();
        // Turn the second body about the origin by a quarter turn.
        s.add_constraint(Constraint2D::CoincidentPoints {
            geom: BodyPair {
                body_a: Some(0),
                body_b: Some(2),
            },
            local1: Local::pt(-1.5, -1.2),
            local2: o,
        })
        .unwrap();
        s.solve().unwrap();
        let (x, y) = world(&s, 3);
        assert!((x - 1.9).hypot(y + 0.8) < 1e-6, "{x} {y}");
        let diff = s.body(3).unwrap().angle - s.body(2).unwrap().angle;
        assert!((diff - 0.25).abs() < 1e-6);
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
        assert_eq!(g.children.len(), 3);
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

    /// A grounded body carrying both directions and four free points near a 2×3 grid.
    fn four_points() -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        let mut c = RigidBody::new(0, 0.0, 0.0, 0.0);
        c.set_grounded(true);
        s.add_body(c);
        for (i, (x, y)) in [(1.0, 1.0), (3.2, 0.9), (1.1, 4.1), (2.8, 3.9)]
            .iter()
            .enumerate()
        {
            s.add_body(RigidBody::new(i + 1, *x, *y, 0.0));
        }
        s
    }

    fn grid_members() -> Vec<(usize, Local)> {
        (1..=4).map(|b| (b, Local::pt(0.0, 0.0))).collect()
    }

    const CELLS: [(i32, i32); 4] = [(0, 0), (1, 0), (0, 1), (1, 1)];

    #[test]
    fn driven_width_and_free_height_share_one_grid() {
        let mut s = four_points();
        let mut second = RigidBody::new(5, 0., 0., 0.);
        second.set_grounded(true);
        s.add_body(second);
        s.set_grounded(1, true).unwrap();
        let third = s.body_mut(3).unwrap();
        third.x = 1.;
        third.y = 6.;
        third.set_grounded(true);
        let (v, _) = s.equations_mut().create_variable("width", 2.);
        s.equations_mut().add_equation("width = 3").unwrap();
        s.add_rectangular_point_pattern(
            &grid_members(),
            (0, Local::dir(1., 0.)),
            (5, Local::dir(0., 1.)),
            [2., 3.],
            &CELLS,
            true,
            [Some(DimVar::Host(v)), None],
        )
        .unwrap();
        s.solve().unwrap();
        for (i, y) in [(2, 1.), (4, 6.)] {
            let p = world(&s, i);
            assert!((p.0 - 4.).abs() < 1e-6 && (p.1 - y).abs() < 1e-6, "{p:?}");
        }
    }

    #[test]
    fn free_grid_steps_follow_two_fixed_oblique_spans() {
        let mut s = four_points();
        let mut second = RigidBody::new(5, 0., 0., 0.);
        second.set_grounded(true);
        s.add_body(second);
        for (id, x, y) in [(1, 1., 1.), (2, 5., 1.), (3, 4., 5.)] {
            let b = s.body_mut(id).unwrap();
            b.x = x;
            b.y = y;
            b.set_grounded(true);
        }
        s.add_rectangular_point_pattern(
            &grid_members(),
            (0, Local::dir(1., 0.)),
            (5, Local::dir(3., 4.)),
            [2., 3.],
            &CELLS,
            true,
            [None, None],
        )
        .unwrap();
        s.solve().unwrap();
        let (x, y) = world(&s, 4);
        assert!((x - 8.).abs() < 1e-6 && (y - 5.).abs() < 1e-6, "{x} {y}");
        assert_eq!(s.helpers.len(), 2);
        s.body_mut(2).unwrap().x = 6.;
        s.solve().unwrap();
        assert!((world(&s, 4).0 - 9.).abs() < 1e-6);
    }

    #[test]
    fn a_rectangular_pattern_puts_each_member_in_its_cell() {
        let mut s = four_points();
        let g = s.add_rectangular_point_pattern(
            &grid_members(),
            (0, Local::dir(1.0, 0.0)),
            (0, Local::dir(0.0, 1.0)),
            [2.0, 3.0],
            &CELLS,
            false,
            [None, None],
        );
        assert_eq!(g, Some(0));
        s.solve().unwrap();
        let p0 = world(&s, 1);
        for (b, (i, j)) in [(2, (1.0, 0.0)), (3, (0.0, 1.0)), (4, (1.0, 1.0))] {
            let (x, y) = world(&s, b);
            assert!((x - (p0.0 + 2.0 * i)).abs() < 1e-6, "body {b}: {x}");
            assert!((y - (p0.1 + 3.0 * j)).abs() < 1e-6, "body {b}: {y}");
        }
    }

    #[test]
    fn a_driven_rectangular_pattern_reads_its_spacings() {
        let mut s = four_points();
        let (v, _) = s.equations_mut().create_variable("w", 2.0);
        s.equations_mut().add_equation("w = 2.5").unwrap();
        s.add_rectangular_point_pattern(
            &grid_members(),
            (0, Local::dir(1.0, 0.0)),
            (0, Local::dir(0.0, 1.0)),
            [2.0, 3.0],
            &CELLS,
            false,
            [Some(DimVar::Host(v)), None],
        )
        .unwrap();
        s.solve().unwrap();
        let p0 = world(&s, 1);
        let (x, y) = world(&s, 4);
        assert!((x - (p0.0 + 2.5)).abs() < 1e-6 && (y - (p0.1 + 3.0)).abs() < 1e-6);
    }

    #[test]
    fn a_rectangular_pattern_needs_a_direction_and_a_spacing_where_members_differ() {
        let mut s = four_points();
        let none = |s: &mut ConstraintSystem, d1: Local, sp: [f64; 2]| {
            s.add_rectangular_point_pattern(
                &grid_members(),
                (0, d1),
                (0, Local::dir(0.0, 1.0)),
                sp,
                &CELLS,
                false,
                [None, None],
            )
        };
        assert_eq!(none(&mut s, Local::dir(0.0, 0.0), [2.0, 3.0]), None);
        assert_eq!(none(&mut s, Local::dir(1.0, 0.0), [0.0, 3.0]), None);
        // One column: the first direction and spacing are not read.
        let one_column = [(0, 0), (0, 1), (0, 2), (0, 3)];
        let g = s.add_rectangular_point_pattern(
            &grid_members(),
            (0, Local::dir(0.0, 0.0)),
            (0, Local::dir(0.0, 1.0)),
            [0.0, 3.0],
            &one_column,
            false,
            [None, None],
        );
        assert_eq!(g, Some(0));
    }
}
