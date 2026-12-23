//! The quick checks the least-motion solve runs on a single new constraint that is already
//! met, with the redundancy check on, before the rank verdict.
//!
//! Two groups run in order, each stopping at its first hit:
//!
//! 1. *Implied* checks: a hit makes the new constraint [`ConstraintStatus::Redundant`]
//!    (see [`ConstraintSystem::quick_implied`]).
//! 2. *Free* checks: a hit makes it [`ConstraintStatus::Solved`] with nothing moved and the
//!    rank verdict skipped (see [`ConstraintSystem::quick_free`]).
//!
//! The checks read the system through the terms of [`super::body_kinds`]: type codes,
//! modes, values, the geometry each constraint places on its bodies (in its own order: the
//! *first*, *second* and *third* geometry), the bodies' geometry kinds and their active
//! constraints in order of precedence. Unless a check says otherwise:
//! - a body's constraints are its active constraints, in order of precedence;
//! - a constraint is *plain* when it is an equality (mode 0), and *undriven* when no
//!   dimension variable drives it;
//! - a value is *zero* when its magnitude is below the linear tolerance;
//! - a body is *fixed* when it is grounded or externally driven, and *grounded* when it is
//!   grounded;
//! - the *other body* of a constraint seen from a body is [`ConstraintSystem::other_body`].
//!
//! [`ConstraintStatus::Redundant`]: super::ConstraintStatus::Redundant
//! [`ConstraintStatus::Solved`]: super::ConstraintStatus::Solved

use std::collections::{BTreeMap, BTreeSet};

use super::ConstraintSystem;
use super::body_kinds::{self, BodyKind, Geo, code, parallel};
use crate::constraints::Constraint2D;
use crate::geom::V2;

/// A constraint on the edge it joins (see [`Links`]).
struct Link {
    /// Its attach order.
    seq: u64,
    /// The constraint, helper bodies at their global index.
    c: Constraint2D,
    /// The system constraint it is, or whose piece it is; `None` for a group's child.
    owner: Option<usize>,
    /// A piece of a compound or a group's child rather than a system constraint.
    piece: bool,
}

/// The constraints as they sit on the edges between bodies: every constraint of the
/// system (active or not), every piece of its compounds (a nested compound followed by its
/// own pieces) and every child of a group, each on the edge between the bodies carrying
/// its first and second geometry (on none when that is one body). A body's edges come in
/// the order of the first constraint, by attach order, to join each pair; an edge's
/// constraints in attach order.
struct Links {
    all: Vec<Link>,
    per_body: BTreeMap<usize, Vec<(usize, Vec<usize>)>>,
}

impl Links {
    /// The edges of `body`: the body at the other end and the constraints on the edge
    /// (indices into `all`).
    fn edges(&self, body: usize) -> &[(usize, Vec<usize>)] {
        self.per_body.get(&body).map_or(&[], Vec::as_slice)
    }

    /// The constraints on the edge between `a` and `b`, if there is one.
    fn edge(&self, a: usize, b: usize) -> Option<&[usize]> {
        self.edges(a)
            .iter()
            .find(|(o, _)| *o == b)
            .map(|(_, ks)| ks.as_slice())
    }
}

impl ConstraintSystem {
    /// The implied checks, in order: true when one of them finds the new constraint `new`
    /// implied by the others.
    pub(super) fn quick_implied(&self, new: usize) -> bool {
        self.angle_implied(new)
            || self.repeated_signed_point_line(new)
            || self.point_line_implied(new)
            || self.repeated_signed_line_line(new)
            || self.repeated_tangency(new)
            || self.parallel_lines_share_points(new)
    }

    /// The free checks, in order: true when one of them finds the new constraint `new`
    /// independent of the others.
    pub(super) fn quick_free(&self, new: usize) -> bool {
        self.zero_distance_on_loose_point(new)
            || self.point_on_curve_loose(new)
            || self.point_on_loose_circle(new)
            || self.tangency_to_loose_circle(new)
            || self.distance_to_point_on_loose_circle(new)
            || self.symmetric_circle_free_radius(new)
    }

    // ------------------------------------------------------------------ the terms

    /// The type code of constraint `id`.
    fn code_of(&self, id: usize) -> Option<u16> {
        self.constraint(id).and_then(body_kinds::type_code)
    }

    /// Whether constraint `id` is an equality.
    fn is_plain(&self, id: usize) -> bool {
        self.constraint(id)
            .is_some_and(|c| self.constraint_mode(id, c) == 0)
    }

    /// Whether a dimension variable drives constraint `id`.
    fn is_driven(&self, id: usize) -> bool {
        self.constraint(id)
            .is_some_and(|c| self.driven_by_variable(id, c))
    }

    /// The value of constraint `id`: its target, the bound of a one-sided form, the
    /// variable's value for a variable distance, zero for a parallel and for a
    /// constraint without a value.
    fn value_of(&self, id: usize) -> f64 {
        use Constraint2D as C;
        if let Some(v) = self.value(id) {
            return v;
        }
        match self.constraint(id) {
            Some(
                C::PointPointLimit { value, .. }
                | C::PointLineLimit { value, .. }
                | C::SignedPointLineLimit { value, .. },
            ) => *value,
            Some(
                C::PointPointVarDistance { var, .. }
                | C::PointLineVarDistance { var, .. }
                | C::SignedPointLineVarDistance { var, .. }
                | C::CircleVarDistance { var, .. },
            ) => self.dim_value(*var),
            _ => 0.0,
        }
    }

    /// Whether the value of constraint `id` is below the linear tolerance in magnitude.
    fn zero_value(&self, id: usize) -> bool {
        self.value_of(id).abs() < self.linear_tolerance()
    }

    /// Geometry `i` (0 the first) of constraint `id` and the body carrying it.
    fn geometry(&self, id: usize, i: usize) -> Option<(usize, Geo)> {
        let c = self.constraint(id)?;
        self.geometries(c).get(i).copied()
    }

    /// The body carrying geometry `i` of constraint `id`.
    fn geometry_body(&self, id: usize, i: usize) -> Option<usize> {
        self.geometry(id, i).map(|(b, _)| b)
    }

    /// The other body of constraint `id` seen from `body`.
    fn other_of(&self, id: usize, body: usize) -> Option<usize> {
        self.constraint(id).and_then(|c| Self::other_body(c, body))
    }

    /// The active constraints on `body` (to `other` only, when given).
    fn active_on(&self, body: usize, other: Option<usize>) -> Vec<usize> {
        self.body_constraints(body, other, true)
    }

    /// Whether `body` is fixed: grounded or externally driven.
    fn is_fixed_body(&self, body: usize) -> bool {
        self.bodies
            .get(body)
            .is_some_and(|b| b.grounded || b.externally_driven)
    }

    /// Whether `body` is grounded.
    fn grounded_body(&self, body: usize) -> bool {
        self.bodies.get(body).is_some_and(|b| b.grounded)
    }

    /// Whether `body` is an internal helper body (never a user body).
    fn helper_body(&self, body: usize) -> bool {
        body >= self.bodies.len()
    }

    /// The bodies joined to `body`, each once, in the order their first constraint
    /// joined them: by any constraint when `active` is off, else by an active one.
    fn neighbours(&self, body: usize, active: bool) -> Vec<usize> {
        let mut out: Vec<usize> = Vec::new();
        for (h, c) in &self.constraints {
            if (active && !h.active) || !c.bodies().contains(&body) {
                continue;
            }
            if let Some(o) = Self::other_body(c, body)
                && !out.contains(&o)
            {
                out.push(o);
            }
        }
        // Order by the first constraint (active or not) joining each pair.
        let first = |o: usize| {
            self.constraints
                .iter()
                .position(|(_, c)| {
                    c.bodies().contains(&body) && Self::other_body(c, body) == Some(o)
                })
                .unwrap_or(usize::MAX)
        };
        out.sort_by_key(|&o| first(o));
        out
    }

    /// The bodies joined to `body` by a plain coincidence of points on the edges of
    /// `links`, in edge order, each once: a coincidence (active or not) that is an
    /// equality, being a constraint of the system, a piece of an equality or a child of a
    /// group.
    fn coincident_neighbours(&self, links: &Links, body: usize) -> Vec<usize> {
        links
            .edges(body)
            .iter()
            .filter(|(_, ks)| {
                ks.iter().any(|&k| {
                    let l = &links.all[k];
                    body_kinds::type_code(&l.c) == Some(code::COINCIDENT) && self.link_plain(l)
                })
            })
            .map(|&(o, _)| o)
            .collect()
    }

    /// Whether `link` is plain: an equality, and when it is a piece, a piece of an
    /// equality (a group's children count as an equality's).
    fn link_plain(&self, link: &Link) -> bool {
        if self.link_mode(link) != 0 {
            return false;
        }
        match (link.piece, link.owner) {
            (true, Some(o)) => self
                .constraint(o)
                .is_some_and(|c| self.constraint_mode(o, c) == 0),
            _ => true,
        }
    }

    /// The mode of `link`: a system constraint's own, a piece's from its kind (a bound
    /// form, or a tangency's mode).
    fn link_mode(&self, link: &Link) -> u8 {
        use Constraint2D as C;
        match (link.piece, link.owner) {
            (false, Some(o)) => self.constraint_mode(o, &link.c),
            _ => match &link.c {
                C::PointPointLimit { .. }
                | C::PointLineLimit { .. }
                | C::SignedPointLineLimit { .. }
                | C::AngleLimit { .. } => 1,
                C::TangentLineCircle { mode, .. } => *mode,
                _ => 0,
            },
        }
    }

    /// Whether `link` is active: a system constraint's flag, a piece's owner's; a group's
    /// children always.
    fn link_active(&self, link: &Link) -> bool {
        link.owner.is_none_or(|o| {
            self.constraints
                .iter()
                .find(|(h, _)| h.id == o)
                .is_some_and(|(h, _)| h.active)
        })
    }

    /// Whether a dimension variable drives `link` (a piece only through its own kind).
    fn link_driven(&self, link: &Link) -> bool {
        use Constraint2D as C;
        match (link.piece, link.owner) {
            (false, Some(o)) => self.driven_by_variable(o, &link.c),
            _ => matches!(
                link.c,
                C::PointPointVarDistance { .. }
                    | C::PointLineVarDistance { .. }
                    | C::SignedPointLineVarDistance { .. }
                    | C::CircleVarDistance { .. }
                    | C::OffsetCirclesVar { .. }
            ),
        }
    }

    /// Whether `link` is met: a system constraint as its handle, a piece or a child as
    /// itself.
    fn link_met(&self, link: &Link) -> bool {
        match (link.piece, link.owner) {
            (false, Some(o)) => self.constraint(o).is_some_and(|c| self.handle_met(o, c)),
            _ => self.constraint_met(&link.c),
        }
    }

    /// Every constraint of the system (active or not), every piece of its compounds and
    /// every child of a group, on their edges (see [`Links`]).
    fn links(&self) -> Links {
        let mut all: Vec<Link> = Vec::new();
        for (h, c) in &self.constraints {
            if let Some(r) = self.resolved(c) {
                all.push(Link {
                    seq: self.seq_of(h.id),
                    c: r,
                    owner: Some(h.id),
                    piece: false,
                });
            }
            self.push_pieces(h.id, h.id, c, &mut all);
        }
        for (seq, c) in self.group_children() {
            all.push(Link {
                seq,
                c,
                owner: None,
                piece: true,
            });
        }
        let mut per_body: BTreeMap<usize, Vec<(usize, Vec<usize>)>> = BTreeMap::new();
        let mut order: Vec<usize> = (0..all.len()).collect();
        order.sort_by_key(|&k| all[k].seq);
        for k in order {
            let g = self.geometries(&all[k].c);
            let (Some(&(x, _)), Some(&(y, _))) = (g.first(), g.get(1)) else {
                continue;
            };
            if x == y {
                continue;
            }
            for (from, to) in [(x, y), (y, x)] {
                let edges = per_body.entry(from).or_default();
                match edges.iter_mut().find(|(o, _)| *o == to) {
                    Some((_, ks)) => ks.push(k),
                    None => edges.push((to, vec![k])),
                }
            }
        }
        Links { all, per_body }
    }

    /// Appends the pieces of constraint `id` (a system constraint `owner` or a compound
    /// nested in it), each nested compound followed by its own pieces. A constraint that
    /// stands in for itself has none.
    fn push_pieces(&self, owner: usize, id: usize, c: &Constraint2D, out: &mut Vec<Link>) {
        let Some(p) = self.prepared.get(&id) else {
            return;
        };
        for (i, (seq, piece)) in p.pieces.iter().enumerate() {
            if *seq == self.seq_of(id) && piece == c {
                continue;
            }
            if let Some(r) = self.resolved(piece) {
                out.push(Link {
                    seq: *seq,
                    c: r,
                    owner: Some(owner),
                    piece: true,
                });
            }
            if let Some(&(_, sub)) = p.nested.iter().find(|(k, _)| *k == i) {
                self.push_pieces(owner, sub, piece, out);
            }
        }
    }

    /// The points held on line body `line`, in body order: the point bodies of its
    /// undriven point-line distances whose value is zero (whatever the mode); when that
    /// gives fewer than two, also the tangent-point bodies of its line-circle tangencies
    /// that carry one, whose gap is zero and that are met.
    fn held_points(&self, line: usize) -> BTreeSet<usize> {
        let cons = self.active_on(line, None);
        let mut out = BTreeSet::new();
        for &k in &cons {
            if self.code_of(k) == Some(code::POINT_LINE)
                && !self.is_driven(k)
                && self.zero_value(k)
                && let Some(p) = self.geometry_body(k, 0)
            {
                out.insert(p);
            }
        }
        if out.len() < 2 {
            for &k in &cons {
                if self.code_of(k) != Some(code::TANGENT_LINE_CIRCLE) || !self.zero_value(k) {
                    continue;
                }
                let Some(t) = self.geometry_body(k, 2) else {
                    continue;
                };
                if self.constraint(k).is_some_and(|c| self.handle_met(k, c)) {
                    out.insert(t);
                }
            }
        }
        out
    }

    /// The neighbours of `centre` (the other body of each of its constraints, once per
    /// constraint) split in two: those whose every constraint stays among `centre` and
    /// its neighbours, then those with a constraint reaching beyond.
    fn split_neighbours(&self, centre: usize) -> (Vec<usize>, Vec<usize>) {
        let per_constraint: Vec<usize> = self
            .active_on(centre, None)
            .into_iter()
            .filter_map(|k| self.other_of(k, centre))
            .collect();
        let mut near: BTreeSet<usize> = per_constraint.iter().copied().collect();
        near.insert(centre);
        let mut inner = Vec::new();
        let mut outer = Vec::new();
        for &n in &per_constraint {
            let beyond = self
                .active_on(n, None)
                .into_iter()
                .any(|k| self.other_of(k, n).is_some_and(|o| !near.contains(&o)));
            if beyond {
                outer.push(n);
            } else {
                inner.push(n);
            }
        }
        (inner, outer)
    }

    /// The world line of a geometry, when it is one.
    fn line_of(g: Geo) -> Option<(V2<f64>, V2<f64>)> {
        match g {
            Geo::Line(p, d) => Some((p, d)),
            _ => None,
        }
    }
}

// ---------------------------------------------------------------------- implied checks

impl ConstraintSystem {
    /// A plain, undriven point-line distance (whatever its value) is implied when both of
    /// its bodies are fixed, or when its line body is held at an angle by a fixed body and
    /// its point is the mirror, about a held axis, of a point the line already holds (see
    /// [`Self::point_mirrors_held_point`]).
    fn point_line_implied(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::POINT_LINE) || !self.is_plain(new) || self.is_driven(new)
        {
            return false;
        }
        let (Some((b1, g1)), Some((b2, g2))) = (self.geometry(new, 0), self.geometry(new, 1))
        else {
            return false;
        };
        if self.is_fixed_body(b1) && self.is_fixed_body(b2) {
            return true;
        }
        match (g1, g2) {
            (Geo::Point(_), Geo::Line(..)) => self.point_mirrors_held_point(b1, b2),
            (Geo::Line(..), Geo::Point(_)) => self.point_mirrors_held_point(b2, b1),
            _ => false,
        }
    }

    /// Whether `point` mirrors a point held on `line`: `line` has an angle constraint to a
    /// fixed body (the first such constraint in order counts), and `point` has a point
    /// symmetry whose axis is held (see [`Self::held_axis`]) with a body that has a
    /// point-line distance (any value, mode or driver) to `line`.
    fn point_mirrors_held_point(&self, point: usize, line: usize) -> bool {
        let angled = self.active_on(line, None).into_iter().any(|k| {
            self.code_of(k) == Some(code::ANGLE)
                && self
                    .other_of(k, line)
                    .is_some_and(|o| self.is_fixed_body(o))
        });
        if !angled {
            return false;
        }
        for k in self.active_on(point, None) {
            if self.code_of(k) != Some(code::SYMMETRIC_POINTS) || !self.held_axis(k) {
                continue;
            }
            let (Some(p1), Some(p2)) = (self.geometry_body(k, 0), self.geometry_body(k, 1)) else {
                continue;
            };
            let mate = if p1 == point {
                p2
            } else if p2 == point {
                p1
            } else {
                continue;
            };
            if self.active_on(mate, None).into_iter().any(|j| {
                self.code_of(j) == Some(code::POINT_LINE) && self.other_of(j, mate) == Some(line)
            }) {
                return true;
            }
        }
        false
    }

    /// Whether the axis of point symmetry `sym` is held: the axis body has a met angle
    /// constraint to a grounded body.
    fn held_axis(&self, sym: usize) -> bool {
        let Some(axis) = self.geometry_body(sym, 2) else {
            return false;
        };
        self.active_on(axis, None).into_iter().any(|k| {
            self.code_of(k) == Some(code::ANGLE)
                && self
                    .other_of(k, axis)
                    .is_some_and(|o| self.grounded_body(o))
                && self.constraint(k).is_some_and(|c| self.handle_met(k, c))
        })
    }

    /// A plain, undriven signed line-line distance is implied when a line of it already
    /// has another plain, undriven signed line-line distance of the same value (within
    /// the linear tolerance, inclusive) whose second line is parallel to the new one's
    /// second line, and a point held on the far line of that one is also held on the
    /// other line of the new one. The first line's body is searched first; the far line
    /// is the other body of the match seen from the body searched.
    fn repeated_signed_line_line(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::SIGNED_LINE_LINE)
            || !self.is_plain(new)
            || self.is_driven(new)
        {
            return false;
        }
        let (Some(b1), Some(b2)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        let lin = self.linear_tolerance();
        let ang = self.angular_tolerance();
        let new_line = self.geometry(new, 1).and_then(|(_, g)| Self::line_of(g));
        let matches = |k: usize| {
            k != new
                && self.code_of(k) == Some(code::SIGNED_LINE_LINE)
                && self.is_plain(k)
                && !self.is_driven(k)
                && (self.value_of(new) - self.value_of(k)).abs() <= lin
                && match (
                    new_line,
                    self.geometry(k, 1).and_then(|(_, g)| Self::line_of(g)),
                ) {
                    (Some((_, d1)), Some((_, d2))) => parallel(d1, d2, ang),
                    _ => false,
                }
        };
        let k1 = self.active_on(b1, None).into_iter().find(|&k| matches(k));
        let k2 = self.active_on(b2, None).into_iter().find(|&k| matches(k));
        let (far, other) = match (k1, k2) {
            (Some(k), _) => (self.other_of(k, b1), b2),
            (None, Some(k)) => (self.other_of(k, b2), b1),
            (None, None) => return false,
        };
        let Some(far) = far else {
            return false;
        };
        let zero_on_line = |k: usize| {
            self.code_of(k) == Some(code::POINT_LINE) && self.zero_value(k) && !self.is_driven(k)
        };
        let held: Vec<usize> = self
            .active_on(far, None)
            .into_iter()
            .filter(|&k| zero_on_line(k))
            .filter_map(|k| self.other_of(k, far))
            .collect();
        self.active_on(other, None)
            .into_iter()
            .any(|k| zero_on_line(k) && self.other_of(k, other).is_some_and(|p| held.contains(&p)))
    }

    /// A line-circle tangency between a line body and a circle body is implied when the
    /// circle has another tangency to the same line, or to another line that the new
    /// line coincides with: a line-line distance of exactly zero between the two, or an
    /// angle of exactly zero between them together with a point that a point-line
    /// distance of exactly zero holds on the new line and another of exactly zero holds
    /// on the other line (modes and drivers are not looked at).
    fn repeated_tangency(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::TANGENT_LINE_CIRCLE) {
            return false;
        }
        let (Some(circle), Some(line)) = (self.geometry_body(new, 1), self.geometry_body(new, 0))
        else {
            return false;
        };
        if self.body_kind(circle) != BodyKind::Circle || self.body_kind(line) != BodyKind::Line {
            return false;
        }
        let exactly_zero = |k: usize| self.value_of(k) == 0.0;
        for k in self.active_on(circle, None) {
            if k == new || self.code_of(k) != Some(code::TANGENT_LINE_CIRCLE) {
                continue;
            }
            let Some(other_line) = self.other_of(k, circle) else {
                continue;
            };
            if other_line == line {
                return true;
            }
            let mut parallel_to = false;
            let mut shared_point = false;
            for j in self.active_on(line, None) {
                if self.other_of(j, line) == Some(other_line) {
                    if self.code_of(j) == Some(code::LINE_LINE) && exactly_zero(j) {
                        return true;
                    }
                    if self.code_of(j) == Some(code::ANGLE) && exactly_zero(j) {
                        parallel_to = true;
                    }
                } else if self.code_of(j) == Some(code::POINT_LINE) && exactly_zero(j) {
                    let Some(p) = self.other_of(j, line) else {
                        continue;
                    };
                    for i in self.active_on(p, None) {
                        if i != j
                            && self.code_of(i) == Some(code::POINT_LINE)
                            && exactly_zero(i)
                            && self.other_of(i, p) == Some(other_line)
                        {
                            shared_point = true;
                        }
                    }
                }
            }
            if parallel_to && shared_point {
                return true;
            }
        }
        false
    }

    /// An angle constraint between two line bodies whose target is a multiple of a half
    /// turn (within the angular tolerance) is implied when the points held on one line
    /// (see [`Self::held_points`]) are all held on the other: the smaller set is looked up
    /// in the larger (the first line's set in the second's when they are as large).
    fn parallel_lines_share_points(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::ANGLE)
            || !half_turn_multiple(self.value_of(new), self.angular_tolerance())
        {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        if self.body_kind(a) != BodyKind::Line || self.body_kind(b) != BodyKind::Line {
            return false;
        }
        let on_a = self.held_points(a);
        let on_b = self.held_points(b);
        if on_a.len() < on_b.len() {
            on_a.is_subset(&on_b)
        } else {
            on_b.is_subset(&on_a)
        }
    }
}

/// Whether angle `v` is within `tol` of a multiple of a half turn: the remainder of `v`
/// by π, or its magnitude less π, is below `tol` in magnitude.
fn half_turn_multiple(v: f64, tol: f64) -> bool {
    let r = v % std::f64::consts::PI;
    r.abs() < tol || (r.abs() - std::f64::consts::PI).abs() < tol
}

// ------------------------------------------------------------------------- free checks

impl ConstraintSystem {
    /// An undriven point-point distance of zero value (at most the linear tolerance in
    /// magnitude, whatever its mode) is free when one of its point bodies is loose (see
    /// [`Self::loose_point`]); never when either body has another plain point-point
    /// distance to a helper body that is not a point body.
    fn zero_distance_on_loose_point(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::POINT_POINT)
            || self.is_driven(new)
            || self.value_of(new).abs() > self.linear_tolerance()
        {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        for body in [a, b] {
            let blocked = self.active_on(body, None).into_iter().any(|k| {
                k != new
                    && self.code_of(k) == Some(code::POINT_POINT)
                    && self.is_plain(k)
                    && self
                        .other_of(k, body)
                        .is_some_and(|o| self.helper_body(o) && !self.is_point_body(o))
            });
            if blocked {
                return false;
            }
        }
        self.loose_point(a) || self.loose_point(b)
    }

    /// A point on a curve is free when its point body is loose (see
    /// [`Self::loose_point`]).
    fn point_on_curve_loose(&self, new: usize) -> bool {
        self.code_of(new) == Some(code::POINT_ON_CURVE)
            && self
                .geometry_body(new, 0)
                .is_some_and(|p| self.loose_point(p))
    }

    /// Whether `point` is loose: exactly one of its constraints is a point-line distance;
    /// that line's body has exactly two constraints, both point-line distances; the
    /// line's first neighbour other than `point` (every constraint on `point` when there
    /// is none) is joined to `point` by fewer than two constraints, none of them a plain
    /// point-point distance above the linear tolerance.
    fn loose_point(&self, point: usize) -> bool {
        let cons = self.active_on(point, None);
        let on_lines: Vec<usize> = cons
            .iter()
            .copied()
            .filter(|&k| self.code_of(k) == Some(code::POINT_LINE))
            .collect();
        let [only] = on_lines[..] else {
            return false;
        };
        let Some(line) = self.geometry_body(only, 1) else {
            return false;
        };
        let line_cons = self.active_on(line, None);
        let on_line = line_cons
            .iter()
            .filter(|&&k| self.code_of(k) == Some(code::POINT_LINE))
            .count();
        if on_line != 2 || line_cons.len() != 2 {
            return false;
        }
        let mate = self
            .neighbours(line, true)
            .into_iter()
            .find(|&n| n != point);
        let between = self.active_on(point, mate);
        let lin = self.linear_tolerance();
        if between.iter().any(|&k| {
            self.code_of(k) == Some(code::POINT_POINT)
                && self.is_plain(k)
                && self.value_of(k).abs() > lin
        }) {
            return false;
        }
        between.len() < 2
    }

    /// A point on a circle is free when its point body has no other plain constraint, or
    /// when the circle body is lightly held: walking its other constraints with a budget
    /// of three, the first zero point-point distance whose two points both lie on the
    /// circle's centre (strictly within the linear tolerance) costs two and later ones
    /// nothing, every other constraint costs one, and the walk stops when the budget
    /// reaches zero; free when budget is left.
    fn point_on_loose_circle(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::POINT_ON_CIRCLE) {
            return false;
        }
        let (Some(point), Some((circle, centre))) =
            (self.geometry_body(new, 0), self.geometry(new, 1))
        else {
            return false;
        };
        let held_elsewhere = self
            .active_on(point, None)
            .into_iter()
            .any(|k| self.is_plain(k) && k != new);
        if !held_elsewhere {
            return true;
        }
        let Geo::Circle(centre) = centre else {
            return false;
        };
        let lin = self.linear_tolerance();
        let mut budget: i32 = 3;
        let mut centred = false;
        for k in self.active_on(circle, None) {
            if k == new {
                continue;
            }
            let on_centre = self.code_of(k) == Some(code::POINT_POINT)
                && self.zero_value(k)
                && match (self.geometry(k, 0), self.geometry(k, 1)) {
                    (Some((_, Geo::Point(p1))), Some((_, Geo::Point(p2)))) => {
                        p1.minus(centre).len() < lin && p2.minus(centre).len() < lin
                    }
                    _ => false,
                };
            if on_centre {
                if !centred {
                    centred = true;
                    budget -= 2;
                }
                continue;
            }
            budget -= 1;
            if budget == 0 {
                break;
            }
        }
        budget > 0
    }

    /// A line-circle tangency is free when neither the circle body nor the tangent-point
    /// body is grounded and the circle is loose: none of its neighbours whose constraints
    /// stay around the circle (see [`Self::split_neighbours`]) is grounded; at most two
    /// reach beyond, each joined to the circle by a single constraint that is a tangency
    /// (giving that tangency's line) or a point on the circle whose point has exactly one
    /// zero undriven point-line distance (giving that distance's line); and those lines
    /// are not exactly two parallel lines.
    fn tangency_to_loose_circle(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::TANGENT_LINE_CIRCLE) {
            return false;
        }
        let Some(circle) = self.geometry_body(new, 1) else {
            return false;
        };
        let tangent_point = self.geometry_body(new, 2);
        if self.grounded_body(circle) || tangent_point.is_some_and(|t| self.grounded_body(t)) {
            return false;
        }
        let (inner, outer) = self.split_neighbours(circle);
        if inner.iter().any(|&n| self.grounded_body(n)) || outer.len() > 2 {
            return false;
        }
        let mut lines: Vec<V2<f64>> = Vec::new();
        for &n in &outer {
            let joins = self.active_on(n, Some(circle));
            if joins.len() > 1 {
                return false;
            }
            let Some(&k) = joins.first() else {
                return false;
            };
            let line = match self.code_of(k) {
                Some(code::TANGENT_LINE_CIRCLE) => self.geometry(k, 0),
                Some(code::POINT_ON_CIRCLE) => {
                    let held: Vec<usize> = self
                        .active_on(n, None)
                        .into_iter()
                        .filter(|&j| {
                            self.code_of(j) == Some(code::POINT_LINE)
                                && self.zero_value(j)
                                && !self.is_driven(j)
                        })
                        .collect();
                    let [only] = held[..] else {
                        return false;
                    };
                    self.geometry(only, 1)
                }
                _ => return false,
            };
            let Some((_, d)) = line.and_then(|(_, g)| Self::line_of(g)) else {
                return false;
            };
            lines.push(d);
        }
        !(lines.len() == 2 && parallel(lines[0], lines[1], self.angular_tolerance()))
    }

    /// An undriven point-point distance of non-zero value (at least the linear tolerance
    /// in magnitude) is free when its bodies are also joined by a point on a circle,
    /// neither is grounded, and the second body (the circle's side) is loose: none of its
    /// neighbours whose constraints stay around it is grounded, and at most two reach
    /// beyond, each joined to it by a single constraint that is a point on a circle.
    fn distance_to_point_on_loose_circle(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::POINT_POINT)
            || self.value_of(new).abs() < self.linear_tolerance()
            || self.is_driven(new)
        {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        let on_circle = self
            .active_on(a, Some(b))
            .into_iter()
            .any(|k| self.code_of(k) == Some(code::POINT_ON_CIRCLE));
        if !on_circle || self.grounded_body(b) || self.grounded_body(a) {
            return false;
        }
        let (inner, outer) = self.split_neighbours(b);
        if inner.iter().any(|&n| self.grounded_body(n)) || outer.len() > 2 {
            return false;
        }
        outer.iter().all(|&n| {
            let joins = self.active_on(n, Some(b));
            joins.len() <= 1
                && joins
                    .first()
                    .is_some_and(|&k| self.code_of(k) == Some(code::POINT_ON_CIRCLE))
        })
    }

    /// A circle symmetry is free when either circle has a free radius (see
    /// [`Self::free_radius_circle`]).
    fn symmetric_circle_free_radius(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::SYMMETRIC_CIRCLES) {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        self.free_radius_circle(a, new) || self.free_radius_circle(b, new)
    }

    /// Whether circle body `body` of constraint `sym` has a free radius: the radius is a
    /// variable, and every other constraint placing a circle on the body that is plain or
    /// undriven is a point on the circle whose point body has no other constraint that is
    /// plain and undriven.
    fn free_radius_circle(&self, body: usize, sym: usize) -> bool {
        if !self.is_radius_variable(body) {
            return false;
        }
        for k in self.active_on(body, None) {
            if k == sym {
                continue;
            }
            let places_circle = self
                .constraint(k)
                .is_some_and(|c| matches!(self.geometry_on(c, body), Geo::Circle(_)));
            if !places_circle || !(self.is_plain(k) || !self.is_driven(k)) {
                continue;
            }
            if self.code_of(k) != Some(code::POINT_ON_CIRCLE) {
                return false;
            }
            let Some(point) = self.other_of(k, body) else {
                continue;
            };
            if self
                .active_on(point, None)
                .into_iter()
                .any(|j| j != k && self.is_plain(j) && !self.is_driven(j))
            {
                return false;
            }
        }
        true
    }
}

// ------------------------------------------------------------- the orientation graph

impl ConstraintSystem {
    /// Whether the orientations of bodies `a` and `b` are already tied through a chain of
    /// bodies whose relative orientation is locked.
    ///
    /// The bodies within five steps of `a` (a step joins two bodies sharing any
    /// constraint, active or not, helper bodies included; found breadth first, each body's
    /// partners in the order they first joined it) are numbered in the order found,
    /// helper bodies left out. Two numbered bodies are linked by each active angle or
    /// line-line distance between them (in the order of [`Self::numbered_constraints`]),
    /// and two line bodies are linked when exactly two incidences pair them: each zero
    /// point-line distance among the numbered bodies puts its line body on its point
    /// body's list (a line whose distances do not all lie on one line keeps only those
    /// colinear with its first), and every pair of lines on one point's list counts one
    /// incidence. A greedy walk then starts at `a` (see [`orientation_walk`]): with
    /// `closed` the walk must close a loop of at least three bodies back onto `a` with
    /// `b` on it; without, a walk that ends open also counts when it passes through at
    /// least three bodies, `a` and `b` among them.
    fn orientation_tied(&self, a: usize, b: usize, closed: bool) -> bool {
        let reached = self.within_steps(a, 5);
        let users = self.bodies.len();
        let mut index: Vec<Option<usize>> = vec![None; users + self.helpers.len()];
        let mut n = 0;
        for &body in &reached {
            if body < users {
                index[body] = Some(n);
                n += 1;
            }
        }
        let mut adj: Vec<Vec<usize>> = vec![Vec::new(); n];
        let numbered: Vec<(usize, usize, usize)> = self
            .numbered_constraints()
            .into_iter()
            .filter_map(|k| {
                let i = index.get(self.geometry_body(k, 0)?).copied().flatten()?;
                let j = index.get(self.geometry_body(k, 1)?).copied().flatten()?;
                Some((k, i, j))
            })
            .collect();
        for &(k, i, j) in &numbered {
            if matches!(self.code_of(k), Some(code::ANGLE | code::LINE_LINE)) {
                adj[i].push(j);
                adj[j].push(i);
            }
        }
        let lin = self.linear_tolerance();
        let ang = self.angular_tolerance();
        let mut first_line: Vec<Option<(V2<f64>, V2<f64>)>> = vec![None; n];
        let mut lines_of: Vec<Vec<usize>> = vec![Vec::new(); n];
        for &(k, p, l) in &numbered {
            if self.code_of(k) != Some(code::POINT_LINE) || !self.zero_value(k) {
                continue;
            }
            let Some(line) = self.geometry(k, 1).and_then(|(_, g)| Self::line_of(g)) else {
                continue;
            };
            match first_line[l] {
                None => first_line[l] = Some(line),
                Some(reference) => {
                    if !body_kinds::colinear(line, reference, lin, ang) {
                        continue;
                    }
                }
            }
            lines_of[p].push(l);
        }
        let mut count = vec![vec![0u32; n]; n];
        for lines in &lines_of {
            if lines.len() <= 1 {
                continue;
            }
            for x in 0..lines.len() {
                for y in x + 1..lines.len() {
                    count[lines[x]][lines[y]] += 1;
                    count[lines[y]][lines[x]] += 1;
                }
            }
        }
        for i in 0..n {
            for j in i + 1..n {
                if count[i][j] == 2 {
                    adj[i].push(j);
                    adj[j].push(i);
                }
            }
        }
        let (Some(ia), ib) = (
            index.get(a).copied().flatten(),
            index.get(b).copied().flatten(),
        ) else {
            return false;
        };
        let (path, looped) = orientation_walk(&adj, ia);
        (!closed || looped)
            && path.len() > 2
            && path.contains(&ia)
            && ib.is_some_and(|ib| path.contains(&ib))
    }

    /// The bodies within `depth` steps of `start`, breadth first, `start` first: a step
    /// joins two bodies sharing a constraint (active or not) or a group child, each
    /// body's partners taken in the order they first joined it.
    fn within_steps(&self, start: usize, depth: usize) -> Vec<usize> {
        let total = self.bodies.len() + self.helpers.len();
        let mut pairs: Vec<(usize, usize)> = Vec::new();
        let mut join = |x: usize, y: usize| {
            if x != y && x < total && y < total {
                pairs.push((x, y));
            }
        };
        let children: Vec<Constraint2D> =
            self.group_children().into_iter().map(|(_, c)| c).collect();
        for c in self
            .constraints
            .iter()
            .map(|(_, c)| c)
            .chain(children.iter())
        {
            for x in c.bodies() {
                if let Some(y) = Self::other_body(c, x) {
                    join(x, y);
                }
            }
        }
        let mut partners: Vec<Vec<usize>> = vec![Vec::new(); total];
        for (x, y) in pairs {
            if !partners[x].contains(&y) {
                partners[x].push(y);
            }
            if !partners[y].contains(&x) {
                partners[y].push(x);
            }
        }
        let mut level: Vec<Option<usize>> = vec![None; total];
        let mut out = vec![start];
        if start >= total {
            return out;
        }
        level[start] = Some(0);
        let mut queue = std::collections::VecDeque::from([start]);
        while let Some(cur) = queue.pop_front() {
            let lv = level[cur].unwrap_or(0);
            if lv == depth {
                break;
            }
            for &nb in &partners[cur] {
                if level[nb].is_none() {
                    level[nb] = Some(lv + 1);
                    queue.push_back(nb);
                    out.push(nb);
                }
            }
        }
        out
    }

    /// The active constraints between user bodies, each pair of bodies once: for every
    /// body in order, its partners in the order they first joined it, those created
    /// before it (lower id) giving their constraints in creation order.
    fn numbered_constraints(&self) -> Vec<usize> {
        let mut out = Vec::new();
        for body in 0..self.bodies.len() {
            for o in self.neighbours(body, false) {
                if o >= self.bodies.len() || self.bodies[o].id >= self.bodies[body].id {
                    continue;
                }
                for (h, c) in &self.constraints {
                    if h.active
                        && c.bodies().contains(&body)
                        && Self::other_body(c, body) == Some(o)
                        && !out.contains(&h.id)
                    {
                        out.push(h.id);
                    }
                }
            }
        }
        out
    }
}

/// The greedy walk of [`ConstraintSystem::orientation_tied`] over adjacency lists `adj`
/// from `start`: at each body the first neighbour already visited (other than the body
/// just left) closes the walk, otherwise the first unvisited neighbour is taken; the walk
/// also ends where neither exists. Returns the bodies read back from the last one to its
/// first earlier occurrence (a loop, flagged true) or to the start, and the flag.
fn orientation_walk(adj: &[Vec<usize>], start: usize) -> (Vec<usize>, bool) {
    let mut visited = vec![false; adj.len()];
    let mut path = vec![start];
    let mut v = start;
    let mut parent: Option<usize> = None;
    loop {
        visited[v] = true;
        if adj[v].is_empty() {
            break;
        }
        if let Some(&w) = adj[v].iter().find(|&&w| visited[w] && Some(w) != parent) {
            path.push(w);
            break;
        }
        let Some(&w) = adj[v].iter().find(|&&w| !visited[w]) else {
            break;
        };
        path.push(w);
        parent = Some(v);
        v = w;
    }
    let last = path[path.len() - 1];
    let mut out = vec![last];
    for &p in path[..path.len() - 1].iter().rev() {
        out.push(p);
        if p == last {
            return (out, true);
        }
    }
    (out, false)
}

// ------------------------------------------------------------ angles and signed offsets

impl ConstraintSystem {
    /// An angle constraint is implied when its two bodies are lines that each hold two
    /// points tied by coincidences to one common body (see
    /// [`Self::symmetry_right_angle`]), when circles tangent on both sides of an axis imply it (see
    /// [`Self::tangent_symmetry_angle`]), or when the orientations of its bodies are
    /// [`Self::tangent_triangle_angle`]), or when the orientations of its bodies are
    /// already tied in a closed loop (see [`Self::orientation_tied`]).
    fn angle_implied(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::ANGLE) {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        self.lines_meet_at_common_point(a, b)
            || self.symmetry_right_angle(new)
            || self.tangent_symmetry_angle(new)
            || self.orientation_tied(a, b, true)
    }

    /// Whether bodies `a` and `b` each hold exactly two points (see
    /// [`Self::held_points`]) and the first body, in order, that a plain coincidence joins
    /// to both points held on `a` is also joined by plain coincidences to both points held
    /// on `b`.
    fn lines_meet_at_common_point(&self, a: usize, b: usize) -> bool {
        let on_a: Vec<usize> = self.held_points(a).into_iter().collect();
        if on_a.len() != 2 {
            return false;
        }
        let on_b: Vec<usize> = self.held_points(b).into_iter().collect();
        if on_b.len() != 2 || on_a[0] == on_a[1] {
            return false;
        }
        let links = self.links();
        let first = self.coincident_neighbours(&links, on_a[0]);
        if first.is_empty() {
            return false;
        }
        let second = self.coincident_neighbours(&links, on_a[1]);
        if second.is_empty() {
            return false;
        }
        let Some(&common) = first.iter().find(|x| second.contains(x)) else {
            return false;
        };
        on_b[0] != on_b[1]
            && self
                .coincident_neighbours(&links, on_b[0])
                .contains(&common)
            && self
                .coincident_neighbours(&links, on_b[1])
                .contains(&common)
    }

    /// A plain, undriven signed point-line distance is implied when its point body has
    /// another plain, undriven signed point-line distance of the same value (within the
    /// linear tolerance, inclusive) to a parallel line, and the orientations of the two
    /// lines are tied (see [`Self::orientation_tied`], an open walk allowed). Only the
    /// first such distance in order is looked at.
    fn repeated_signed_point_line(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::SIGNED_POINT_LINE)
            || !self.is_plain(new)
            || self.is_driven(new)
        {
            return false;
        }
        let (Some(point), Some((line, g))) = (self.geometry_body(new, 0), self.geometry(new, 1))
        else {
            return false;
        };
        let Some((_, d)) = Self::line_of(g) else {
            return false;
        };
        let lin = self.linear_tolerance();
        let ang = self.angular_tolerance();
        for k in self.active_on(point, None) {
            if k == new
                || self.code_of(k) != Some(code::SIGNED_POINT_LINE)
                || !self.is_plain(k)
                || self.is_driven(k)
                || (self.value_of(new) - self.value_of(k)).abs() > lin
            {
                continue;
            }
            let Some((other_line, gk)) = self.geometry(k, 1) else {
                continue;
            };
            let Some((_, dk)) = Self::line_of(gk) else {
                continue;
            };
            if parallel(d, dk, ang) {
                return self.orientation_tied(line, other_line, false);
            }
        }
        false
    }
}

// ------------------------------------------------------- symmetry and tangent-circle angles

impl ConstraintSystem {
    /// A plain angle whose value is within the linear tolerance of a quarter turn in
    /// magnitude is implied when:
    /// - each of its bodies `a` and `b` holds exactly two points (see
    ///   [`Self::held_points`]), `p1` before `p2` on `a` and `q1` before `q2` on `b`;
    /// - the edge between `q1` and `q2` (see [`Links`]) carries a symmetry of two points;
    ///   the first one gives the axis body (its third geometry's);
    /// - the first body plainly coincident with `q1` that is also plainly coincident with
    ///   `q2` (see [`Self::coincident_neighbours`]) is a helper body standing for at least
    ///   one body; the last of them gives a coincidence cluster (see
    ///   [`Self::coincidence_component`]);
    /// - one of `p1`, `p2` is in that cluster and the other plainly coincident with the
    ///   axis body.
    ///
    /// The angle's line then lies along the symmetry axis of the other line's two points.
    fn symmetry_right_angle(&self, new: usize) -> bool {
        if !self.is_plain(new) || self.code_of(new) != Some(code::ANGLE) {
            return false;
        }
        let off = (self.value_of(new).abs() - std::f64::consts::FRAC_PI_2).abs();
        if off.is_nan() || off >= self.linear_tolerance() {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        let on_a: Vec<usize> = self.held_points(a).into_iter().collect();
        if on_a.len() != 2 {
            return false;
        }
        let on_b: Vec<usize> = self.held_points(b).into_iter().collect();
        if on_b.len() != 2 {
            return false;
        }
        let (p1, p2, q1, q2) = (on_a[0], on_a[1], on_b[0], on_b[1]);
        let links = self.links();
        let Some(edge) = links.edge(q1, q2) else {
            return false;
        };
        let Some(&sym) = edge
            .iter()
            .find(|&&k| body_kinds::type_code(&links.all[k].c) == Some(code::SYMMETRIC_POINTS))
        else {
            return false;
        };
        let n1 = self.coincident_neighbours(&links, q1);
        if n1.is_empty() {
            return false;
        }
        let n2 = self.coincident_neighbours(&links, q2);
        if n2.is_empty() {
            return false;
        }
        let Some(&x) = n1.iter().find(|x| n2.contains(x)) else {
            return false;
        };
        if !self.helper_body(x) {
            return false;
        }
        let Some(m) = self.last_stood_for(x) else {
            return false;
        };
        let mut cluster = Vec::new();
        self.coincidence_component(&links, m, &mut cluster);
        let Some(&(axis, _)) = self.geometries(&links.all[sym].c).get(2) else {
            return false;
        };
        let on_axis = self.coincident_neighbours(&links, axis);
        (cluster.contains(&p1) && on_axis.contains(&p2))
            || (cluster.contains(&p2) && on_axis.contains(&p1))
    }

    /// The last body helper body `x` stands for, at its global index.
    fn last_stood_for(&self, x: usize) -> Option<usize> {
        let h = self.helpers.get(x.checked_sub(self.bodies.len())?)?;
        self.global_body(*h.stands_for.last()?)
    }

    /// Adds to `out` body `x` and, recursively, every body plainly coincident with it (see
    /// [`Self::coincident_neighbours`]), depth first; helper bodies are neither added nor
    /// passed through.
    fn coincidence_component(&self, links: &Links, x: usize, out: &mut Vec<usize>) {
        if self.helper_body(x) || out.contains(&x) {
            return;
        }
        out.push(x);
        for n in self.coincident_neighbours(links, x) {
            self.coincidence_component(links, n, out);
        }
    }

    /// An angle between two line bodies `a` and `b` is implied by circles tangent to both
    /// sides of a symmetry axis.
    ///
    /// A line *has a tangent pair* when exactly two distinct circles are tangent to it
    /// (see [`Self::tangent_circles`]); then exactly one other line must be tangent to both
    /// (see [`Self::common_tangent_lines`]), its *partner*, and exactly one line body must
    /// pass through both circles' centre points (see [`Self::lines_through_centres`]),
    /// else the angle is not implied. That line is the axis; `a`'s pair gives it, `b`'s
    /// only when `a` has no pair.
    ///
    /// - With a pair on one side only: implied when the other body is the axis and the
    ///   partner's orientation reaches the axis (see [`Self::orientation_reaches`]).
    /// - With pairs on both sides, the circles of `a`'s pair must be concentric with those
    ///   of `b`'s, first with first and second with second, else crosswise (see
    ///   [`Self::concentric`]); otherwise not implied. When the two pairs are the same
    ///   circles in that order, implied when the orientation of `a`, else of `b`, reaches
    ///   the axis (one fixed-orientation mark shared by both walks). Otherwise implied when
    ///   zero parallels (see [`Self::zero_parallel`]) tie `a` to the axis and `b`'s
    ///   partner to `a`; or `b` to the axis and `a`'s partner to `b`; or `a`'s partner to
    ///   the axis and to `b`'s partner or to `b`; or `b`'s partner to the axis and `a`'s
    ///   partner to it or it to `a`.
    fn tangent_symmetry_angle(&self, new: usize) -> bool {
        if self.code_of(new) != Some(code::ANGLE) {
            return false;
        }
        let (Some(a), Some(b)) = (self.geometry_body(new, 0), self.geometry_body(new, 1)) else {
            return false;
        };
        if self.body_kind(a) != BodyKind::Line || self.body_kind(b) != BodyKind::Line {
            return false;
        }
        let links = self.links();
        let mut axis: Option<usize> = None;
        let mut side_a: Option<(usize, usize, usize)> = None;
        let ca = self.tangent_circles(&links, a);
        if ca.len() == 2 {
            let t = self.common_tangent_lines(ca[0], ca[1]);
            if t.len() != 2 {
                return false;
            }
            let partner = if t[0] == a { t[1] } else { t[0] };
            let r = self.lines_through_centres(
                &links,
                self.centre_point(ca[0]),
                self.centre_point(ca[1]),
            );
            if r.len() != 1 || self.body_kind(r[0]) != BodyKind::Line {
                return false;
            }
            axis = Some(r[0]);
            side_a = Some((ca[0], ca[1], partner));
        }
        let mut side_b: Option<(usize, usize, usize)> = None;
        let cb = self.tangent_circles(&links, b);
        if cb.len() == 2 {
            let t = self.common_tangent_lines(cb[0], cb[1]);
            if t.len() != 2 {
                return false;
            }
            let partner = if t[0] == b { t[1] } else { t[0] };
            if axis.is_none() {
                let r = self.lines_through_centres(
                    &links,
                    self.centre_point(cb[0]),
                    self.centre_point(cb[1]),
                );
                if r.len() != 1 || self.body_kind(r[0]) != BodyKind::Line {
                    return false;
                }
                axis = Some(r[0]);
            }
            side_b = Some((cb[0], cb[1], partner));
        }
        let Some(m) = axis else {
            return false;
        };
        let (Some((a1, a2, oa)), Some((b1, b2, ob))) = (side_a, side_b) else {
            let mut mark = false;
            if b == m {
                return side_a.is_some_and(|(_, _, oa)| {
                    self.orientation_reaches(
                        &links,
                        oa,
                        Some(m),
                        &mut BTreeSet::new(),
                        0,
                        &mut mark,
                    )
                });
            }
            if a == m {
                return side_b.is_some_and(|(_, _, ob)| {
                    self.orientation_reaches(
                        &links,
                        ob,
                        Some(m),
                        &mut BTreeSet::new(),
                        0,
                        &mut mark,
                    )
                });
            }
            return false;
        };
        let (x, y) = if self.concentric(&links, a1, b1) && self.concentric(&links, a2, b2) {
            (b1, b2)
        } else if self.concentric(&links, a1, b2) && self.concentric(&links, a2, b1) {
            (b2, b1)
        } else {
            return false;
        };
        if a1 == x && a2 == y {
            let mut mark = false;
            return self.orientation_reaches(
                &links,
                a,
                Some(m),
                &mut BTreeSet::new(),
                0,
                &mut mark,
            ) || self.orientation_reaches(
                &links,
                b,
                Some(m),
                &mut BTreeSet::new(),
                0,
                &mut mark,
            );
        }
        let e = |p: usize, q: usize| self.zero_parallel(p, q);
        (e(a, m) && e(ob, a))
            || (e(b, m) && e(oa, b))
            || (e(oa, m) && (e(oa, ob) || e(oa, b)))
            || (e(ob, m) && (e(oa, ob) || e(ob, a)))
    }

    /// The circle bodies tangent to line body `l` by its line-circle tangencies, in order,
    /// a circle left out when its centre point (see [`Self::centre_point`]) is that of a
    /// circle already listed or in its coincidence cluster (see
    /// [`Self::coincident_points`]). A circle without a centre point is never left out.
    fn tangent_circles(&self, links: &Links, l: usize) -> Vec<usize> {
        if self.body_kind(l) != BodyKind::Line {
            return Vec::new();
        }
        let mut out: Vec<usize> = Vec::new();
        for t in self.active_on(l, None) {
            if self.code_of(t) != Some(code::TANGENT_LINE_CIRCLE) {
                continue;
            }
            let Some(c) = self.other_of(t, l) else {
                continue;
            };
            if self.body_kind(c) != BodyKind::Circle {
                continue;
            }
            let dup = out.iter().any(|&x| {
                self.centre_point(c).is_some_and(|p| {
                    self.centre_point(x)
                        .is_some_and(|q| self.coincident_points(links, p).contains(&q))
                })
            });
            if !dup {
                out.push(c);
            }
        }
        out
    }

    /// The line bodies tangent to both circle bodies `c1` and `c2` by line-circle
    /// tangencies, each once, in the order of `c1`'s tangencies.
    fn common_tangent_lines(&self, c1: usize, c2: usize) -> Vec<usize> {
        let mut out = Vec::new();
        for t in self.active_on(c1, None) {
            if self.code_of(t) != Some(code::TANGENT_LINE_CIRCLE) {
                continue;
            }
            let Some(l) = self.other_of(t, c1) else {
                continue;
            };
            let both = self.active_on(l, None).into_iter().any(|t2| {
                t2 != t
                    && self.code_of(t2) == Some(code::TANGENT_LINE_CIRCLE)
                    && self.other_of(t2, l) == Some(c2)
            });
            if both && !out.contains(&l) {
                out.push(l);
            }
        }
        out
    }

    /// The centre point of circle body `c`: the point body of the first plain point-point
    /// distance on `c` whose value is zero and whose point is at the circle's centre
    /// (within the linear tolerance, inclusive). The centre is that of the first circle a
    /// constraint places on `c`.
    fn centre_point(&self, c: usize) -> Option<usize> {
        if self.body_kind(c) != BodyKind::Circle {
            return None;
        }
        let cons = self.active_on(c, None);
        let centre = cons.iter().find_map(|&k| match self.constraint(k) {
            Some(con) => match self.geometry_on(con, c) {
                Geo::Circle(m) => Some(m),
                _ => None,
            },
            None => None,
        })?;
        let lin = self.linear_tolerance();
        cons.into_iter().find_map(|k| {
            let o = self.other_of(k, c)?;
            if self.body_kind(o) != BodyKind::Point {
                return None;
            }
            let Geo::Point(p) = self.geometry_on(self.constraint(k)?, o) else {
                return None;
            };
            (self.code_of(k) == Some(code::POINT_POINT)
                && self.is_plain(k)
                && self.zero_value(k)
                && body_kinds::same_point(p, centre, lin))
            .then_some(o)
        })
    }

    /// Point body `p` and its coincidence cluster (see [`Self::coincidence_cluster`]):
    /// the cluster first, `p` last.
    fn coincident_points(&self, links: &Links, p: usize) -> Vec<usize> {
        let mut out = Vec::new();
        self.coincidence_cluster(links, p, &mut Vec::new(), &mut None, &mut out);
        out.push(p);
        out
    }

    /// The point bodies tied to `p` by coincidences of points (active or not, plain or
    /// not), depth first over the edges in order (see [`Links`]), each once. The first
    /// coincidence met sets the reference position; a later one whose point on the body
    /// walked from is elsewhere (beyond the linear tolerance) is passed over. Bodies of
    /// other kinds are walked through but not listed.
    fn coincidence_cluster(
        &self,
        links: &Links,
        p: usize,
        visited: &mut Vec<usize>,
        reference: &mut Option<V2<f64>>,
        out: &mut Vec<usize>,
    ) {
        visited.push(p);
        let lin = self.linear_tolerance();
        for (o, ks) in links.edges(p) {
            for &k in ks {
                let l = &links.all[k];
                if body_kinds::type_code(&l.c) != Some(code::COINCIDENT) {
                    continue;
                }
                let Geo::Point(g) = self.geometry_on(&l.c, p) else {
                    continue;
                };
                match *reference {
                    None => *reference = Some(g),
                    Some(r) if !body_kinds::same_point(g, r, lin) => continue,
                    Some(_) => {}
                }
                if visited.contains(o) {
                    continue;
                }
                if self.body_kind(*o) == BodyKind::Point && !out.contains(o) {
                    out.push(*o);
                }
                self.coincidence_cluster(links, *o, visited, reference, out);
            }
        }
    }

    /// Whether circle bodies `c1` and `c2` are concentric: `c2`'s centre point is `c1`'s
    /// or in its coincidence cluster (see [`Self::coincident_points`]). Not when `c1` has
    /// no centre point.
    fn concentric(&self, links: &Links, c1: usize, c2: usize) -> bool {
        let Some(p) = self.centre_point(c1) else {
            return false;
        };
        let q = self.centre_point(c2);
        q.is_some_and(|q| self.coincident_points(links, p).contains(&q))
    }

    /// The line bodies passing through two points: for each point of `p`'s coincidence
    /// cluster and each of `q`'s (see [`Self::coincident_points`]), each line body that a
    /// zero point-line distance (exactly zero, undriven or driven by a constant) holds
    /// the first point on, and another such distance holds the second point on at a
    /// different position (beyond the linear tolerance). Each line once, in order found.
    /// None when either point is missing.
    fn lines_through_centres(
        &self,
        links: &Links,
        p: Option<usize>,
        q: Option<usize>,
    ) -> Vec<usize> {
        let (Some(p), Some(q)) = (p, q) else {
            return Vec::new();
        };
        let lin = self.linear_tolerance();
        let s1 = self.coincident_points(links, p);
        let s2 = self.coincident_points(links, q);
        let mut out = Vec::new();
        for &pp in &s1 {
            let held = self.active_on(pp, None);
            for &qq in &s2 {
                for &k in &held {
                    if !self.exact_zero_on_line(k) {
                        continue;
                    }
                    let Some(Geo::Point(gp)) = self.constraint(k).map(|c| self.geometry_on(c, pp))
                    else {
                        continue;
                    };
                    let Some(l) = self.other_of(k, pp) else {
                        continue;
                    };
                    if self.body_kind(l) != BodyKind::Line {
                        continue;
                    }
                    for k2 in self.active_on(l, Some(qq)) {
                        if !self.exact_zero_on_line(k2) {
                            continue;
                        }
                        let Some(Geo::Point(gq)) =
                            self.constraint(k2).map(|c| self.geometry_on(c, qq))
                        else {
                            continue;
                        };
                        if !body_kinds::same_point(gp, gq, lin) && !out.contains(&l) {
                            out.push(l);
                        }
                    }
                }
            }
        }
        out
    }

    /// Whether constraint `id` is a point-line distance of exactly zero (whatever its
    /// mode), undriven or driven by a variable counting as a constant.
    fn exact_zero_on_line(&self, id: usize) -> bool {
        self.code_of(id) == Some(code::POINT_LINE)
            && self.value_of(id) == 0.0
            && self.undriven_or_constant(id)
    }

    /// Whether no dimension variable drives constraint `id`, or the one that does counts
    /// as a constant.
    fn undriven_or_constant(&self, id: usize) -> bool {
        use Constraint2D as C;
        let own = match self.constraint(id) {
            Some(
                C::PointPointVarDistance { var, .. }
                | C::PointLineVarDistance { var, .. }
                | C::SignedPointLineVarDistance { var, .. }
                | C::CircleVarDistance { var, .. }
                | C::OffsetCirclesVar { var, .. },
            ) => Some(*var),
            _ => None,
        };
        self.dimension_variable(id)
            .or(own)
            .is_none_or(|d| self.dim_constant(d))
    }

    /// Whether bodies `x` and `y` are joined by a plain angle of exactly zero, undriven or
    /// driven by a variable counting as a constant.
    fn zero_parallel(&self, x: usize, y: usize) -> bool {
        self.active_on(x, Some(y)).into_iter().any(|k| {
            self.code_of(k) == Some(code::ANGLE)
                && self.is_plain(k)
                && self.undriven_or_constant(k)
                && self.value_of(k) == 0.0
        })
    }

    /// Whether body `x`'s orientation reaches `target` (or, with none, any body of fixed
    /// orientation) along a chain of angles: a depth-first walk over the edges in order
    /// (see [`Links`]), at most ten steps deep, never back onto a body in `seen`. An edge
    /// is followed when it carries a plain, undriven, active, met angle (a constraint, a
    /// piece or a group's child). Reaching a body of fixed orientation (see
    /// [`Self::fixed_orientation`]) sets `mark`; from then on, every edge followed either
    /// reaches the target or starts a fresh search from the target (with a fresh mark and
    /// `x` freed for it) for any fixed-orientation body. A fixed-orientation body reached
    /// also continues the walk from every other fixed-orientation body, in creation
    /// order.
    fn orientation_reaches(
        &self,
        links: &Links,
        x: usize,
        target: Option<usize>,
        seen: &mut BTreeSet<usize>,
        depth: u32,
        mark: &mut bool,
    ) -> bool {
        if depth > 10 {
            return false;
        }
        seen.insert(x);
        for (o, ks) in links.edges(x) {
            let o = *o;
            if seen.contains(&o) {
                continue;
            }
            let angle = ks.iter().any(|&k| {
                let l = &links.all[k];
                body_kinds::type_code(&l.c) == Some(code::ANGLE)
                    && self.link_mode(l) == 0
                    && !self.link_driven(l)
                    && self.link_active(l)
                    && self.link_met(l)
            });
            if !angle {
                continue;
            }
            let fixed = self.fixed_orientation(o);
            if fixed {
                *mark = true;
            }
            if Some(o) == target {
                return true;
            }
            if *mark {
                let Some(t) = target else {
                    return true;
                };
                seen.remove(&x);
                let mut fresh = false;
                if self.orientation_reaches(links, t, None, seen, depth + 1, &mut fresh) {
                    return true;
                }
                seen.insert(x);
            }
            let mut next = vec![o];
            if fixed {
                next.extend(
                    self.bodies_by_birth()
                        .into_iter()
                        .filter(|&b| b != o && self.fixed_orientation(b)),
                );
            }
            for v in next {
                if self.orientation_reaches(links, v, target, seen, depth + 1, mark) {
                    return true;
                }
            }
        }
        false
    }

    /// Whether `body` (a user or helper body) has no rotational freedom: grounded,
    /// externally driven or rotation-locked.
    fn fixed_orientation(&self, body: usize) -> bool {
        self.any_body(body).state().rotation_dof == 0
    }

    /// Every user and helper body (global index) in creation order.
    fn bodies_by_birth(&self) -> Vec<usize> {
        let users = self.bodies.len();
        let mut all: Vec<(u64, usize)> = self
            .body_births
            .iter()
            .enumerate()
            .map(|(i, &t)| (t, i))
            .chain(
                self.helpers
                    .iter()
                    .enumerate()
                    .map(|(i, h)| (h.born, users + i)),
            )
            .collect();
        all.sort_unstable();
        all.into_iter().map(|(_, b)| b).collect()
    }
}

#[cfg(test)]
mod tests {
    //! A hit and a miss for each quick check, and the outcomes they lead to.

    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    use super::*;
    use crate::constraints::{BodyPair, Local};
    use crate::geom::HostCurve;
    use crate::rigid::RigidBody;
    use crate::system::ConstraintStatus;

    type Xy = (f64, f64);

    /// Bodies at `at` (unturned), body 0 grounded, tolerances 1e-6.
    fn system(at: &[Xy]) -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        for (i, &(x, y)) in at.iter().enumerate() {
            s.add_body(RigidBody::new(i, x, y, 0.0));
        }
        s.set_grounded(0, true).unwrap();
        s.set_tolerances(1e-6, 1e-6);
        s
    }

    /// `n` bodies at the origin, body 0 grounded.
    fn bodies(n: usize) -> ConstraintSystem {
        system(&vec![(0.0, 0.0); n])
    }

    fn pair(a: usize, b: usize) -> BodyPair {
        BodyPair {
            body_a: Some(a),
            body_b: Some(b),
        }
    }

    /// World point `p` in body `b`'s frame.
    fn at(s: &ConstraintSystem, b: usize, p: Xy) -> Local {
        let o = s.body(b).unwrap();
        Local::pt(p.0 - o.x, p.1 - o.y)
    }

    fn add(s: &mut ConstraintSystem, c: Constraint2D) -> usize {
        s.add_constraint(c).unwrap().id
    }

    /// Point `p` of body `pb` held on the line through `o` along `d` of body `lb`.
    fn on_line(s: &mut ConstraintSystem, pb: usize, p: Xy, lb: usize, o: Xy, d: Xy) -> usize {
        let c = Constraint2D::PointOnLine {
            geom: pair(pb, lb),
            point: at(s, pb, p),
            line1: at(s, lb, o),
            line2: at(s, lb, (o.0 + d.0, o.1 + d.1)),
        };
        add(s, c)
    }

    /// Point-point distance `v` from `pa` on `a` to `pb` on `b`.
    fn distance(s: &mut ConstraintSystem, a: usize, pa: Xy, b: usize, pb: Xy, v: f64) -> usize {
        let c = Constraint2D::PointPointDistance {
            geom: pair(a, b),
            local1: at(s, a, pa),
            local2: at(s, b, pb),
            value: v,
            signed: false,
            dir: Local::dir(pb.0 - pa.0, pb.1 - pa.1),
        };
        add(s, c)
    }

    /// Angle `v` from direction `d1` of `a` to `d2` of `b`.
    fn angle(s: &mut ConstraintSystem, a: usize, d1: Xy, b: usize, d2: Xy, v: f64) -> usize {
        let c = Constraint2D::DirectionAngle {
            geom: pair(a, b),
            dir1: Local::dir(d1.0, d1.1),
            dir2: Local::dir(d2.0, d2.1),
            value: v,
        };
        add(s, c)
    }

    /// `a` parallel to `b`, both along x.
    fn parallel(s: &mut ConstraintSystem, a: usize, b: usize) -> usize {
        let c = Constraint2D::Parallel {
            geom: pair(a, b),
            dir1: Local::dir(1.0, 0.0),
            dir2: Local::dir(1.0, 0.0),
        };
        add(s, c)
    }

    /// The line through `o` along `d` on `lb` tangent to circle body `cb` of radius `r`.
    fn tangent(s: &mut ConstraintSystem, lb: usize, o: Xy, d: Xy, cb: usize, r: f64) -> usize {
        s.set_radius(cb, r).unwrap();
        let c = Constraint2D::TangentLineCircle {
            geom: pair(lb, cb),
            line1: at(s, lb, o),
            line2: at(s, lb, (o.0 + d.0, o.1 + d.1)),
            gap: 0.0,
            tangent_point: None,
            con_type: 0,
            mode: 0,
        };
        add(s, c)
    }

    /// Signed distance `v` from `p` on `pb` to the line through `o` along `d` on `lb`.
    fn signed_point_line(
        s: &mut ConstraintSystem,
        pb: usize,
        p: Xy,
        lb: usize,
        o: Xy,
        d: Xy,
        v: f64,
    ) -> usize {
        let c = Constraint2D::SignedPointLineDistance {
            geom: pair(pb, lb),
            point: at(s, pb, p),
            line1: at(s, lb, o),
            line2: at(s, lb, (o.0 + d.0, o.1 + d.1)),
            value: v,
        };
        add(s, c)
    }

    /// Signed distance `v` between the line through `o1` along `d1` on `a` and the one
    /// through `o2` along `d2` on `b`.
    #[allow(clippy::too_many_arguments)]
    fn signed_line_line(
        s: &mut ConstraintSystem,
        a: usize,
        o1: Xy,
        d1: Xy,
        b: usize,
        o2: Xy,
        d2: Xy,
        v: f64,
    ) -> usize {
        let c = Constraint2D::SignedLineLineDistance {
            geom: pair(a, b),
            a1: at(s, a, o1),
            a2: at(s, a, (o1.0 + d1.0, o1.1 + d1.1)),
            b1: at(s, b, o2),
            b2: at(s, b, (o2.0 + d2.0, o2.1 + d2.1)),
            value: v,
        };
        add(s, c)
    }

    /// Point `p` of `pb` on the circle of `cb`.
    fn on_circle(s: &mut ConstraintSystem, pb: usize, p: Xy, cb: usize) -> usize {
        let c = Constraint2D::PointOnCircle {
            geom: pair(pb, cb),
            point: at(s, pb, p),
        };
        add(s, c)
    }

    /// A circle on `cb` (centred on its origin) of variable radius `r`.
    fn variable_circle(s: &mut ConstraintSystem, cb: usize, r: f64) {
        s.set_radius(cb, r).unwrap();
        s.set_radius_variable(cb, true).unwrap();
    }

    /// Kinds given and compounds and groups built, as before a solve.
    fn ready(s: &mut ConstraintSystem) {
        s.initialize();
        s.prepare();
    }

    // ------------------------------------------------------------ angle implied

    /// Lines 6 and 7 each hold two points tied by zero distances to two points of body 1.
    fn common_point(all_tied: bool) -> (ConstraintSystem, usize) {
        let mut s = bodies(8);
        on_line(&mut s, 2, (0.0, 0.0), 6, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 3, (1.0, 0.0), 6, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 4, (0.0, 1.0), 7, (0.0, 1.0), (1.0, 1.0));
        on_line(&mut s, 5, (1.0, 2.0), 7, (0.0, 1.0), (1.0, 1.0));
        distance(&mut s, 2, (0.0, 0.0), 1, (0.0, 0.0), 0.0);
        distance(&mut s, 3, (1.0, 0.0), 1, (1.0, 0.0), 0.0);
        distance(&mut s, 4, (0.0, 1.0), 1, (0.0, 1.0), 0.0);
        if all_tied {
            distance(&mut s, 5, (1.0, 2.0), 1, (1.0, 2.0), 0.0);
        }
        let new = angle(&mut s, 6, (1.0, 0.0), 7, (1.0, 1.0), FRAC_PI_4);
        ready(&mut s);
        (s, new)
    }

    #[test]
    fn lines_held_by_one_body_through_zero_distances_fix_their_angle() {
        let (s, new) = common_point(true);
        assert!(s.lines_meet_at_common_point(6, 7));
        assert!(s.quick_implied(new));
        let (s, _) = common_point(false);
        assert!(!s.lines_meet_at_common_point(6, 7));
    }

    /// Points 2 and 3 symmetric about the y axis (body 4) and held on the x axis (line 5);
    /// line 6 holds a point of `m`'s cluster and point 7, which `tie` holds on the axis
    /// body. With `pattern` the two points are a circular pattern about body 1; without,
    /// a distance of 2 joins them (a helper stick).
    fn symmetry(pattern: bool, tie: bool) -> (ConstraintSystem, usize) {
        let mut s = bodies(8);
        let x = if pattern { 0.0 } else { -1.0 };
        if pattern {
            s.add_circular_point_pattern(
                &[(2, Local::pt(1.0, 0.0)), (3, Local::pt(-1.0, 0.0))],
                1,
                Local::pt(0.0, 0.0),
                PI,
                None,
                false,
            )
            .unwrap();
        } else {
            distance(&mut s, 2, (1.0, 0.0), 3, (-1.0, 0.0), 2.0);
        }
        let mirror = Constraint2D::MirroredPoints {
            geom: pair(2, 3),
            local1: Local::pt(1.0, 0.0),
            local2: Local::pt(-1.0, 0.0),
            line1: Local::pt(0.0, 0.0),
            line1_body: 4,
            line2: Local::pt(0.0, 1.0),
            line2_body: 4,
        };
        add(&mut s, mirror);
        on_line(&mut s, 2, (1.0, 0.0), 5, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 3, (-1.0, 0.0), 5, (0.0, 0.0), (1.0, 0.0));
        // Line 6 through (x, 0): the pattern centre, or the stick's second point.
        let held = if pattern { 1 } else { 3 };
        on_line(&mut s, held, (x, 0.0), 6, (x, 0.0), (0.0, 1.0));
        if tie {
            distance(&mut s, 7, (x, 2.0), 4, (x, 2.0), 0.0);
        }
        on_line(&mut s, 7, (x, 2.0), 6, (x, 0.0), (0.0, 1.0));
        let new = angle(&mut s, 6, (0.0, 1.0), 5, (1.0, 0.0), FRAC_PI_2);
        ready(&mut s);
        (s, new)
    }

    #[test]
    fn a_line_along_the_axis_of_a_patterned_pair_is_perpendicular_to_their_line() {
        let (s, new) = symmetry(true, true);
        assert!(s.symmetry_right_angle(new));
        assert!(s.quick_implied(new));
        let (s, new) = symmetry(true, false);
        assert!(!s.symmetry_right_angle(new));
    }

    #[test]
    fn a_stick_between_the_mirrored_points_stands_for_its_second_point() {
        let (s, new) = symmetry(false, true);
        assert!(s.symmetry_right_angle(new));
        let (s, new) = symmetry(false, false);
        assert!(!s.symmetry_right_angle(new));
    }

    #[test]
    fn a_right_angle_check_needs_a_quarter_turn() {
        let (mut s, new) = symmetry(true, true);
        if let Some((_, Constraint2D::DirectionAngle { value, .. })) =
            s.constraints.iter_mut().find(|(h, _)| h.id == new)
        {
            *value = 1.0;
        }
        assert!(!s.symmetry_right_angle(new));
    }

    /// Circles 4 (at the origin) and 5 (at (4, 0)) of radius 1 tangent to line 1 (y = 1)
    /// and line 2 (y = −1); their centre points 6 and 7 held on line 3 (the x axis).
    fn tangent_pair() -> ConstraintSystem {
        let mut s = system(&[
            (0.0, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
            (4.0, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
            (4.0, 0.0),
            (0.0, 0.0),
            (0.0, 0.0),
        ]);
        tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 4, 1.0);
        tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 5, 1.0);
        tangent(&mut s, 2, (0.0, -1.0), (1.0, 0.0), 4, 1.0);
        tangent(&mut s, 2, (0.0, -1.0), (1.0, 0.0), 5, 1.0);
        distance(&mut s, 6, (0.0, 0.0), 4, (0.0, 0.0), 0.0);
        distance(&mut s, 7, (4.0, 0.0), 5, (4.0, 0.0), 0.0);
        on_line(&mut s, 6, (0.0, 0.0), 3, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 7, (4.0, 0.0), 3, (0.0, 0.0), (1.0, 0.0));
        s
    }

    #[test]
    fn a_tangent_line_is_tied_to_the_axis_through_its_partner() {
        // One side: line 1 and the axis; line 2 (the partner) parallel to the axis.
        for tied in [true, false] {
            let mut s = tangent_pair();
            if tied {
                parallel(&mut s, 2, 3);
            }
            let new = parallel(&mut s, 1, 3);
            ready(&mut s);
            assert_eq!(s.tangent_symmetry_angle(new), tied);
        }
    }

    #[test]
    fn two_lines_tangent_to_the_same_pair_are_tied_through_the_axis() {
        // Both sides, the same circles: lines 1 and 2, line 2 parallel to the axis.
        for tied in [true, false] {
            let mut s = tangent_pair();
            if tied {
                parallel(&mut s, 2, 3);
            }
            let new = parallel(&mut s, 1, 2);
            ready(&mut s);
            assert_eq!(s.tangent_symmetry_angle(new), tied);
        }
    }

    #[test]
    fn lines_tangent_to_concentric_pairs_are_tied_by_zero_parallels() {
        // Both sides, concentric circles 8 and 9 of radius 2 sharing the centre points,
        // tangent to line 10 (y = 2) and line 11 (y = −2): line 1 parallel to the axis
        // and line 11 to line 1.
        for tied in [true, false] {
            let mut s = tangent_pair();
            tangent(&mut s, 10, (0.0, 2.0), (1.0, 0.0), 8, 2.0);
            tangent(&mut s, 10, (0.0, 2.0), (1.0, 0.0), 9, 2.0);
            tangent(&mut s, 11, (0.0, -2.0), (1.0, 0.0), 8, 2.0);
            tangent(&mut s, 11, (0.0, -2.0), (1.0, 0.0), 9, 2.0);
            distance(&mut s, 6, (0.0, 0.0), 8, (0.0, 0.0), 0.0);
            distance(&mut s, 7, (4.0, 0.0), 9, (4.0, 0.0), 0.0);
            parallel(&mut s, 1, 3);
            if tied {
                parallel(&mut s, 11, 1);
            }
            let new = parallel(&mut s, 1, 10);
            ready(&mut s);
            assert_eq!(s.tangent_symmetry_angle(new), tied);
        }
    }

    #[test]
    fn an_angle_closing_a_loop_of_angles_is_implied() {
        for closed in [true, false] {
            let mut s = bodies(3);
            angle(&mut s, 1, (1.0, 0.0), 0, (1.0, 0.0), 0.0);
            if closed {
                angle(&mut s, 2, (1.0, 0.0), 0, (1.0, 0.0), 0.0);
            }
            let new = parallel(&mut s, 2, 1);
            ready(&mut s);
            assert_eq!(s.orientation_tied(2, 1, true), closed);
            assert_eq!(s.angle_implied(new), closed);
        }
    }

    // ------------------------------------------------------------ other implied checks

    #[test]
    fn a_repeated_signed_offset_to_a_tied_parallel_line_is_implied() {
        // Point 1 at (0, 1): one unit left of line 2 (the x axis) and of line 3 (y = 2,
        // running backwards); the lines tied through the ground.
        for tied in [true, false] {
            let mut s = bodies(4);
            signed_point_line(&mut s, 1, (0.0, 1.0), 2, (0.0, 0.0), (1.0, 0.0), 1.0);
            if tied {
                parallel(&mut s, 2, 0);
            }
            angle(&mut s, 3, (-1.0, 0.0), 0, (1.0, 0.0), 0.0);
            let new = signed_point_line(&mut s, 1, (0.0, 1.0), 3, (0.0, 2.0), (-1.0, 0.0), 1.0);
            ready(&mut s);
            assert_eq!(s.repeated_signed_point_line(new), tied);
        }
    }

    #[test]
    fn a_distance_between_fixed_bodies_is_implied() {
        for fixed in [true, false] {
            let mut s = bodies(3);
            s.set_grounded(2, true).unwrap();
            s.set_grounded(1, fixed).unwrap();
            let c = Constraint2D::PointLineDistance {
                geom: pair(1, 2),
                point: Local::pt(0.0, 1.0),
                point_body: 1,
                line1: Local::pt(0.0, 0.0),
                line1_body: 2,
                line2: Local::pt(1.0, 0.0),
                line2_body: 2,
                value: 1.0,
            };
            let new = add(&mut s, c);
            ready(&mut s);
            assert_eq!(s.point_line_implied(new), fixed);
        }
    }

    #[test]
    fn a_point_mirroring_a_point_held_on_a_held_line_is_implied_on_it() {
        // Line 1 (the x axis) parallel to the ground holds point 2 at (1, 0); point 4 at
        // (−1, 0) mirrors it about line 3 (the y axis), which with `held` keeps a right
        // angle to the ground.
        for held in [true, false] {
            let mut s = bodies(5);
            parallel(&mut s, 1, 0);
            on_line(&mut s, 2, (1.0, 0.0), 1, (0.0, 0.0), (1.0, 0.0));
            let mirror = Constraint2D::MirroredPoints {
                geom: pair(2, 4),
                local1: Local::pt(1.0, 0.0),
                local2: Local::pt(-1.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line1_body: 3,
                line2: Local::pt(0.0, 1.0),
                line2_body: 3,
            };
            add(&mut s, mirror);
            if held {
                angle(&mut s, 3, (0.0, 1.0), 0, (1.0, 0.0), -FRAC_PI_2);
            }
            let new = on_line(&mut s, 4, (-1.0, 0.0), 1, (0.0, 0.0), (1.0, 0.0));
            ready(&mut s);
            assert_eq!(s.point_line_implied(new), held);
        }
    }

    #[test]
    fn a_repeated_signed_line_offset_to_a_coincident_line_is_implied() {
        // Lines 2 and 3 both y = 1, one unit from line 1 (the x axis); point 4 on line 2,
        // and with `shared` on line 3 too.
        for shared in [true, false] {
            let mut s = bodies(5);
            signed_line_line(
                &mut s,
                1,
                (0.0, 0.0),
                (1.0, 0.0),
                2,
                (0.0, 1.0),
                (1.0, 0.0),
                1.0,
            );
            on_line(&mut s, 4, (0.0, 1.0), 2, (0.0, 1.0), (1.0, 0.0));
            if shared {
                on_line(&mut s, 4, (0.0, 1.0), 3, (0.0, 1.0), (1.0, 0.0));
            }
            let new = signed_line_line(
                &mut s,
                1,
                (0.0, 0.0),
                (1.0, 0.0),
                3,
                (0.0, 1.0),
                (1.0, 0.0),
                1.0,
            );
            ready(&mut s);
            assert_eq!(s.repeated_signed_line_line(new), shared);
        }
    }

    #[test]
    fn a_second_tangency_to_the_same_line_is_implied() {
        for same in [true, false] {
            let mut s = bodies(4);
            tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 2, 1.0);
            let new = if same {
                tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 2, 1.0)
            } else {
                tangent(&mut s, 3, (0.0, -1.0), (1.0, 0.0), 2, 1.0)
            };
            ready(&mut s);
            assert_eq!(s.repeated_tangency(new), same);
        }
    }

    #[test]
    fn parallel_lines_holding_the_same_points_are_implied() {
        for same in [true, false] {
            let mut s = bodies(6);
            on_line(&mut s, 3, (0.0, 0.0), 1, (0.0, 0.0), (1.0, 0.0));
            on_line(&mut s, 4, (1.0, 0.0), 1, (0.0, 0.0), (1.0, 0.0));
            if same {
                on_line(&mut s, 3, (0.0, 0.0), 2, (0.0, 0.0), (1.0, 0.0));
                on_line(&mut s, 4, (1.0, 0.0), 2, (0.0, 0.0), (1.0, 0.0));
            } else {
                on_line(&mut s, 5, (2.0, 0.0), 2, (0.0, 0.0), (1.0, 0.0));
            }
            let new = parallel(&mut s, 1, 2);
            ready(&mut s);
            assert_eq!(s.parallel_lines_share_points(new), same);
        }
    }

    // ------------------------------------------------------------ free checks

    /// Points 1 and 3 on line 2; with `held` line 2 also has an angle to the ground. The
    /// new constraint comes from `make` on point 1.
    fn loose(
        held: bool,
        make: impl FnOnce(&mut ConstraintSystem) -> usize,
    ) -> (ConstraintSystem, usize) {
        let mut s = bodies(5);
        s.set_grounded(4, true).unwrap();
        on_line(&mut s, 1, (0.0, 0.0), 2, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 3, (1.0, 0.0), 2, (0.0, 0.0), (1.0, 0.0));
        if held {
            parallel(&mut s, 2, 0);
        }
        let new = make(&mut s);
        ready(&mut s);
        (s, new)
    }

    #[test]
    fn a_zero_distance_on_a_loose_point_is_free() {
        for held in [false, true] {
            let (s, new) = loose(held, |s| distance(s, 1, (0.0, 0.0), 4, (0.0, 0.0), 0.0));
            assert_eq!(s.zero_distance_on_loose_point(new), !held);
            assert_eq!(s.quick_free(new), !held);
        }
    }

    /// The x axis as a host curve.
    #[derive(Debug, Clone)]
    struct Axis;

    impl HostCurve for Axis {
        fn eval(&self, t: f64) -> [V2<f64>; 3] {
            [V2::new(t, 0.0), V2::new(1.0, 0.0), V2::new(0.0, 0.0)]
        }
        fn range(&self) -> (f64, f64) {
            (-10.0, 10.0)
        }
        fn box_clone(&self) -> Box<dyn HostCurve> {
            Box::new(self.clone())
        }
    }

    #[test]
    fn a_loose_point_on_a_curve_is_free() {
        for held in [false, true] {
            let (s, new) = loose(held, |s| {
                let c = Constraint2D::PointOnCurve {
                    geom: pair(1, 4),
                    point: Local::pt(0.0, 0.0),
                    curve: Box::new(Axis),
                    param: 0,
                    bias: Local::pt(0.0, 0.0),
                    fixed: None,
                };
                add(s, c)
            });
            assert_eq!(s.point_on_curve_loose(new), !held);
        }
    }

    #[test]
    fn a_point_with_nothing_else_on_a_circle_is_free() {
        // Circle 2 of variable radius 1 at the origin; with `busy` three more points on it
        // and point 1 also at a zero distance from the ground.
        for busy in [false, true] {
            let mut s = bodies(6);
            variable_circle(&mut s, 2, 1.0);
            if busy {
                on_circle(&mut s, 3, (-1.0, 0.0), 2);
                on_circle(&mut s, 4, (0.0, 1.0), 2);
                on_circle(&mut s, 5, (0.0, -1.0), 2);
                distance(&mut s, 1, (1.0, 0.0), 0, (1.0, 0.0), 0.0);
            }
            let new = on_circle(&mut s, 1, (1.0, 0.0), 2);
            ready(&mut s);
            assert_eq!(s.point_on_loose_circle(new), !busy);
        }
    }

    #[test]
    fn a_tangency_to_a_loose_circle_is_free() {
        for grounded in [false, true] {
            let mut s = bodies(3);
            s.set_grounded(2, grounded).unwrap();
            parallel(&mut s, 1, 0);
            let new = tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 2, 1.0);
            ready(&mut s);
            assert_eq!(s.tangency_to_loose_circle(new), !grounded);
        }
    }

    #[test]
    fn a_distance_to_a_point_on_a_loose_circle_is_free() {
        for grounded in [false, true] {
            let mut s = bodies(3);
            s.set_grounded(2, grounded).unwrap();
            variable_circle(&mut s, 2, 1.0);
            on_circle(&mut s, 1, (1.0, 0.0), 2);
            let new = distance(&mut s, 1, (1.0, 0.0), 2, (0.0, 0.0), 1.0);
            ready(&mut s);
            assert_eq!(s.distance_to_point_on_loose_circle(new), !grounded);
        }
    }

    #[test]
    fn a_circle_symmetry_with_a_free_radius_is_free() {
        for variable in [true, false] {
            let mut s = system(&[(0.0, 0.0), (-2.0, 0.0), (2.0, 0.0), (0.0, 0.0)]);
            for b in [1, 2] {
                s.set_radius(b, 1.0).unwrap();
                s.set_radius_variable(b, variable).unwrap();
            }
            let c = Constraint2D::SymmetricCircles {
                geom: pair(1, 2),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(0.0, 1.0),
                line_body: 3,
            };
            let new = add(&mut s, c);
            ready(&mut s);
            assert_eq!(s.symmetric_circle_free_radius(new), variable);
        }
    }

    // ------------------------------------------------------------ outcomes

    #[test]
    fn an_implied_constraint_is_redundant_and_a_free_one_solved() {
        let mut s = bodies(4);
        tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 2, 1.0);
        let new = tangent(&mut s, 1, (0.0, 1.0), (1.0, 0.0), 2, 1.0);
        s.initialize();
        assert_eq!(
            s.least_motion_solve(Some(new), 0.0002, true),
            ConstraintStatus::Redundant
        );
        let (mut s, new) = loose(false, |s| distance(s, 1, (0.0, 0.0), 4, (0.0, 0.0), 0.0));
        assert_eq!(
            s.least_motion_solve(Some(new), 0.0002, true),
            ConstraintStatus::Solved
        );
    }
}
