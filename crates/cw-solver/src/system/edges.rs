//! The constraints as the system holds them on the edges between bodies, and the order in
//! which a body's constraints are listed.
//!
//! A constraint sits on the edge between the bodies carrying its first and second
//! geometry (on none when that is one body); a geometry it places on a third body (a
//! symmetry's axis, a tangency's tangent point) does not put it on that body. The pieces of
//! a compound and the children of a group are constraints of their own on their own
//! edges, marked as belonging to their compound or group.
//!
//! **Order of precedence.** Every constraint has a precedence: from its family when it is
//! made (2 for an angle between directions, 3 for a point coincidence, 6 for a point on a
//! line and for a signed point-line distance, 10 for a point on a curve, a circle distance
//! and the ellipse and curve families, 12 for a gear, 13 for the equal point-line
//! distances of a symmetry, 14 for every compound), then, each time the constraint is
//! built:
//! - an angle between directions becomes 0 when its value is a multiple of π (within the
//!   angular tolerance) and it is of the kind *directions* or *lines*, 1 when its value is
//!   a multiple of π otherwise, 2 when it is not;
//! - an active compound becomes the least of its own precedence and its pieces'.
//!
//! A body's constraints are listed in ascending order of precedence; constraints of equal
//! precedence follow the order of the body's edges (each edge where the first constraint
//! to join the two bodies made it), then their order on the edge (attach order).

use std::collections::BTreeMap;

use super::ConstraintSystem;
use super::body_kinds;
use crate::constraints::Constraint2D;

/// A constraint on the edge it joins (see [`Links`]).
pub(super) struct Link {
    /// Its attach order.
    pub(super) seq: u64,
    /// The constraint, helper bodies at their global index.
    pub(super) c: Constraint2D,
    /// The system constraint it is, or whose piece it is; `None` for a group's child.
    pub(super) owner: Option<usize>,
    /// A piece of a compound or a group's child rather than a system constraint.
    pub(super) piece: bool,
    /// Its precedence (see the module notes).
    pub(super) prec: u8,
}

/// The constraints as they sit on the edges between bodies: every constraint of the
/// system (active or not), every piece of its compounds (a nested compound followed by its
/// own pieces) and every child of a group, each on the edge between the bodies carrying
/// its first and second geometry (on none when that is one body). A body's edges come in
/// the order of the first constraint, by attach order, to join each pair; an edge's
/// constraints in attach order.
pub(super) struct Links {
    pub(super) all: Vec<Link>,
    per_body: BTreeMap<usize, Vec<(usize, Vec<usize>)>>,
}

impl Links {
    /// The edges of `body`: the body at the other end and the constraints on the edge
    /// (indices into `all`).
    pub(super) fn edges(&self, body: usize) -> &[(usize, Vec<usize>)] {
        self.per_body.get(&body).map_or(&[], Vec::as_slice)
    }

    /// The constraints on the edge between `a` and `b`, if there is one.
    pub(super) fn edge(&self, a: usize, b: usize) -> Option<&[usize]> {
        self.edges(a)
            .iter()
            .find(|(o, _)| *o == b)
            .map(|(_, ks)| ks.as_slice())
    }
}

impl ConstraintSystem {
    /// Whether `link` is plain: an equality, and when it is a piece, a piece of an
    /// equality (a group's children count as an equality's).
    pub(super) fn link_plain(&self, link: &Link) -> bool {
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
    pub(super) fn link_mode(&self, link: &Link) -> u8 {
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
    pub(super) fn link_active(&self, link: &Link) -> bool {
        link.owner.is_none_or(|o| {
            self.constraints
                .iter()
                .find(|(h, _)| h.id == o)
                .is_some_and(|(h, _)| h.active)
        })
    }

    /// Whether a dimension variable drives `link` (a piece only through its own kind).
    pub(super) fn link_driven(&self, link: &Link) -> bool {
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
    pub(super) fn link_met(&self, link: &Link) -> bool {
        match (link.piece, link.owner) {
            (false, Some(o)) => self.constraint(o).is_some_and(|c| self.handle_met(o, c)),
            _ => self.constraint_met(&link.c),
        }
    }

    /// Every constraint of the system (active or not), every piece of its compounds and
    /// every child of a group, on their edges (see [`Links`]).
    pub(super) fn links(&self) -> Links {
        let mut all: Vec<Link> = Vec::new();
        for (h, c) in &self.constraints {
            if let Some(r) = self.resolved(c) {
                all.push(Link {
                    seq: self.seq_of(h.id),
                    c: r,
                    owner: Some(h.id),
                    piece: false,
                    prec: self.precedence_of(h.id, c),
                });
            }
            self.push_pieces(h.id, h.id, c, &mut all);
        }
        for (seq, c) in self.group_children() {
            let prec = self.piece_precedence(&c);
            all.push(Link {
                seq,
                c,
                owner: None,
                piece: true,
                prec,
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
    /// nested in it), each nested compound followed by its own pieces, and gives the least
    /// precedence among them (none when it has none). A constraint that stands in for
    /// itself has none.
    fn push_pieces(
        &self,
        owner: usize,
        id: usize,
        c: &Constraint2D,
        out: &mut Vec<Link>,
    ) -> Option<u8> {
        let p = self.prepared.get(&id)?;
        let mut least: Option<u8> = None;
        for (i, (seq, piece)) in p.pieces.iter().enumerate() {
            if *seq == self.seq_of(id) && piece == c {
                continue;
            }
            let at = out.len();
            let pushed = self.resolved(piece).map(|r| {
                out.push(Link {
                    seq: *seq,
                    c: r,
                    owner: Some(owner),
                    piece: true,
                    prec: self.piece_precedence(piece),
                });
            });
            let mut prec = self.piece_precedence(piece);
            if let Some(&(_, sub)) = p.nested.iter().find(|(k, _)| *k == i)
                && let Some(inner) = self.push_pieces(owner, sub, piece, out)
            {
                // A nested compound takes the least of its own and its pieces'.
                prec = prec.min(inner);
                if pushed.is_some() {
                    out[at].prec = prec;
                }
            }
            least = Some(least.map_or(prec, |l| l.min(prec)));
        }
        least
    }

    /// The precedence of a piece or a group's child: its family's, an angle's by its
    /// value (see the module notes).
    pub(super) fn piece_precedence(&self, c: &Constraint2D) -> u8 {
        let code = body_kinds::piece_code(c);
        if code == Some(body_kinds::code::ANGLE) {
            return self.angle_precedence(c);
        }
        creation_precedence(code)
    }

    /// The precedence of system constraint `id`: as last built, else its family's.
    pub(super) fn precedence_of(&self, id: usize, c: &Constraint2D) -> u8 {
        self.precedences
            .get(&id)
            .copied()
            .unwrap_or_else(|| creation_precedence(body_kinds::type_code(c)))
    }

    /// The precedence an angle between directions takes when built: 0 when its value is
    /// a multiple of π and it is of kind 0 or 3, 1 when its value is a multiple of π
    /// otherwise, 2 when it is not.
    pub(super) fn angle_precedence(&self, c: &Constraint2D) -> u8 {
        let Some((kind, value)) = self.angle_kind_value(c) else {
            return 2;
        };
        if !multiple_of_pi(value, self.angular_tolerance()) {
            2
        } else if kind == 0 || kind == 3 {
            0
        } else {
            1
        }
    }

    /// Updates the precedence of every system constraint after a build (see the module
    /// notes): an angle's from its value; an active compound's to the least of its own
    /// and its pieces'.
    pub(super) fn update_precedences(&mut self) {
        let mut next: Vec<(usize, u8)> = Vec::new();
        for (h, c) in &self.constraints {
            let code = body_kinds::type_code(c);
            let own = self.precedence_of(h.id, c);
            let prec = if code == Some(body_kinds::code::ANGLE) {
                self.angle_precedence(c)
            } else if is_compound(code) && h.active {
                // A compound built as itself (a point held on a line made as a zero
                // point-line distance) is its own single piece.
                let mut scratch = Vec::new();
                self.push_pieces(h.id, h.id, c, &mut scratch)
                    .map_or_else(|| own.min(self.piece_precedence(c)), |least| own.min(least))
            } else {
                own
            };
            next.push((h.id, prec));
        }
        self.precedences = next.into_iter().collect();
    }

    /// The constraints on `body`'s edges in `links` (only those to `other` when given):
    /// the system constraints (active ones only when `active_only`) when `all` is off,
    /// every constraint, pieces and children included, active or not, when it is on; in
    /// ascending order of precedence (see the module notes). Indices into `links.all`.
    pub(super) fn listed(
        links: &Links,
        body: usize,
        other: Option<usize>,
        active_only: bool,
        all: bool,
        active: impl Fn(usize) -> bool,
    ) -> Vec<usize> {
        let mut out: Vec<usize> = Vec::new();
        for (o, ks) in links.edges(body) {
            if other.is_some_and(|x| x != *o) {
                continue;
            }
            for &k in ks {
                let l = &links.all[k];
                if !all {
                    let Some(id) = l.owner.filter(|_| !l.piece) else {
                        continue;
                    };
                    if active_only && !active(id) {
                        continue;
                    }
                }
                out.push(k);
            }
        }
        // Stable: equal precedences keep edge order.
        out.sort_by_key(|&k| links.all[k].prec);
        out
    }
}

/// The precedence of a family when a constraint of it is made (see the module notes).
pub(super) fn creation_precedence(code: Option<u16>) -> u8 {
    use body_kinds::code as k;
    match code {
        Some(k::ANGLE) => 2,
        Some(k::COINCIDENT) => 3,
        Some(k::POINT_ON_LINE | k::SIGNED_POINT_LINE) => 6,
        Some(
            k::POINT_ON_CURVE
            | k::POINT_ON_BSPLINE
            | k::CIRCLE_DISTANCE
            | k::SIGNED_CIRCLE_DISTANCE
            | k::EQUAL_ELLIPSES
            | k::TANGENT_LINE_ELLIPSE
            | k::TANGENT_ELLIPSES
            | k::TANGENT_CIRCLE_ELLIPSE
            | k::TANGENT_CIRCLE_CURVE
            | k::TANGENT_CURVES
            | k::TANGENT_ELLIPSE_CURVE
            | k::POINT_ON_POLYLINE
            | k::PERPENDICULAR_LINE_ELLIPSE
            | k::PERPENDICULAR_LINE_BSPLINE,
        ) => 10,
        Some(k::GEAR) => 12,
        Some(k::EQUAL_POINT_LINE) => 13,
        _ => 14,
    }
}

/// Whether a family is a compound: a constraint built from pieces.
pub(super) fn is_compound(code: Option<u16>) -> bool {
    use body_kinds::code as k;
    matches!(
        code,
        Some(
            k::POINT_POINT
                | k::SIGNED_POINT_POINT
                | k::POINT_LINE
                | k::LINE_LINE
                | k::SIGNED_LINE_LINE
                | k::EQUAL_RADII
                | k::LINES_COINCIDENT
                | k::POINT_ON_CIRCLE
                | k::POINT_ON_ELLIPSE
                | k::OFFSET_CIRCLES
                | k::SYMMETRIC_CIRCLES
                | k::SYMMETRIC_ELLIPSES
                | k::SYMMETRIC_LINES
                | k::SYMMETRIC_POINTS
                | k::SYMMETRIC_DIRECTIONS
                | k::TANGENT_CIRCLES
                | k::TANGENT_LINE_CIRCLE
                | k::TANGENT_LINE_CURVE
                | k::PERPENDICULAR_LINE_CURVE
                | k::TANGENT_LINE_BSPLINE
        )
    )
}

/// Whether `value` is a multiple of π within `tol`.
pub(super) fn multiple_of_pi(value: f64, tol: f64) -> bool {
    let r = value % std::f64::consts::PI;
    if r.abs() < tol {
        return true;
    }
    (r.abs() - std::f64::consts::PI).abs() < tol
}

#[cfg(test)]
mod tests {
    //! Geometry kinds and precedences after initialization, for systems whose expected
    //! outcomes are known.

    use std::f64::consts::FRAC_PI_2;

    use super::*;
    use crate::constraints::{BodyPair, Local};
    use crate::rigid::RigidBody;
    use crate::system::body_kinds::BodyKind;

    /// `n` bodies at the origin, body 0 grounded, tolerances 1e-6.
    fn bodies(n: usize) -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        for i in 0..n {
            s.add_body(RigidBody::new(i, 0.0, 0.0, 0.0));
        }
        s.set_grounded(0, true).unwrap();
        s.set_tolerances(1e-6, 1e-6);
        s
    }

    fn pair(a: usize, b: usize) -> BodyPair {
        BodyPair {
            body_a: Some(a),
            body_b: Some(b),
        }
    }

    fn add(s: &mut ConstraintSystem, c: Constraint2D) -> usize {
        s.add_constraint(c).unwrap().id
    }

    /// The precedence system constraint `id` is listed with.
    fn prec(s: &ConstraintSystem, id: usize) -> u8 {
        let links = s.links();
        links
            .all
            .iter()
            .find(|l| l.owner == Some(id) && !l.piece)
            .map(|l| l.prec)
            .unwrap()
    }

    #[test]
    fn the_axis_of_a_point_symmetry_gets_no_kind() {
        let mut s = bodies(4);
        add(
            &mut s,
            Constraint2D::MirroredPoints {
                geom: pair(1, 2),
                local1: Local::pt(1.0, 0.0),
                local2: Local::pt(-1.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line1_body: 3,
                line2: Local::pt(0.0, 1.0),
                line2_body: 3,
            },
        );
        s.initialize();
        assert_eq!(s.body_kind(1), BodyKind::Point);
        assert_eq!(s.body_kind(2), BodyKind::Point);
        assert_eq!(s.body_kind(3), BodyKind::None);
    }

    #[test]
    fn a_tangent_point_held_only_by_its_tangency_is_a_point() {
        let mut s = bodies(4);
        s.set_radius(2, 1.0).unwrap();
        add(
            &mut s,
            Constraint2D::TangentLineCircle {
                geom: pair(1, 2),
                line1: Local::pt(0.0, 1.0),
                line2: Local::pt(1.0, 1.0),
                gap: 0.0,
                tangent_point: Some((3, Local::pt(0.0, 1.0))),
                con_type: 0,
                mode: 0,
            },
        );
        s.initialize();
        assert_eq!(s.body_kind(1), BodyKind::Line);
        assert_eq!(s.body_kind(2), BodyKind::Circle);
        assert_eq!(s.body_kind(3), BodyKind::Point);
    }

    #[test]
    fn a_body_with_a_variable_circle_is_never_a_point() {
        let mut s = bodies(4);
        s.set_radius(2, 1.0).unwrap();
        s.set_radius_variable(2, true).unwrap();
        add(
            &mut s,
            Constraint2D::PointPointDistance {
                geom: pair(1, 2),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 0.0,
                signed: false,
                dir: Local::dir(1.0, 0.0),
            },
        );
        s.initialize();
        assert_eq!(s.body_kind(1), BodyKind::Point);
        assert_eq!(s.body_kind(2), BodyKind::Circle);
        assert_eq!(s.body_kind(3), BodyKind::None);
    }

    #[test]
    fn precedences_after_initialization() {
        let mut s = bodies(9);
        let d1 = add(
            &mut s,
            Constraint2D::PointPointDistance {
                geom: pair(1, 2),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(1.0, 0.0),
                value: 1.0,
                signed: false,
                dir: Local::dir(1.0, 0.0),
            },
        );
        let d0 = add(
            &mut s,
            Constraint2D::PointPointDistance {
                geom: pair(1, 3),
                local1: Local::pt(0.0, 0.0),
                local2: Local::pt(0.0, 0.0),
                value: 0.0,
                signed: false,
                dir: Local::dir(1.0, 0.0),
            },
        );
        let parallel = add(
            &mut s,
            Constraint2D::DirectionAngle {
                geom: pair(1, 2),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(1.0, 0.0),
                value: 0.0,
            },
        );
        let right = add(
            &mut s,
            Constraint2D::DirectionAngle {
                geom: pair(1, 3),
                dir1: Local::dir(1.0, 0.0),
                dir2: Local::dir(0.0, 1.0),
                value: FRAC_PI_2,
            },
        );
        let on_line = add(
            &mut s,
            Constraint2D::PointOnLine {
                geom: pair(1, 4),
                point: Local::pt(0.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
            },
        );
        let signed = add(
            &mut s,
            Constraint2D::SignedPointLineDistance {
                geom: pair(1, 5),
                point: Local::pt(0.0, 1.0),
                line1: Local::pt(0.0, 0.0),
                line2: Local::pt(1.0, 0.0),
                value: 1.0,
            },
        );
        s.set_radius(7, 1.0).unwrap();
        let tangency = add(
            &mut s,
            Constraint2D::TangentLineCircle {
                geom: pair(4, 7),
                line1: Local::pt(0.0, 1.0),
                line2: Local::pt(1.0, 1.0),
                gap: 0.0,
                tangent_point: None,
                con_type: 0,
                mode: 0,
            },
        );
        s.initialize();
        assert_eq!(prec(&s, d1), 3);
        assert_eq!(prec(&s, d0), 3);
        assert_eq!(prec(&s, parallel), 0);
        assert_eq!(prec(&s, right), 2);
        assert_eq!(prec(&s, on_line), 6);
        assert_eq!(prec(&s, signed), 6);
        assert_eq!(prec(&s, tangency), 0);
    }
}
