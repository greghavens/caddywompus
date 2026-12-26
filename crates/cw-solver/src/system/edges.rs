//! The constraints as the system holds them on the edges between bodies, and the order in
//! which a body's constraints are listed.
//!
//! A constraint sits on the edge between the bodies carrying its first and second
//! geometry (on none when that is one body); a geometry it places on a third body (a
//! symmetry's axis, a tangency's tangent point) does not put it on that body. The pieces of
//! a compound and the children of a group are constraints of their own on their own
//! edges, marked as belonging to their compound or group.
//!
//! **Order of precedence.** Every constraint, system constraint or piece, keeps a
//! precedence. It starts from its family when it is made (2 for an angle between
//! directions, 3 for a point coincidence, 6 for a point on a line and for a signed
//! point-line distance, 10 for a point on a curve, a circle distance and the ellipse and
//! curve families, 12 for a gear, 13 for the equal point-line distances of a symmetry, 14
//! for every compound; 5 for a point on a line made by a builder that marks it), then:
//! - when a point on a line or a signed point-line distance is made, every other one on
//!   an edge of the body carrying its point, with its own point on that body at the same
//!   place (within the linear tolerance), takes precedence 4, and so does the new one when
//!   there is such another;
//! - an angle between directions, each time it is built, becomes 0 when its value is a
//!   multiple of π (within the angular tolerance) and it is of the kind *directions* or
//!   *lines*, 1 when its value is a multiple of π otherwise, 2 when it is not;
//! - an active compound, each time it is prepared (built or not), prepares its pieces in
//!   order and takes the least of its own precedence and each piece's as it is then. An
//!   inactive compound is not prepared at all.
//!
//! A body's constraints are listed in ascending order of precedence; constraints of equal
//! precedence follow the order of the body's edges (each edge where the first constraint
//! to join the two bodies made it), then their order on the edge (attach order).

use std::collections::BTreeMap;

use super::ConstraintSystem;
use super::body_kinds::{self, Geo};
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

/// One constraint on an edge, as [`ConstraintSystem::edge_report`] lists it.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EdgeEntry {
    /// The system constraint it is, or whose piece it is; `None` for a group's child.
    pub owner: Option<usize>,
    /// A piece of a compound or a group's child rather than a system constraint.
    pub piece: bool,
    /// The type code of its family.
    pub code: Option<u16>,
    /// Its order of precedence.
    pub precedence: u8,
    /// Whether it is active.
    pub active: bool,
}

impl ConstraintSystem {
    /// The edges of `body` in order (the body at the other end, helpers at their global
    /// index after the user bodies) with the constraints on each in attach order: the
    /// view the system's quick checks and kind tests walk.
    #[must_use]
    pub fn edge_report(&self, body: usize) -> Vec<(usize, Vec<EdgeEntry>)> {
        let links = self.links();
        links
            .edges(body)
            .iter()
            .map(|(o, ks)| {
                let entries = ks
                    .iter()
                    .map(|&k| {
                        let l = &links.all[k];
                        EdgeEntry {
                            owner: l.owner,
                            piece: l.piece,
                            code: if l.piece {
                                body_kinds::piece_code(&l.c)
                            } else {
                                body_kinds::type_code(&l.c)
                            },
                            precedence: l.prec,
                            active: self.link_active(l),
                        }
                    })
                    .collect();
                (*o, entries)
            })
            .collect()
    }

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
                | C::SignedPointLineLimit { .. } => 1,
                C::Angle { mode, .. } => mode.code(),
                C::TangentLineCircle { mode, .. } => *mode,
                _ => 0,
            },
        }
    }

    /// Whether `link` is active: a system constraint's flag, a piece's owner's; a group's
    /// children always.
    pub(super) fn link_active(&self, link: &Link) -> bool {
        link.owner.is_none_or(|o| {
            if link.piece
                && self
                    .prepared
                    .get(&o)
                    .is_some_and(|p| matches!(p.shape, super::compound::Shape::Bound { .. }))
            {
                return false;
            }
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
            let sub = p.nested.iter().find(|(k, _)| *k == i).map(|&(_, sub)| sub);
            let prec = match sub {
                Some(sub) => self.nested_precedence(sub, piece),
                None => self.stored_piece_precedence(*seq, piece),
            };
            if let Some(r) = self.resolved(piece) {
                out.push(Link {
                    seq: *seq,
                    c: r,
                    owner: Some(owner),
                    piece: true,
                    prec,
                });
            }
            if let Some(sub) = sub {
                self.push_pieces(owner, sub, piece, out);
            }
        }
    }

    /// The precedence of a piece or a group's child when it is made: its family's, an
    /// angle's by its value (see the module notes).
    pub(super) fn piece_precedence(&self, c: &Constraint2D) -> u8 {
        let code = body_kinds::piece_code(c);
        if code == Some(body_kinds::code::ANGLE) {
            return self.angle_precedence(c);
        }
        creation_precedence(code)
    }

    /// The precedence of the piece made with attach order `seq`: as last set, else as
    /// made.
    pub(super) fn stored_piece_precedence(&self, seq: u64, c: &Constraint2D) -> u8 {
        self.piece_precs
            .get(&seq)
            .copied()
            .unwrap_or_else(|| self.piece_precedence(c))
    }

    /// The precedence of the compound nested under `sub`: as last set, else as made.
    fn nested_precedence(&self, sub: usize, c: &Constraint2D) -> u8 {
        self.precedences
            .get(&sub)
            .copied()
            .unwrap_or_else(|| self.piece_precedence(c))
    }

    /// The precedence of system constraint `id`: as last set, else its family's.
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
        let Some(s) = c.angle_spec() else {
            return 2;
        };
        let (kind, value) = (s.ty.code(), s.value);
        if !multiple_of_pi(value, self.angular_tolerance()) {
            2
        } else if kind == 0 || kind == 3 {
            0
        } else {
            1
        }
    }

    /// Sets the precedence of a constraint built just now (system constraint `id`, or the
    /// compound nested under `id` when `nested`; see the module notes): an angle's from
    /// its value.
    pub(super) fn settle_precedence(&mut self, id: usize, c: &Constraint2D, nested: bool) {
        if body_kinds::type_code(c) == Some(body_kinds::code::ANGLE) && !nested {
            let prec = self.angle_precedence(c);
            self.precedences.insert(id, prec);
        }
    }

    /// Lowers the precedence of compound `id` (nested under `id` when `nested`) to that of
    /// its piece made with attach order `seq` (a compound nested under `sub`) when the
    /// piece's is less.
    pub(super) fn lower_to_piece(
        &mut self,
        id: usize,
        seq: u64,
        piece: &Constraint2D,
        sub: Option<usize>,
        nested: bool,
    ) {
        let own = match (nested, self.constraint(id)) {
            (false, Some(c)) => self.precedence_of(id, &c.clone()),
            _ => self.precedences.get(&id).copied().unwrap_or(COMPOUND),
        };
        let p = match sub {
            Some(sub) => self.nested_precedence(sub, piece),
            None => self.stored_piece_precedence(seq, piece),
        };
        self.precedences.insert(id, own.min(p));
    }

    /// Gives every piece of compound `id` that has no precedence yet its precedence as
    /// made, in piece order, each followed by the shared-point step of
    /// [`Self::shared_point`].
    pub(super) fn place_pieces(&mut self, id: usize, c: &Constraint2D) {
        let Some(p) = self.prepared.get(&id) else {
            return;
        };
        let own = self.seq_of(id);
        let fresh: Vec<(u64, Constraint2D, bool)> = p
            .pieces
            .iter()
            .filter(|(seq, piece)| !(*seq == own && piece == c))
            .filter(|(seq, _)| !self.piece_precs.contains_key(seq))
            .map(|(seq, piece)| (*seq, piece.clone(), p.flagged.contains(seq)))
            .collect();
        for (seq, piece, flagged) in fresh {
            let made = if flagged {
                FLAGGED_POINT_ON_LINE
            } else {
                self.piece_precedence(&piece)
            };
            self.piece_precs.insert(seq, made);
            if let Some(r) = self.resolved(&piece) {
                self.shared_point(PrecKey::Piece(seq), &r);
            }
        }
    }

    /// Forgets the precedences of the pieces of compound `id`.
    pub(super) fn forget_pieces(&mut self, id: usize) {
        if let Some(p) = self.prepared.get(&id) {
            for (seq, _) in &p.pieces {
                self.piece_precs.remove(seq);
            }
        }
    }

    /// The shared-point step when a point on a line or a signed point-line distance `c`
    /// (helpers at their global index) is made: every other point on a line and signed
    /// point-line distance, system constraint or piece, that sits on an edge of the body
    /// of `c`'s point with its own point on that body at the same position (within the
    /// linear tolerance) takes precedence 4, and so does `c` when there is one.
    pub(super) fn shared_point(&mut self, new: PrecKey, c: &Constraint2D) {
        if !point_on_line_family(c) {
            return;
        }
        let g = self.geometries(c);
        let Some(&(body, Geo::Point(at))) = g.first() else {
            return;
        };
        let lin = self.linear_tolerance();
        let candidates: Vec<(PrecKey, Constraint2D)> = self
            .constraints
            .iter()
            .map(|(h, k)| (PrecKey::Id(h.id), k.clone()))
            .chain(self.prepared.values().flat_map(|p| {
                p.pieces
                    .iter()
                    .filter(|(seq, _)| self.piece_precs.contains_key(seq))
                    .map(|(seq, piece)| (PrecKey::Piece(*seq), piece.clone()))
            }))
            .collect();
        let mut matched: Vec<PrecKey> = Vec::new();
        for (key, k) in candidates {
            if key == new || !point_on_line_family(&k) {
                continue;
            }
            let Some(r) = self.resolved(&k) else {
                continue;
            };
            let kg = self.geometries(&r);
            let (Some(&(pb, Geo::Point(p))), Some(&(lb, _))) = (kg.first(), kg.get(1)) else {
                continue;
            };
            // On an edge of `body`, with its point on `body` at the same place.
            if pb != body || lb == body || p.minus(at).len() > lin {
                continue;
            }
            matched.push(key);
        }
        if matched.is_empty() {
            return;
        }
        matched.push(new);
        for key in matched {
            match key {
                PrecKey::Id(id) => {
                    self.precedences.insert(id, SHARED_POINT);
                }
                PrecKey::Piece(seq) => {
                    self.piece_precs.insert(seq, SHARED_POINT);
                }
            }
        }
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

/// What the system keeps a precedence for: a system constraint or a nested compound by
/// id, a piece by its attach order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum PrecKey {
    Id(usize),
    Piece(u64),
}

/// The precedence of a point on a line or a signed point-line distance that shares its
/// point with another (see [`ConstraintSystem::shared_point`]).
const SHARED_POINT: u8 = 4;

/// The precedence of a compound when it is made.
const COMPOUND: u8 = 14;

/// The precedence of a point on a line made by the builders that mark it (see the module
/// notes).
pub(super) const FLAGGED_POINT_ON_LINE: u8 = 5;

/// Whether `c` is a point on a line or a signed point-line distance.
fn point_on_line_family(c: &Constraint2D) -> bool {
    matches!(
        body_kinds::piece_code(c),
        Some(body_kinds::code::POINT_ON_LINE | body_kinds::code::SIGNED_POINT_LINE)
    )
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
                value: 0.0,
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
            Constraint2D::angle(
                pair(1, 2),
                Local::dir(1.0, 0.0),
                Local::dir(1.0, 0.0),
                3,
                0.0,
                0,
            ),
        );
        let right = add(
            &mut s,
            Constraint2D::angle(
                pair(1, 3),
                Local::dir(1.0, 0.0),
                Local::dir(0.0, 1.0),
                3,
                FRAC_PI_2,
                0,
            ),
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

    /// Body `k`'s edges as (other body, `H` for a helper; the type code and precedence of
    /// each constraint on the edge).
    fn edges_of(s: &ConstraintSystem, k: usize) -> Vec<(String, Vec<(u16, u8)>)> {
        s.edge_report(k)
            .into_iter()
            .map(|(o, es)| {
                let name = if o >= s.body_count() {
                    "H".to_string()
                } else {
                    o.to_string()
                };
                (
                    name,
                    es.iter()
                        .map(|e| (e.code.unwrap_or(0), e.precedence))
                        .collect(),
                )
            })
            .collect()
    }

    fn e(o: &str, cs: &[(u16, u8)]) -> (String, Vec<(u16, u8)>) {
        (o.to_string(), cs.to_vec())
    }

    /// Points (1, y1) on body 1 and (−1, 0) on body 2 mirrored about the y axis carried by
    /// body 3.
    fn mirror(s: &mut ConstraintSystem, y1: f64) -> usize {
        add(
            s,
            Constraint2D::MirroredPoints {
                geom: pair(1, 2),
                local1: Local::pt(1.0, y1),
                local2: Local::pt(-1.0, 0.0),
                line1: Local::pt(0.0, 0.0),
                line1_body: 3,
                line2: Local::pt(0.0, 1.0),
                line2_body: 3,
                value: 0.0,
            },
        )
    }

    /// A zero point-line distance from point `p` of body `pb` to the line through `o`
    /// along `d` on body `lb`.
    fn on_line(
        s: &mut ConstraintSystem,
        pb: usize,
        p: (f64, f64),
        lb: usize,
        o: (f64, f64),
        d: (f64, f64),
    ) -> usize {
        add(
            s,
            Constraint2D::PointLineDistance {
                geom: pair(pb, lb),
                point: Local::pt(p.0, p.1),
                point_body: pb,
                line1: Local::pt(o.0, o.1),
                line1_body: lb,
                line2: Local::pt(o.0 + d.0, o.1 + d.1),
                line2_body: lb,
                value: 0.0,
            },
        )
    }

    #[test]
    fn bounded_point_distances_keep_the_helper_coincidences_inactive() {
        use crate::constraints::DistanceMode;
        for mode in [DistanceMode::AtMost, DistanceMode::AtLeast] {
            let mut s = bodies(3);
            let id = add(
                &mut s,
                Constraint2D::PointPointDistance {
                    geom: pair(1, 2),
                    local1: Local::pt(0., 0.),
                    local2: Local::pt(2., 0.),
                    value: 1.,
                    signed: false,
                    dir: Local::dir(1., 0.),
                },
            );
            s.set_distance_mode(id, mode).unwrap();
            s.initialize();
            for b in [1, 2] {
                let report = s.edge_report(b);
                assert_eq!(report[0].1[0].precedence, 3);
                assert!(report[0].1[0].active);
                assert_eq!(report[1].0, 3);
                let piece = &report[1].1[0];
                assert_eq!(
                    (piece.code, piece.precedence, piece.active),
                    (Some(0x4a), 3, false)
                );
            }
            assert_eq!(s.all_constraints_met(), mode == DistanceMode::AtLeast);
            s.set_distance_mode(id, DistanceMode::Equal).unwrap();
            s.initialize();
            assert!(s.edge_report(1)[1].1[0].active);
        }
    }

    #[test]
    fn least_motion_separates_coincident_points_at_a_movable_line_intersection() {
        let mut s = bodies(5);
        on_line(&mut s, 1, (0., 0.), 2, (0., 0.), (1., 0.));
        on_line(&mut s, 1, (0., 0.), 3, (0., 0.), (0., 1.));
        let h = add(
            &mut s,
            Constraint2D::PointPointDistance {
                geom: pair(0, 1),
                local1: Local::pt(0., 0.),
                local2: Local::pt(0., 0.),
                value: 1.,
                signed: false,
                dir: Local::dir(1., 0.),
            },
        );
        let result = s.least_motion_solve_with(Some(h), &[], 0x480002, true, false, 0.0002, true);
        assert_eq!(result.status, crate::system::ConstraintStatus::Solved);
        let b = s.body(1).unwrap();
        assert!((b.x.hypot(b.y) - 1.).abs() < 1e-6);
        assert!(s.all_constraints_met());
    }

    #[test]
    fn a_point_symmetry_builds_a_helper_and_a_pair_of_equal_distances() {
        let mut s = bodies(5);
        mirror(&mut s, 0.0);
        s.initialize();
        assert_eq!(
            edges_of(&s, 1),
            vec![
                e("2", &[(0x53, 1)]),
                e("H", &[(0x49, 5)]),
                e("3", &[(0x4f, 13)])
            ]
        );
        assert_eq!(
            edges_of(&s, 3),
            vec![
                e("H", &[(0x48, 1)]),
                e("1", &[(0x4f, 13)]),
                e("2", &[(0x4f, 13)])
            ]
        );
    }

    #[test]
    fn the_value_of_a_point_symmetry_chooses_its_pieces() {
        // Above the tolerance: the pair of equal distances alone.
        let mut s = bodies(5);
        let m = mirror(&mut s, 0.5);
        s.set_value(m, 0.5).unwrap();
        s.initialize();
        assert_eq!(
            edges_of(&s, 1),
            vec![e("2", &[(0x53, 13)]), e("3", &[(0x4f, 13)])]
        );
        // Below the negative tolerance: the helper alone.
        let mut s = bodies(5);
        let m = mirror(&mut s, 0.5);
        s.set_value(m, -0.5).unwrap();
        s.initialize();
        assert_eq!(
            edges_of(&s, 1),
            vec![e("2", &[(0x53, 1)]), e("H", &[(0x49, 5)])]
        );
        assert_eq!(edges_of(&s, 3), vec![e("H", &[(0x48, 1)])]);
    }

    #[test]
    fn a_point_symmetry_on_a_shared_line_holds_that_line_perpendicular() {
        let mut s = bodies(7);
        on_line(&mut s, 1, (1.0, 0.0), 4, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 2, (-1.0, 0.0), 4, (0.0, 0.0), (1.0, 0.0));
        mirror(&mut s, 0.0);
        s.initialize();
        assert_eq!(edges_of(&s, 3)[0], e("4", &[(0x48, 2)]));
        assert_eq!(
            edges_of(&s, 1)[1..],
            [e("2", &[(0x53, 2)]), e("3", &[(0x4f, 13)])]
        );
        // An angle between the two line bodies leaves the helper build.
        let mut s = bodies(7);
        on_line(&mut s, 1, (1.0, 0.0), 4, (0.0, 0.0), (1.0, 0.0));
        on_line(&mut s, 2, (-1.0, 0.0), 4, (0.0, 0.0), (1.0, 0.0));
        add(
            &mut s,
            Constraint2D::angle(
                pair(3, 4),
                Local::dir(0.0, 1.0),
                Local::dir(1.0, 0.0),
                3,
                -FRAC_PI_2,
                0,
            ),
        );
        mirror(&mut s, 0.0);
        s.initialize();
        assert!(edges_of(&s, 1).iter().any(|(o, _)| o == "H"));
        for body in [1, 2] {
            assert_eq!(edges_of(&s, body)[0], e("4", &[(0x51, 4), (0x49, 4)]));
        }
    }

    #[test]
    fn points_held_apart_are_fixed_on_the_line_body() {
        let mut s = bodies(7);
        let apart = add(
            &mut s,
            Constraint2D::PointPointDistance {
                geom: pair(1, 2),
                local1: Local::pt(1.0, 0.5),
                local2: Local::pt(-1.0, 0.5),
                value: 2.0,
                signed: false,
                dir: Local::dir(-1.0, 0.0),
            },
        );
        on_line(&mut s, 1, (1.0, 0.5), 3, (0.0, 0.5), (1.0, 0.0));
        on_line(&mut s, 2, (-1.0, 0.5), 3, (0.0, 0.5), (1.0, 0.0));
        let m = add(
            &mut s,
            Constraint2D::MirroredPoints {
                geom: pair(1, 2),
                local1: Local::pt(1.0, 0.5),
                local2: Local::pt(-1.0, 0.5),
                line1: Local::pt(0.0, 0.0),
                line1_body: 3,
                line2: Local::pt(0.0, 1.0),
                line2_body: 3,
                value: 0.0,
            },
        );
        s.initialize();
        for body in [1, 2] {
            assert_eq!(
                edges_of(&s, body)[1],
                e("3", &[(0x51, 6), (0x4a, 3), (0x49, 6)])
            );
        }
        let fixed = |s: &ConstraintSystem, x: f64| {
            let links = s.links();
            let pieces: Vec<_> = links
                .all
                .iter()
                .filter(|l| l.owner == Some(m) && l.piece)
                .map(|l| l.c.clone())
                .collect();
            assert_eq!(
                pieces,
                vec![
                    Constraint2D::CoincidentPoints {
                        geom: pair(1, 3),
                        local1: Local::pt(1.0, 0.5),
                        local2: Local::pt(x, 0.5),
                    },
                    Constraint2D::CoincidentPoints {
                        geom: pair(2, 3),
                        local1: Local::pt(-1.0, 0.5),
                        local2: Local::pt(-x, 0.5),
                    },
                ]
            );
        };
        fixed(&s, 1.0);
        // A new distance builds the symmetry again at once.
        s.set_value(apart, 3.0).unwrap();
        fixed(&s, 1.5);
    }
}
