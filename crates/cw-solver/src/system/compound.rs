//! Compound constraints: the constraints the solver replaces by pieces on internal helper
//! bodies.
//!
//! At the start of every solve call a preparation pass visits every constraint (an
//! inactive compound is skipped and left as it is). A constraint is (re)built when its value moved by at least the linear tolerance since the
//! last build (a new constraint starts at [`UNBUILT`], so its first solve builds it) or its
//! sense changed: the build drops the constraint's old helper bodies and pieces and makes
//! new ones from the current world geometry. Every constraint is then re-projected: the
//! pieces are re-snapped to the current geometry without being replaced.
//!
//! A helper body starts at the identity pose, so piece geometry on it is stored at its
//! world coordinates at build time. Helpers sit after the user bodies (in creation order)
//! and never show in the public body queries; the solve gives them columns like any moving
//! body. The parent of a compound contributes no rows and no error: it is met when every
//! piece is met.
//!
//! The forms:
//! - unsigned point-point distance `v`: below the linear tolerance a coincidence of the two
//!   points; otherwise a stick helper with point A coincident with the stick at A and the
//!   stick end `A + v·dir(AB)` coincident with B (`dir` is `(1, 0)` when the points are
//!   within the angular tolerance of each other);
//! - signed point-point distance: when `|v|` is at least the linear tolerance and the points
//!   are farther apart than the angular tolerance, a moving stick and a grounded reference
//!   helper, the two coincidences, and two oriented-angle limits between the stick and the
//!   reference keeping the stick from turning within `10·ang` of a half turn; otherwise the
//!   unsigned form;
//! - unsigned point-line distance `v` (line points on one body): below the linear tolerance
//!   the point on the line; otherwise a stick helper with the point coincident with the
//!   stick and a collinear pair (the stick line parallel to the line, its origin
//!   `Q = P + v·unit(F − P)` on the line, `F` the foot of `P`; the left normal when `P` is
//!   on the line).

use super::body_kinds::{Geo, same_point};
use super::{ConstraintSystem, Snapshot};
use crate::constraints::{BodyPair, Constraint2D, Ctx, DistanceMode, Local};
use crate::geom::V2;
use crate::rigid::RigidBody;

/// Body indices at or above this value in a stored piece name helper bodies by their key
/// (`HELPER_BASE + key`).
pub(super) const HELPER_BASE: usize = usize::MAX / 2;

/// The ids of nested compounds (a compound built as a piece of another) start here, above
/// every handle id.
pub(super) const SUB_BASE: usize = usize::MAX / 4;

/// The cached value of a constraint that was never built.
pub(super) const UNBUILT: f64 = 999_999_999.0;

/// An internal helper body, the constraint that owns it and its key.
#[derive(Clone, Debug)]
pub(super) struct Helper {
    pub owner: usize,
    pub key: usize,
    pub body: RigidBody,
    /// Made by a group constraint (a group helper in the body tree).
    pub group: bool,
    /// The bodies the helper stands for, each once, in the order its maker named them
    /// (stored references: a helper as `HELPER_BASE + key`). The quick checks read the
    /// last one.
    pub stands_for: Vec<usize>,
    /// Its creation stamp, on the same count as the user bodies'.
    pub born: u64,
    /// Its geometry kind (see [`ConstraintSystem::initialize`]).
    pub kind: super::body_kinds::BodyKind,
}

/// What the preparation pass knows of one constraint.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Prepared {
    /// The value at the last build.
    pub value: f64,
    /// The sense at the last build.
    pub sense: bool,
    /// The kind of the constraint built (a compound may stand in for another kind).
    pub kind: &'static str,
    /// Whether the radii counted as fixed at the last build.
    pub fixed: bool,
    /// The pieces with their attach order; empty for a constraint solved as itself.
    pub pieces: Vec<(u64, Constraint2D)>,
    pub shape: Shape,
    /// The pieces that are compounds themselves: piece index and the nested id they are
    /// prepared under.
    pub nested: Vec<(usize, usize)>,
    /// The points on a line among the pieces (by attach order) that their builder marks:
    /// they are made with precedence 5 rather than their family's.
    pub flagged: Vec<u64>,
}

/// Which piece layout a build made (the re-projection reads it).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Shape {
    /// No pieces: the constraint is solved as itself.
    Direct,
    /// No pieces and never met: it contributes no rows (a symmetry of two points on the
    /// line's own body).
    Empty,
    /// Pieces made when the constraint was created and kept by every later build (a
    /// symmetry of two points on one body).
    Kept,
    /// Pieces that are never re-snapped.
    Single,
    /// The bound supplies the one-sided row; the two coincidences on
    /// its distance helper are inactive until an equality is requested.
    Bound { value: f64, at_most: bool },
    /// One circle with a fixed radius carries the contact on its rim.
    CircleContact { fixed: usize, radius: f64 },
    /// Point-point stick: `[A ~ stick, stick end ~ B]`.
    Stick { value: f64 },
    /// Signed point-point stick: `[A ~ stick, stick end ~ B, lower limit, upper limit]`.
    SignedStick { value: f64 },
    /// Point-line stick: `[P ~ stick, stick line parallel, stick origin on the line]`,
    /// starting at piece `at`, against the line on `line_body`.
    LineStick {
        value: f64,
        at: usize,
        line_body: usize,
    },
}

/// See [`ConstraintSystem::point_and_line`].
type PointAndLine = (usize, V2<f64>, usize, V2<f64>, V2<f64>);

/// The inverse of a pose `(p0, p1, tx, ty)` applied to a world point.
pub(super) fn to_local(pose: [f64; 4], w: V2<f64>) -> Local {
    let [p0, p1, tx, ty] = pose;
    // [[p0, p1], [−p1, p0]]⁻¹ = [[p0, −p1], [p1, p0]] / (p0² + p1²).
    let det = p0 * p0 + p1 * p1;
    let (dx, dy) = (w.x - tx, w.y - ty);
    Local::pt((p0 * dx - p1 * dy) / det, (p1 * dx + p0 * dy) / det)
}

/// A world direction in the frame of a pose (normalised).
fn dir_to_local(pose: [f64; 4], w: V2<f64>) -> Local {
    let o = to_local(pose, V2::new(0.0, 0.0));
    let e = to_local(pose, w);
    let (x, y) = (e.x - o.x, e.y - o.y);
    let l = x.hypot(y);
    if l > 0.0 {
        Local::dir(x / l, y / l)
    } else {
        Local::dir(x, y)
    }
}

fn pair(a: usize, b: usize) -> BodyPair {
    BodyPair {
        body_a: Some(a),
        body_b: Some(b),
    }
}

fn coincidence(a: usize, la: Local, b: usize, lb: Local) -> Constraint2D {
    Constraint2D::CoincidentPoints {
        geom: pair(a, b),
        local1: la,
        local2: lb,
    }
}

fn lp(v: V2<f64>) -> Local {
    Local::pt(v.x, v.y)
}

impl ConstraintSystem {
    /// The world position of a local point on a user body or a helper (by global index).
    pub(super) fn world_point(&self, body: usize, l: Local) -> V2<f64> {
        let Some(g) = self.global_body(body) else {
            return V2::new(l.x, l.y);
        };
        self.state().ctx().pose(g).point(l)
    }

    /// The pose unknowns of a body or helper (a helper by key; a helper just made sits at
    /// the identity pose).
    pub(super) fn pose_of(&self, body: usize) -> [f64; 4] {
        let Some(g) = self.global_body(body) else {
            return [1.0, 0.0, 0.0, 0.0];
        };
        self.state().poses[g]
    }

    /// The global index of a stored body reference: a user body as is, a helper
    /// (`HELPER_BASE + key`) by its key.
    pub(super) fn global_body(&self, body: usize) -> Option<usize> {
        if body < HELPER_BASE {
            return Some(body);
        }
        self.helpers
            .iter()
            .position(|h| h.key == body - HELPER_BASE)
            .map(|i| self.bodies.len() + i)
    }

    /// A stored piece with its helper references turned into global indices (none when a
    /// helper it names is gone).
    pub(super) fn resolved(&self, c: &Constraint2D) -> Option<Constraint2D> {
        let mut c = c.clone();
        let ok = std::cell::Cell::new(true);
        c.map_bodies(|b| {
            self.global_body(b).unwrap_or_else(|| {
                ok.set(false);
                0
            })
        });
        ok.get().then_some(c)
    }

    /// The body a stored reference names (a helper by key; a missing helper reads as a
    /// fresh moving body).
    fn stored_body(&self, body: usize) -> &RigidBody {
        static FRESH: std::sync::OnceLock<RigidBody> = std::sync::OnceLock::new();
        match self.global_body(body) {
            Some(g) => self.any_body(g),
            None => FRESH.get_or_init(|| RigidBody::new(usize::MAX, 0.0, 0.0, 0.0)),
        }
    }

    /// Whether user body `b` can move (neither grounded nor externally driven) and no
    /// active constraint is attached to it (a tangency's tangent point does not attach
    /// the tangency to the point's body).
    fn unconstrained_free_body(&self, b: usize) -> bool {
        let body = self.stored_body(b);
        if body.grounded || body.externally_driven {
            return false;
        }
        !self.constraints.iter().any(|(h, c)| {
            let attached = match c {
                Constraint2D::TangentLineCircle { geom, .. } => {
                    geom.body_a == Some(b) || geom.body_b == Some(b)
                }
                _ => c.bodies().contains(&b),
            };
            h.active && attached
        })
    }

    /// Appends a helper body for `owner` placed at `at` (unturned); returns its key.
    pub(super) fn new_helper_at(&mut self, owner: usize, grounded: bool, at: V2<f64>) -> usize {
        let key = self.new_helper(owner, grounded);
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.body.x = at.x;
            h.body.y = at.y;
        }
        key
    }

    /// The global index of an owner's helper ordinal.
    fn helper_index(&self, owner: usize, ordinal: usize) -> Option<usize> {
        self.helpers
            .iter()
            .enumerate()
            .filter(|(_, h)| h.owner == owner)
            .nth(ordinal)
            .map(|(i, _)| self.bodies.len() + i)
    }

    /// Appends a helper body for `owner` at the identity pose; returns its key.
    fn new_helper(&mut self, owner: usize, grounded: bool) -> usize {
        let key = self.next_helper_key;
        self.next_helper_key += 1;
        let mut body = RigidBody::new(usize::MAX, 0.0, 0.0, 0.0);
        body.set_grounded(grounded);
        let born = self.next_birth;
        self.next_birth += 1;
        self.helpers.push(Helper {
            owner,
            key,
            body,
            group: false,
            stands_for: Vec::new(),
            born,
            kind: super::body_kinds::BodyKind::None,
        });
        key
    }

    /// Marks the piece with attach order `seq` of the build in progress as a point on a
    /// line its builder marks (see [`super::edges`]).
    fn flag_piece(&mut self, seq: u64) {
        self.building_flagged.push(seq);
    }

    /// A point-on-line piece that takes precedence over ordinary projections.
    fn flagged_projection(&mut self) -> u64 {
        let seq = self.next_seq();
        self.flag_piece(seq);
        seq
    }

    /// Records the bodies helper `key` stands for (stored references), each kept once in
    /// the order given.
    pub(super) fn set_stands_for(&mut self, key: usize, bodies: &[usize]) {
        if let Some(h) = self.helpers.iter_mut().find(|h| h.key == key) {
            h.stands_for.clear();
            for &b in bodies {
                if !h.stands_for.contains(&b) {
                    h.stands_for.push(b);
                }
            }
        }
    }

    /// The next attach order.
    fn next_seq(&mut self) -> u64 {
        self.next_seq += 1;
        self.next_seq
    }

    /// Drops every helper body and the pieces of constraint `id`, and every compound
    /// nested in it.
    pub(super) fn drop_compound(&mut self, id: usize) {
        self.helpers.retain(|h| h.owner != id);
        self.forget_pieces(id);
        if id >= SUB_BASE {
            self.precedences.remove(&id);
        }
        if let Some(p) = self.prepared.remove(&id) {
            for (_, sub) in p.nested {
                self.drop_compound(sub);
            }
        }
    }

    /// The preparation pass at the start of a solve call: build what changed, then
    /// re-project every constraint.
    pub(super) fn prepare(&mut self) {
        self.prepare_dimensions();
        // An at-most distance whose value is zero is an equal distance from now on.
        let zeroed: Vec<usize> = self
            .modes
            .iter()
            .filter(|(id, (mode, _))| {
                *mode == DistanceMode::AtMost && self.value(**id) == Some(0.0)
            })
            .map(|(id, _)| *id)
            .collect();
        for id in zeroed {
            self.modes.remove(&id);
        }
        self.build_all();
    }

    /// Builds again every group and constraint that changed since its last build (see
    /// [`Self::build_all`]).
    pub fn rebuild(&mut self) {
        self.build_all();
    }

    /// Builds every group, then every constraint (see [`Self::prepare_one`]).
    pub(super) fn build_all(&mut self) {
        // Groups are built before any constraint is prepared.
        self.build_groups();
        let items: Vec<(usize, Constraint2D, bool)> = self
            .constraints
            .iter()
            .map(|(h, c)| (h.id, c.clone(), h.sense))
            .collect();
        // Each endpoint visits its own edges. An earlier visit can lower a
        // piece's precedence, which its owner picks up on the next visit.
        // Keep edge and attachment order for ties.
        let indices: std::collections::HashMap<_, _> = items
            .iter()
            .enumerate()
            .map(|(k, (id, _, _))| (*id, k))
            .collect();
        let mut visited = vec![false; items.len()];
        let links = self.links();
        for body in 0..self.bodies.len() {
            let mut order: Vec<_> = links
                .edges(body)
                .iter()
                .flat_map(|(_, ks)| ks)
                .filter_map(|&k| {
                    let l = &links.all[k];
                    if l.piece {
                        return None;
                    }
                    indices.get(&l.owner?).copied()
                })
                .collect();
            order.sort_by_key(|&k| self.precedence_of(items[k].0, &items[k].1));
            for k in order {
                let (id, c, sense) = &items[k];
                self.prepare_one(*id, c, *sense);
                visited[k] = true;
            }
        }
        // Single-body constraints and unresolved compounds have no edge.
        for ((id, c, sense), seen) in items.into_iter().zip(visited) {
            if !seen {
                self.prepare_one(id, &c, sense);
            }
        }
    }

    /// Prepares one constraint (a handle, or a compound nested in another under its
    /// nested id): rebuilds it when its value, sense, kind or radii state changed since the
    /// last build, re-projects its pieces, then prepares the compounds among its pieces in
    /// piece order.
    fn prepare_one(&mut self, id: usize, c: &Constraint2D, sense: bool) {
        let nested_id = id >= SUB_BASE;
        let compound = super::edges::is_compound(super::body_kinds::type_code(c));
        // An inactive compound is left as it is.
        if compound && !nested_id && !self.is_active(id) {
            return;
        }
        let lin = self.tol.linear_tolerance();
        let fixed = self.radii_fixed(c);
        let base = self.effective(c);
        let c = match self.dimensioned(id, &base) {
            Some(d) => d,
            None => self.moded(id, base),
        };
        let value = c.value().unwrap_or(0.0);
        let kind = c.kind_name();
        // A constraint never built compares against the sentinel value.
        let rebuild = match self.prepared.get(&id) {
            None => (UNBUILT - value).abs() >= lin,
            Some(p) => {
                let changed = match (p.shape, &c) {
                    (
                        Shape::Bound { value, at_most },
                        Constraint2D::PointPointLimit {
                            value: v,
                            at_most: m,
                            ..
                        },
                    ) => value != *v || at_most != *m,
                    (Shape::CircleContact { fixed, radius }, _) => self
                        .single_variable_circle(&c)
                        .is_none_or(|(f, _, r)| fixed != f || (radius - r).abs() >= lin),
                    _ => self.single_variable_circle(&c).is_some(),
                };
                changed
                    || (p.value - value).abs() >= lin
                    || p.sense != sense
                    || p.kind != kind
                    || p.fixed != fixed
            }
        };
        if rebuild {
            self.rebuild_compound(id, &c, value, sense, fixed);
        }
        self.reproject(id, &c);
        self.link_line_ellipse(id, &c);
        self.resnap_param(&c);
        self.resnap_circle_ellipse(id, &c);
        self.resnap_tangent_ellipses(&c);
        self.resnap_host_tangency(&c);
        if rebuild {
            self.settle_precedence(id, &c, nested_id);
        }
        // A compound prepares its pieces in order (the nested compounds among them),
        // each time taking the least of its own precedence and the piece's.
        let pieces: Vec<(usize, u64, Constraint2D, Option<usize>)> = self
            .prepared
            .get(&id)
            .map(|p| {
                p.pieces
                    .iter()
                    .enumerate()
                    .map(|(i, (seq, piece))| {
                        let sub = p.nested.iter().find(|(k, _)| *k == i).map(|&(_, s)| s);
                        (i, *seq, piece.clone(), sub)
                    })
                    .collect()
            })
            .unwrap_or_default();
        for (_, seq, piece, sub) in pieces {
            if let Some(sub) = sub {
                self.prepare_one(sub, &piece, false);
            }
            if compound && !(seq == self.seq_of(id) && piece == c) {
                self.lower_to_piece(id, seq, &piece, sub, nested_id);
            }
        }
    }

    /// What a new value of constraint `id` sets off (a constraint driven by a dimension
    /// variable sets off nothing): every symmetry of two points last built held apart
    /// (see [`Self::mirrored_points`]) is built again at once when it is among
    /// - for an unsigned point-point distance, the active system constraints between its
    ///   two bodies;
    /// - for a signed point-line distance with its point on `P` and its line on `M`: for
    ///   each active zero point-line distance on `M` (an equality, no dimension variable)
    ///   to a body `O`, when `P` and `O` sit on a shared line of a body `L`
    ///   ([`Self::shared_line_body`]) and the first active constraint between `L` and `M`
    ///   meeting it is an angle of ±π/2 (an equality, within the linear tolerance, no
    ///   dimension variable), the active system constraints between `P` and `O`.
    pub(super) fn after_value_change(&mut self, id: usize) {
        use super::body_kinds::code as k;
        let Some(c) = self.constraint(id).and_then(|c| self.resolved(c)) else {
            return;
        };
        if self.driven_by_variable(id, &c) {
            return;
        }
        let lin = self.tol.linear_tolerance();
        let bodies = c.bodies();
        let targets: Vec<usize> = match super::body_kinds::type_code(&c) {
            Some(k::POINT_POINT) => match (bodies.first(), bodies.get(1)) {
                (Some(&a), Some(&b)) => self.body_constraints(a, Some(b), true),
                _ => return,
            },
            Some(k::SIGNED_POINT_LINE) => {
                let Some((p, _, m, _, _)) = self.point_and_line(&c) else {
                    return;
                };
                let mut out = Vec::new();
                for id2 in self.body_constraints(m, None, true) {
                    let Some(c2) = self.constraint(id2).and_then(|c2| self.resolved(c2)) else {
                        continue;
                    };
                    if !self.zero_point_line(id2, &c2, true) {
                        continue;
                    }
                    let Some(o) = Self::other_body(&c2, m) else {
                        continue;
                    };
                    let Some(l) = self.shared_line_body(p, o, None) else {
                        continue;
                    };
                    let perpendicular = self.first_on(l, Some(m), |id3, c3| {
                        self.plain_of(id3, c3, k::ANGLE, true)
                            && c3.angle_spec().is_some_and(|s| {
                                (s.value.abs() - std::f64::consts::FRAC_PI_2).abs() < lin
                            })
                    });
                    if perpendicular.is_some() {
                        out.extend(self.body_constraints(p, Some(o), true));
                    }
                }
                out
            }
            _ => return,
        };
        for t in targets {
            if !self.held_apart.contains(&t) {
                continue;
            }
            let Some((sense, c0)) = self
                .constraints
                .iter()
                .find(|(h, _)| h.id == t)
                .map(|(h, c)| (h.sense, c.clone()))
            else {
                continue;
            };
            let fixed = self.radii_fixed(&c0);
            let base = self.effective(&c0);
            let form = match self.dimensioned(t, &base) {
                Some(d) => d,
                None => self.moded(t, base),
            };
            let value = form.value().unwrap_or(0.0);
            self.rebuild_compound(t, &form, value, sense, fixed);
        }
    }

    /// Builds constraint `id` (its form `c` for this preparation) afresh: drops its pieces,
    /// helpers and nested compounds, runs the builder, records the build and places the
    /// pieces on their edges.
    fn rebuild_compound(
        &mut self,
        id: usize,
        c: &Constraint2D,
        value: f64,
        sense: bool,
        fixed: bool,
    ) {
        let kind = c.kind_name();
        self.forget_pieces(id);
        let kept = self.prepared.get(&id).cloned();
        self.helpers.retain(|h| h.owner != id);
        if let Some(old) = &kept {
            for (_, sub) in &old.nested {
                self.drop_compound(*sub);
            }
        }
        self.building_flagged.clear();
        let (shape, pieces) = self.build(id, c);
        let flagged = std::mem::take(&mut self.building_flagged);
        let nested: Vec<(usize, usize)> = pieces
            .iter()
            .enumerate()
            .filter(|(_, (_, p))| nests(p))
            .map(|(i, _)| {
                let sub = self.next_sub_id;
                self.next_sub_id += 1;
                (i, sub)
            })
            .collect();
        // A nested symmetry on one body makes its pieces when it is made, as a
        // top-level symmetry does when it is added.
        for &(i, sub) in &nested {
            self.build_at_creation(sub, &pieces[i].1);
        }
        self.prepared.insert(
            id,
            Prepared {
                value,
                sense,
                kind,
                fixed,
                pieces,
                shape,
                nested,
                flagged,
            },
        );
        self.place_pieces(id, c);
    }

    /// The re-snap of a curve parameter before the solve: a point on an ellipse (its
    /// parameter not fixed, the radii fixed) moves its parameter to the closest point, searching
    /// from the current parameter.
    fn resnap_param(&mut self, c: &Constraint2D) {
        if let Constraint2D::PointOnEllipse {
            geom,
            point,
            ellipse,
            param,
            fixed: false,
        } = c
            && self.radii_fixed(c)
            && let (Some(a), Some(b)) = (geom.body_a, geom.body_b)
            && *param < self.aux.len()
        {
            let q = self.world_point(a, *point);
            let local = to_local(self.pose_of(b), q);
            self.aux[*param] = ellipse.closest_param(V2::new(local.x, local.y), self.aux[*param]);
        }
        // A point on a B-spline with a free parameter, farther than the linear tolerance
        // from the curve point at its parameter, moves the parameter to the closest point.
        if let Constraint2D::PointOnBSpline {
            geom,
            point,
            curve,
            param,
            fixed: None,
            ..
        } = c
            && let (Some(a), Some(b)) = (geom.body_a, geom.body_b)
            && *param < self.aux.len()
        {
            let lin = self.tol.linear_tolerance();
            let q = self.world_point(a, *point);
            let on = curve.eval(self.aux[*param], lin)[0];
            let at = self.world_point(b, Local::pt(on.x, on.y));
            if q.minus(at).len() > lin {
                let local = to_local(self.pose_of(b), q);
                self.aux[*param] =
                    curve.closest_param(V2::new(local.x, local.y), self.aux[*param], lin);
            }
        }
        // A line tangent to a B-spline records whether the curve's body is grounded; when its
        // line point is farther than the linear tolerance from the curve point, the
        // parameter moves to the curve point closest to the line point and the tangent
        // scale is reset from the derivative there.
        if let Constraint2D::TangentLineBSpline {
            geom,
            line1,
            line2,
            curve,
            aux,
            foot,
            end_bias: None,
            ..
        } = c
            && let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b)
            && aux[2] < self.aux.len()
        {
            let lin = self.tol.linear_tolerance();
            self.aux[aux[2]] = if self.any_body(cb).grounded { 1.0 } else { 0.0 };
            let (lo, hi) = curve.range();
            let q = self.world_point(lb, *foot);
            let on = curve.eval(self.aux[aux[0]].clamp(lo, hi), lin)[0];
            let at = self.world_point(cb, Local::pt(on.x, on.y));
            if q.minus(at).len() > lin {
                let local = to_local(self.pose_of(cb), q);
                let t = curve.closest_param(V2::new(local.x, local.y), self.aux[aux[0]], lin);
                self.aux[aux[0]] = t;
                let d1 = curve.eval(t.clamp(lo, hi), lin)[1];
                let o = self.world_point(cb, Local::pt(0.0, 0.0));
                let w = self.world_point(cb, Local::pt(d1.x, d1.y)).minus(o);
                let dir = self
                    .world_point(lb, *line2)
                    .minus(self.world_point(lb, *line1));
                let len = w.len();
                let mut s = if len > 1e-9 { 1.0 / len } else { 1.0 };
                if dir.dot(w) < 0.0 {
                    s = -s;
                }
                self.aux[aux[1]] = s;
            }
        }
        // A line perpendicular to a B-spline, its parameter free, moves the parameter to the
        // curve point closest to the line's first point.
        if let Constraint2D::PerpendicularLineBSpline {
            geom,
            line1,
            curve,
            param,
            fixed: None,
            ..
        } = c
            && let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b)
            && *param < self.aux.len()
        {
            let q = to_local(self.pose_of(cb), self.world_point(lb, *line1));
            self.aux[*param] = curve.closest_param(
                V2::new(q.x, q.y),
                self.aux[*param],
                self.tol.linear_tolerance(),
            );
        }
        // A line perpendicular to an ellipse re-snaps its parameter and sets the normal's
        // factor so that it carries the normal onto the line's direction at unit length.
        if let Constraint2D::PerpendicularLineEllipse {
            geom, ellipse, aux, ..
        } = c
            && let Some(eb) = geom.body_b
            && let Some((_, dir)) = self.perpendicular_ellipse_line(c)
            && let Some(t) = self.perpendicular_ellipse_param(c)
        {
            self.aux[aux[0]] = t;
            let n = ellipse.normal(t);
            let origin = self.world_point(eb, Local::pt(0.0, 0.0));
            let n = self.world_point(eb, Local::pt(n.x, n.y)).minus(origin);
            let len = n.len();
            if len >= 1e-9 {
                self.aux[aux[1]] = if n.scale(1.0 / len).dot(dir) < 0.0 {
                    -1.0 / len
                } else {
                    1.0 / len
                };
            }
        }
        // A point on a host curve with a free parameter, farther than the linear tolerance
        // from the curve point at its parameter, has the host place the parameter at the
        // point's closest curve point.
        if let Constraint2D::PointOnCurve {
            geom,
            point,
            curve,
            param,
            fixed: None,
            ..
        } = c
            && let (Some(a), Some(b)) = (geom.body_a, geom.body_b)
            && *param < self.aux.len()
        {
            let q = self.world_point(a, *point);
            let on = curve.eval(self.aux[*param])[0];
            let at = self.world_point(b, Local::pt(on.x, on.y));
            if q.minus(at).len() > self.tol.linear_tolerance() {
                let local = to_local(self.pose_of(b), q);
                self.aux[*param] = curve.closest_param(V2::new(local.x, local.y), self.aux[*param]);
            }
        }
        // A point on a polyline farther than the linear tolerance from the polyline point
        // at its parameter moves the parameter to the closest point.
        if let Constraint2D::PointOnPolyline {
            geom,
            point,
            polyline,
            param,
            ..
        } = c
            && let (Some(a), Some(b)) = (geom.body_a, geom.body_b)
            && *param < self.aux.len()
        {
            let q = self.world_point(a, *point);
            let on = polyline.point_at(self.aux[*param]);
            let at = self.world_point(b, Local::pt(on.x, on.y));
            if q.minus(at).len() > self.tol.linear_tolerance() {
                let local = to_local(self.pose_of(b), q);
                self.aux[*param] = polyline.closest_param(V2::new(local.x, local.y));
            }
        }
    }

    /// The point a line perpendicular to a host curve takes its parameter from. On the
    /// line's body `lb`, the first active zero (unsigned) point distance or point-line
    /// distance leading to a body `B` from which a met point-on-curve constraint reaches the
    /// curve's body `cb` flags that constraint's point. Then `found` holds when `B` is
    /// grounded or externally driven; otherwise the first zero point distance from `B` to
    /// a grounded body other than `lb` gives its point there instead (and `found`). Returns
    /// `(found, flagged, point)`.
    fn curve_mate_point(&self, lb: usize, cb: usize) -> (bool, bool, V2<f64>) {
        let lin = self.tol.linear_tolerance();
        let zero = |id: usize| self.value(id).unwrap_or(0.0).abs() < lin;
        // The two bodies of a joining constraint.
        let ends = |c: &Constraint2D| -> Option<(usize, usize)> {
            match c {
                Constraint2D::PointPointDistance {
                    geom,
                    signed: false,
                    ..
                } => Some((geom.body_a?, geom.body_b?)),
                Constraint2D::PointLineDistance {
                    point_body,
                    line1_body,
                    ..
                } => Some((*point_body, *line1_body)),
                _ => None,
            }
        };
        let other = |(a, b): (usize, usize), of: usize| if a == of { b } else { a };
        let mut hit: Option<(usize, V2<f64>)> = None;
        for (h, c) in &self.constraints {
            if !h.active || !c.bodies().contains(&lb) || !zero(h.id) {
                continue;
            }
            let Some(e) = ends(c) else { continue };
            let b = other(e, lb);
            let on_curve = self.constraints.iter().find_map(|(h2, c2)| match c2 {
                Constraint2D::PointOnCurve { geom, point, .. }
                    if h2.active
                        && c2.bodies().contains(&b)
                        && c2.bodies().contains(&cb)
                        && self.handle_met(h2.id, c2) =>
                {
                    Some(self.world_point(geom.body_a?, *point))
                }
                _ => None,
            });
            if let Some(p) = on_curve {
                hit = Some((b, p));
                break;
            }
        }
        let Some((b, p)) = hit else {
            return (false, false, V2::new(0.0, 0.0));
        };
        let body = self.stored_body(b);
        if body.grounded || body.externally_driven {
            return (true, true, p);
        }
        for (h, c) in &self.constraints {
            let Constraint2D::PointPointDistance {
                geom,
                local1,
                local2,
                signed: false,
                ..
            } = c
            else {
                continue;
            };
            let (Some(x), Some(y)) = (geom.body_a, geom.body_b) else {
                continue;
            };
            if !h.active || (x != b && y != b) || !zero(h.id) {
                continue;
            }
            let o = other((x, y), b);
            if self.stored_body(o).grounded && o != lb {
                let at = if x == o { *local1 } else { *local2 };
                return (true, true, self.world_point(o, at));
            }
        }
        (false, true, p)
    }

    /// An ellipse of `body`'s frame in world coordinates.
    fn world_ellipse(&self, body: usize, e: &crate::geom::Ellipse) -> crate::geom::Ellipse {
        let c = self.world_point(body, Local::pt(e.center.x, e.center.y));
        let along = |d: V2<f64>| {
            self.world_point(body, Local::pt(e.center.x + d.x, e.center.y + d.y))
                .minus(c)
        };
        crate::geom::Ellipse {
            center: c,
            major: along(e.major),
            minor: along(e.minor),
            a: e.a,
            b: e.b,
        }
    }

    /// The two world ellipses of a tangency of ellipses and its auxiliary variables.
    fn tangent_ellipses_parts(
        &self,
        c: &Constraint2D,
    ) -> Option<(crate::geom::Ellipse, crate::geom::Ellipse, [usize; 3])> {
        let Constraint2D::TangentEllipses {
            geom,
            ellipse1,
            ellipse2,
            aux,
            ..
        } = c
        else {
            return None;
        };
        let (a, b) = (geom.body_a?, geom.body_b?);
        if aux.iter().any(|&k| k >= self.aux.len()) {
            return None;
        }
        Some((
            self.world_ellipse(a, ellipse1),
            self.world_ellipse(b, ellipse2),
            *aux,
        ))
    }

    /// At creation: the parameters of two tangent ellipses go from their bias points'
    /// closest points to the ellipses' nearest points.
    pub(super) fn tangent_ellipses_start(&mut self, c: &Constraint2D) {
        let Some((w1, w2, aux)) = self.tangent_ellipses_parts(c) else {
            return;
        };
        let (t1, t2) = w1.closest_params_to_ellipse(&w2, self.aux[aux[0]], self.aux[aux[1]]);
        self.aux[aux[0]] = t1;
        self.aux[aux[1]] = t2;
    }

    /// The re-snap of two tangent ellipses before each solve: the parameters go to the
    /// nearest points (from the current ones) when the two points are farther apart than
    /// the linear tolerance; then `σ = ±|T₁|/|T₂|` (both tangents at least 1e-9 long),
    /// negative when the unit tangents point apart.
    fn resnap_tangent_ellipses(&mut self, c: &Constraint2D) {
        let Some((w1, w2, aux)) = self.tangent_ellipses_parts(c) else {
            return;
        };
        let (mut t1, mut t2) = (self.aux[aux[0]], self.aux[aux[1]]);
        if w1.point(t1).minus(w2.point(t2)).len() > self.tol.linear_tolerance() {
            (t1, t2) = w1.closest_params_to_ellipse(&w2, t1, t2);
            self.aux[aux[0]] = t1;
            self.aux[aux[1]] = t2;
        }
        let d1 = w1.tangent(t1);
        let l1 = d1.len();
        if l1 < 1e-9 {
            return;
        }
        let d2 = w2.tangent(t2);
        let l2 = d2.len();
        if l2 < 1e-9 {
            return;
        }
        let k = l1 / l2;
        let dot = d2.x / l2 * (d1.x / l1) + d2.y / l2 * (d1.y / l1);
        self.aux[aux[2]] = if dot < 0.0 { -k } else { k };
    }

    /// A body-frame vector in world coordinates.
    fn world_dir(&self, body: usize, d: V2<f64>) -> V2<f64> {
        self.world_point(body, Local::pt(d.x, d.y))
            .minus(self.world_point(body, Local::pt(0.0, 0.0)))
    }

    /// A host curve's point and two derivatives at `t`, in world coordinates of `body`.
    fn world_host(&self, body: usize, curve: &dyn crate::geom::HostCurve, t: f64) -> [V2<f64>; 3] {
        let [p, d1, d2] = curve.eval(t);
        [
            self.world_point(body, Local::pt(p.x, p.y)),
            self.world_dir(body, d1),
            self.world_dir(body, d2),
        ]
    }

    /// The two-parameter refinement of two tangent host curves from points `q1`, `q2`
    /// (curve frames): each curve's parameter first goes to its point closest to its
    /// point (from the current parameters `e1`, `e2`), then up to fifteen steps solve the
    /// 2 × 2 system of the gradient of `½·|P₂ − P₁|²` as the product writes it (dense
    /// solve, tolerances 1e-8 and 1e-5), each halved up to ten times until the gradient's
    /// length drops; it ends when that length falls below 1e-9, the solve fails, or the
    /// step or a halved step is shorter than 1e-9. Returns the last accepted points and
    /// the parameters the curves were last evaluated at.
    #[allow(clippy::too_many_arguments)]
    fn refine_tangent_curves(
        &self,
        a: usize,
        c1: &dyn crate::geom::HostCurve,
        b: usize,
        c2: &dyn crate::geom::HostCurve,
        mut q1: V2<f64>,
        mut q2: V2<f64>,
        e1: f64,
        e2: f64,
    ) -> (V2<f64>, V2<f64>, f64, f64) {
        let mut e1 = c1.closest_param(q1, e1);
        let mut e2 = c2.closest_param(q2, e2);
        let system = |u1: f64, u2: f64| {
            let [p1, d1, dd1] = self.world_host(a, c1, u1);
            let [p2, d2, dd2] = self.world_host(b, c2, u2);
            let (dx, dy) = (p2.x - p1.x, p2.y - p1.y);
            let g1 = dy * d1.y + dx * d1.x;
            let g2 = dy * d2.y + dx * d2.x;
            let m = [
                dy * dd1.y + dx * dd1.x + (-d1.x * d1.x - d1.y * d1.y),
                d2.y * d1.y + d2.x * d1.x,
                -d1.x * d2.x - d2.y * d1.y,
                dy * dd2.y + dx * dd2.x + (d2.y * d2.y + d2.x * d2.x),
            ];
            (m, [g1, g2], (g2 * g2 + g1 * g1).sqrt())
        };
        let (mut m, mut g, mut norm) = system(e1, e2);
        let mut iter = 0;
        while norm >= 1e-9 {
            let Ok(step) = super::linsolve::solve_with(&m, &g, 2, 2, 1e-8, 1e-5) else {
                break;
            };
            let (b1, b2) = (e1, e2);
            if (step[0] * step[0] + step[1] * step[1]).sqrt() < 1e-9 {
                break;
            }
            let mut k = 1.0;
            let mut tries = 0;
            loop {
                e1 = k * step[0] + b1;
                e2 = k * step[1] + b2;
                let (nm, ng, nn) = system(e1, e2);
                if nn < norm {
                    (m, g, norm) = (nm, ng, nn);
                    break;
                }
                k *= 0.5;
                tries += 1;
                if (k * step[1]).abs() + (k * step[0]).abs() < 1e-9 || tries > 9 {
                    return (q1, q2, e1, e2);
                }
            }
            q1 = c1.eval(e1)[0];
            q2 = c2.eval(e2)[0];
            iter += 1;
            if iter > 14 {
                break;
            }
        }
        (q1, q2, e1, e2)
    }

    /// The point of host curve `curve` (body `kb`) from which the parameter of a circle
    /// tangency is re-snapped, and the parameter the curve was last evaluated at: twenty
    /// samples over the range (both ends at most the unbounded value) pick the point whose
    /// distance from the centre `c` is nearest the radius (the last of equals), then up to
    /// twenty Newton steps on the foot condition `(P − C)·C' = 0`, each halved up to ten
    /// times until the condition's size drops; they end when its derivative or the step
    /// falls below 1e-9.
    fn refine_circle_curve(
        &self,
        kb: usize,
        curve: &dyn crate::geom::HostCurve,
        c: V2<f64>,
        r: f64,
        t: f64,
    ) -> (V2<f64>, f64) {
        let mut q = curve.eval(t)[0];
        let mut e = t;
        let (lo, hi) = curve.range();
        let big = crate::geom::UNBOUNDED;
        if !(lo <= big && hi <= big) {
            return (q, e);
        }
        let mut best = big;
        let mut tb = lo;
        for i in 0..20 {
            let s = f64::from(i) * ((hi - lo) / 19.0) + lo;
            let local = curve.eval(s)[0];
            let p = self.world_point(kb, Local::pt(local.x, local.y));
            let d = (p.minus(c).len() - r).abs();
            if d <= best {
                q = local;
                best = d;
                tb = s;
            }
        }
        e = tb;
        let [p, mut d1, mut dd1] = self.world_host(kb, curve, tb);
        let (mut dx, mut dy) = (p.x - c.x, p.y - c.y);
        let mut g = dy * d1.y + dx * d1.x;
        let mut iter = 0;
        loop {
            let h = dy * dd1.y + dx * dd1.x + d1.y * d1.y + d1.x * d1.x;
            if h.abs() < 1e-9 {
                break;
            }
            let dt = -g / h;
            if dt.abs() < 1e-9 {
                break;
            }
            let mut k = 1.0;
            let mut step = dt;
            let mut tries = 0;
            let tn = loop {
                let tn = step + tb;
                e = tn;
                let [pn, n1, n2] = self.world_host(kb, curve, tn);
                let (nx, ny) = (pn.x - c.x, pn.y - c.y);
                let gn = ny * n1.y + nx * n1.x;
                if gn.abs() < g.abs() {
                    (dx, dy, d1, dd1, g) = (nx, ny, n1, n2, gn);
                    break tn;
                }
                k *= 0.5;
                step = k * dt;
                if step.abs() < 1e-9 {
                    return (q, e);
                }
                tries += 1;
                if tries > 9 {
                    return (q, e);
                }
            };
            tb = tn;
            q = curve.eval(tn)[0];
            iter += 1;
            if iter > 19 {
                break;
            }
        }
        (q, e)
    }

    /// The re-snap of the host-curve tangencies before each solve (see the variants).
    fn resnap_host_tangency(&mut self, c: &Constraint2D) {
        let lin = self.tol.linear_tolerance();
        match c {
            Constraint2D::TangentCurves {
                geom,
                curve1,
                curve2,
                aux,
                ..
            } => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                if aux.iter().any(|&k| k >= self.aux.len()) {
                    return;
                }
                let (c1, c2) = (curve1.as_ref(), curve2.as_ref());
                let (t1, t2) = (self.aux[aux[0]], self.aux[aux[1]]);
                let p1 = self.world_host(a, c1, t1)[0];
                let p2 = self.world_host(b, c2, t2)[0];
                if p1.minus(p2).len() >= lin {
                    let (mut q1, mut q2) = (c1.eval(t1)[0], c2.eval(t2)[0]);
                    let (mut e1, mut e2) = (t1, t2);
                    let ((lo1, hi1), (lo2, hi2)) = (c1.range(), c2.range());
                    let big = crate::geom::UNBOUNDED;
                    if lo1 <= big && hi1 <= big && lo2 <= big && hi2 <= big {
                        let mut best = big;
                        for i in 0..10 {
                            let s = f64::from(i) * ((hi1 - lo1) / 9.0) + lo1;
                            let l1 = c1.eval(s)[0];
                            let w1 = self.world_point(a, Local::pt(l1.x, l1.y));
                            for j in 0..10 {
                                let u = f64::from(j) * ((hi2 - lo2) / 9.0) + lo2;
                                let l2 = c2.eval(u)[0];
                                let w2 = self.world_point(b, Local::pt(l2.x, l2.y));
                                let d = w1.minus(w2).len();
                                if d <= best {
                                    best = d;
                                    q1 = l1;
                                    q2 = l2;
                                }
                            }
                        }
                        (q1, q2, e1, e2) = self.refine_tangent_curves(a, c1, b, c2, q1, q2, e1, e2);
                    }
                    self.aux[aux[0]] = c1.closest_param(q1, e1);
                    self.aux[aux[1]] = c2.closest_param(q2, e2);
                }
                let d1 = self.world_host(a, c1, self.aux[aux[0]])[1];
                let d2 = self.world_host(b, c2, self.aux[aux[1]])[1];
                let l2 = d2.len();
                self.aux[aux[2]] = if l2 > 1e-9 { d1.len() / l2 } else { 1.0 };
            }
            Constraint2D::TangentCircleCurve {
                geom, curve, aux, ..
            } => {
                let (Some(cb), Some(kb)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                if aux[0] >= self.aux.len() {
                    return;
                }
                let centre = self.world_point(cb, Local::pt(0.0, 0.0));
                let r = self.radius(cb).unwrap_or(0.0);
                let t = self.aux[aux[0]];
                let p = self.world_host(kb, curve.as_ref(), t)[0];
                if (p.minus(centre).len() - r).abs() >= lin {
                    let (q, e) = self.refine_circle_curve(kb, curve.as_ref(), centre, r, t);
                    self.aux[aux[0]] = curve.closest_param(q, e);
                }
            }
            Constraint2D::TangentEllipseCurve {
                geom,
                ellipse,
                curve,
                aux,
                ..
            } => {
                let (Some(eb), Some(kb)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                if aux.iter().any(|&k| k >= self.aux.len()) {
                    return;
                }
                let [p, d1, _] = self.world_host(kb, curve.as_ref(), self.aux[aux[1]]);
                let l1 = d1.len();
                let u1 = if l1 > 1e-9 { d1.scale(1.0 / l1) } else { d1 };
                let q = to_local(self.pose_of(eb), p);
                let te = ellipse.closest_param(V2::new(q.x, q.y), 0.0);
                self.aux[aux[0]] = te;
                let tan = self.world_dir(eb, ellipse.tangent(te));
                let l2 = tan.len();
                let u2 = if l2 > 1e-9 { tan.scale(1.0 / l2) } else { tan };
                let k = if l2 > 1e-9 { l1 / l2 } else { 1.0 };
                self.aux[aux[2]] = if u2.y * u1.y + u2.x * u1.x < 0.0 {
                    -k
                } else {
                    k
                };
            }
            _ => {}
        }
    }

    /// The met error of `c` (its first met row) at the current state.
    fn met_error(&self, c: &Constraint2D) -> f64 {
        self.residual_rows_at_pose(c)
            .first()
            .copied()
            .unwrap_or(0.0)
    }

    /// The re-snap of a circle tangent to an ellipse before each solve, then (with a
    /// tangent point, at the first solve) the tangent point's anchor. With a tangent point
    /// the parameter goes to the mean of the parameters of the ellipse points closest to
    /// the centre (searching from the current parameter) and to the tangent point
    /// (searching from zero). Otherwise it goes to the ellipse point nearest the circle;
    /// then the first point-on-circle constraint on the circle's body whose other body
    /// carries a point-on-ellipse constraint to the ellipse's body offers that point's
    /// closest ellipse point, kept unless it raises the error; with none, the foot of the
    /// centre within half a radian is kept when it lowers the error.
    fn resnap_circle_ellipse(&mut self, id: usize, c: &Constraint2D) {
        let Constraint2D::TangentCircleEllipse {
            geom,
            ellipse,
            tangent_point,
            anchor,
            aux,
            ..
        } = c
        else {
            return;
        };
        let (Some(cb), Some(eb)) = (geom.body_a, geom.body_b) else {
            return;
        };
        let k = aux[0];
        if k >= self.aux.len() {
            return;
        }
        let pose = self.pose_of(eb);
        let centre = to_local(pose, self.world_point(cb, Local::pt(0.0, 0.0)));
        let centre = V2::new(centre.x, centre.y);
        if let Some((tb, tp)) = tangent_point {
            let q = to_local(pose, self.world_point(*tb, *tp));
            let tc = ellipse.closest_param(centre, self.aux[k]);
            let tt = ellipse.closest_param(V2::new(q.x, q.y), 0.0);
            self.aux[k] = (tt + tc) * 0.5;
        } else {
            let r = self.radius(cb).unwrap_or(0.0);
            let t1 = ellipse.closest_param_to_circle(centre, r);
            self.aux[k] = t1;
            let mut found = None;
            for (h, c1) in &self.constraints {
                let Constraint2D::PointOnCircle { geom: g1, .. } = c1 else {
                    continue;
                };
                if !h.active || !c1.bodies().contains(&cb) {
                    continue;
                }
                let other = if g1.body_a == Some(cb) {
                    g1.body_b
                } else {
                    g1.body_a
                };
                let Some(other) = other else { continue };
                found = self.constraints.iter().find_map(|(h2, c2)| match c2 {
                    Constraint2D::PointOnEllipse {
                        geom: g2, point, ..
                    } if h2.active && c2.bodies().contains(&other) && c2.bodies().contains(&eb) => {
                        Some(self.world_point(g2.body_a?, *point))
                    }
                    _ => None,
                });
                if found.is_some() {
                    break;
                }
            }
            if let Some(p) = found {
                let before = self.met_error(c);
                let q = to_local(pose, p);
                self.aux[k] = ellipse.closest_param(V2::new(q.x, q.y), 0.0);
                // Kept only when no worse (an incomparable error restores).
                let after = self.met_error(c);
                if after.partial_cmp(&before).is_none_or(|o| o.is_gt()) {
                    self.aux[k] = t1;
                }
            } else {
                let acc = self.tol.linear_tolerance() * 0.01;
                let u = ellipse.foot_param_near(centre, t1, acc);
                let before = self.met_error(c);
                self.aux[k] = u;
                // Kept only when strictly better.
                let after = self.met_error(c);
                if after.partial_cmp(&before).is_none_or(|o| o.is_ge()) {
                    self.aux[k] = t1;
                }
            }
        }
        if tangent_point.is_some() && anchor.is_none() {
            let e = ellipse.point(self.aux[k]);
            for (h, c2) in &mut self.constraints {
                if h.id == id
                    && let Constraint2D::TangentCircleEllipse { anchor, .. } = c2
                {
                    *anchor = Some(Local::pt(e.x, e.y));
                }
            }
        }
    }

    /// The starting parameter of a line tangent to an ellipse: the point closest to the
    /// bias point with `use_bias`, else the point whose tangent is parallel to the line,
    /// nearer the line.
    pub(super) fn tangent_ellipse_start(&self, c: &Constraint2D) -> Option<f64> {
        let Constraint2D::TangentLineEllipse {
            geom,
            ellipse,
            use_bias,
            bias,
            ..
        } = c
        else {
            return None;
        };
        if *use_bias {
            return Some(ellipse.closest_param(V2::new(bias.x, bias.y), 0.0));
        }
        let eb = geom.body_b?;
        let (l1, dir) = self.perpendicular_ellipse_line(c)?;
        let pose = self.pose_of(eb);
        let p = to_local(pose, l1);
        let tip = to_local(pose, l1.plus(dir));
        Some(ellipse.closest_param_to_line(V2::new(p.x, p.y), V2::new(tip.x - p.x, tip.y - p.y)))
    }

    /// Sets the `linked` flag of stored constraint `id` and points the parameter of
    /// point-on-ellipse constraint `point_id` (if any) at auxiliary variable `param`.
    fn link_ellipse(&mut self, id: usize, point_id: Option<usize>, param: usize) {
        for (h, c) in &mut self.constraints {
            if h.id == id {
                match c {
                    Constraint2D::PerpendicularLineEllipse { linked, .. } => {
                        *linked = point_id.is_some();
                    }
                    Constraint2D::TangentLineEllipse { linked, .. } => {
                        *linked |= point_id.is_some();
                    }
                    _ => {}
                }
            } else if Some(h.id) == point_id
                && let Constraint2D::PointOnEllipse { param: p, .. } = c
            {
                *p = param;
            }
        }
    }

    /// The parameter links of the line-ellipse constraints, then the re-snap of a line
    /// tangent to an ellipse. A line perpendicular to an ellipse with a mate point is
    /// linked (its mate rows dropped) while a point-on-ellipse constraint joins the mate
    /// point's body to the ellipse's body; that constraint then shares the parameter. A
    /// tangency looks, among the zero point-line distances (no dimension variable) on the
    /// line's body, for one whose other body carries a point-on-ellipse constraint on an
    /// equal ellipse of the ellipse's body: that constraint shares the parameter, the
    /// tangency stays linked, and the parameter goes to the point's closest ellipse point.
    /// Otherwise it starts over as at creation, with the line's first point in place of
    /// the bias point. Then `σ = ±1/|T|`, signed so that `σ·T` runs along the line.
    pub(super) fn link_line_ellipse(&mut self, id: usize, c: &Constraint2D) {
        match c {
            Constraint2D::PerpendicularLineEllipse {
                geom,
                mate: Some((mb, _)),
                aux,
                ..
            } => {
                let Some(eb) = geom.body_b else { return };
                let found = self.constraints.iter().find_map(|(h, c2)| match c2 {
                    Constraint2D::PointOnEllipse { geom: g2, .. }
                        if h.active && g2.body_b == Some(eb) && c2.bodies().contains(mb) =>
                    {
                        Some(h.id)
                    }
                    _ => None,
                });
                self.link_ellipse(id, found, aux[0]);
            }
            Constraint2D::PerpendicularLineEllipse { .. } => self.link_ellipse(id, None, 0),
            Constraint2D::TangentLineEllipse {
                geom,
                ellipse,
                use_bias,
                aux,
                ..
            } => {
                let (Some(lb), Some(eb)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                let lin = self.tol.linear_tolerance();
                let ang = self.tol.angular_tolerance();
                let same = |e: &crate::geom::Ellipse| {
                    e.center.minus(ellipse.center).len() <= lin
                        && (e.major.minus(ellipse.major).len() <= ang
                            || e.major.plus(ellipse.major).len() <= ang)
                        && (e.a - ellipse.a).abs() < lin
                        && (e.b - ellipse.b).abs() < lin
                };
                let mut found = None;
                for (h, c1) in &self.constraints {
                    let Constraint2D::PointLineDistance {
                        point_body,
                        line1_body,
                        ..
                    } = c1
                    else {
                        continue;
                    };
                    if !h.active
                        || !c1.bodies().contains(&lb)
                        || self.value(h.id).unwrap_or(0.0).abs() >= lin
                        || self.dim_vars.contains_key(&h.id)
                    {
                        continue;
                    }
                    let b = if *point_body == lb {
                        *line1_body
                    } else {
                        *point_body
                    };
                    found = self.constraints.iter().find_map(|(h2, c2)| match c2 {
                        Constraint2D::PointOnEllipse {
                            geom: g2,
                            point,
                            ellipse: e2,
                            ..
                        } if h2.active
                            && g2.body_b == Some(eb)
                            && c2.bodies().contains(&b)
                            && same(e2) =>
                        {
                            Some((h2.id, self.world_point(g2.body_a?, *point)))
                        }
                        _ => None,
                    });
                    if found.is_some() {
                        break;
                    }
                }
                let pose = self.pose_of(eb);
                let t = if let Some((pid, q)) = found {
                    self.link_ellipse(id, Some(pid), aux[0]);
                    let q = to_local(pose, q);
                    ellipse.closest_param(V2::new(q.x, q.y), self.aux[aux[0]])
                } else if *use_bias {
                    let Some((l1, _)) = self.perpendicular_ellipse_line(c) else {
                        return;
                    };
                    let q = to_local(pose, l1);
                    ellipse.closest_param(V2::new(q.x, q.y), self.aux[aux[0]])
                } else {
                    let Some(t) = self.tangent_ellipse_start(c) else {
                        return;
                    };
                    t
                };
                self.aux[aux[0]] = t;
                let Some((_, dir)) = self.perpendicular_ellipse_line(c) else {
                    return;
                };
                let tan = ellipse.tangent(t);
                let origin = self.world_point(eb, Local::pt(0.0, 0.0));
                let tan = self.world_point(eb, Local::pt(tan.x, tan.y)).minus(origin);
                let len = tan.len();
                if len >= 1e-9 {
                    self.aux[aux[1]] = if tan.scale(1.0 / len).dot(dir) < 0.0 {
                        -1.0 / len
                    } else {
                        1.0 / len
                    };
                }
            }
            _ => {}
        }
    }

    /// The world line of a line perpendicular to an ellipse: its first point and its unit
    /// body-frame direction turned with the body.
    fn perpendicular_ellipse_line(&self, c: &Constraint2D) -> Option<(V2<f64>, V2<f64>)> {
        let (Constraint2D::PerpendicularLineEllipse {
            geom, line1, line2, ..
        }
        | Constraint2D::TangentLineEllipse {
            geom, line1, line2, ..
        }) = c
        else {
            return None;
        };
        let lb = geom.body_a?;
        let local = V2::new(line2.x - line1.x, line2.y - line1.y).unit();
        let l1 = self.world_point(lb, *line1);
        let tip = self.world_point(lb, Local::pt(line1.x + local.x, line1.y + local.y));
        Some((l1, tip.minus(l1)))
    }

    /// The parameter a line perpendicular to an ellipse snaps to: the ellipse point
    /// closest to the mate point (searching from the current parameter), or without one
    /// the point whose tangent is parallel to the line, nearer the line.
    pub(super) fn perpendicular_ellipse_param(&self, c: &Constraint2D) -> Option<f64> {
        let Constraint2D::PerpendicularLineEllipse {
            geom,
            ellipse,
            mate,
            aux,
            ..
        } = c
        else {
            return None;
        };
        let eb = geom.body_b?;
        let pose = self.pose_of(eb);
        let current = self.aux.get(aux[0]).copied().unwrap_or(0.0);
        if let Some((mb, mp)) = mate {
            let q = to_local(pose, self.world_point(*mb, *mp));
            return Some(ellipse.closest_param(V2::new(q.x, q.y), current));
        }
        let (l1, dir) = self.perpendicular_ellipse_line(c)?;
        let p = to_local(pose, l1);
        let tip = to_local(pose, l1.plus(dir));
        Some(ellipse.closest_param_to_line(V2::new(p.x, p.y), V2::new(tip.x - p.x, tip.y - p.y)))
    }

    /// Fixed body, variable body, and the radius defining their contact.
    fn single_variable_circle(&self, c: &Constraint2D) -> Option<(usize, usize, f64)> {
        let Constraint2D::TangentCircles { geom, .. } = c else {
            return None;
        };
        let (a, b) = (geom.body_a?, geom.body_b?);
        if self.radii_fixed(c) {
            return None;
        }
        let (fixed, variable) = match (self.is_radius_variable(a), self.is_radius_variable(b)) {
            (true, false) => (b, a),
            (false, true) => (a, b),
            _ => return None,
        };
        Some((fixed, variable, self.radius(fixed)?))
    }

    /// Whether every radius `c` reads counts as fixed: no radius is variable, or the
    /// [`RADII_AS_FIXED`](crate::system::solve_mode::RADII_AS_FIXED) mode is set. A
    /// change of this state rebuilds the compound.
    fn radii_fixed(&self, c: &Constraint2D) -> bool {
        // The circles a constraint reads: the second operand of a point or a line against
        // a circle, both operands otherwise.
        let circles = match c {
            Constraint2D::PointOnCircle { geom, .. }
            | Constraint2D::TangentLineCircle { geom, .. } => geom.body_b.into_iter().collect(),
            Constraint2D::SymmetricCircles { geom, .. } => {
                geom.body_a.into_iter().chain(geom.body_b).collect()
            }
            _ => c.bodies(),
        };
        self.solve_mode & crate::system::solve_mode::RADII_AS_FIXED != 0
            || !(c.uses_radius() && circles.iter().any(|&b| self.is_radius_variable(b)))
    }

    /// The one-sided bound an at-most or at-least distance is solved as (the constraint
    /// itself otherwise): its operands with the value the mode was set at.
    fn moded(&self, id: usize, c: Constraint2D) -> Constraint2D {
        let Some(&(mode, value)) = self.modes.get(&id) else {
            return c;
        };
        let at_most = mode == DistanceMode::AtMost;
        match c {
            Constraint2D::PointPointDistance {
                geom,
                local1,
                local2,
                signed: false,
                ..
            } => Constraint2D::PointPointLimit {
                geom,
                local1,
                local2,
                value,
                at_most,
            },
            Constraint2D::PointLineDistance {
                geom,
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                ..
            } => Constraint2D::PointLineLimit {
                geom,
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                value,
                at_most,
            },
            other => other,
        }
    }

    /// The constraint a compound is built as. A tangency of two circles with fixed radii
    /// (or with every radius treated as fixed by
    /// [`RADII_AS_FIXED`](crate::system::solve_mode::RADII_AS_FIXED)) is a distance
    /// between the centres, `r1 + r2` for an external tangency and `|r1 − r2|` for an
    /// internal one, taken again from the current radii at every preparation; with a
    /// variable radius it is built from the contact geometry.
    fn effective(&self, c: &Constraint2D) -> Constraint2D {
        if let Constraint2D::TangentCircles {
            geom,
            internal,
            gap,
        } = c
            && gap.abs() <= self.tol.linear_tolerance()
            && let (Some(a), Some(b)) = (geom.body_a, geom.body_b)
        {
            let fixed = self.radii_fixed(c);
            if fixed {
                let (r1, r2) = (self.radius(a).unwrap_or(0.0), self.radius(b).unwrap_or(0.0));
                let origin = Local::pt(0.0, 0.0);
                return Constraint2D::PointPointDistance {
                    geom: *geom,
                    local1: origin,
                    local2: origin,
                    // A gap within the tolerance still counts.
                    value: if *internal {
                        ((r1 - r2).abs() - gap.abs()).abs()
                    } else {
                        r1 + r2 + gap
                    },
                    signed: false,
                    dir: Local::pt(1.0, 0.0),
                };
            }
        }
        // A point on a fixed circle is the point at the radius from the centre.
        if let Constraint2D::PointOnCircle { geom, point } = c
            && let Some(b) = geom.body_b
            && self.radii_fixed(c)
        {
            return Constraint2D::PointPointDistance {
                geom: *geom,
                local1: *point,
                local2: Local::pt(0.0, 0.0),
                value: self.radius(b).unwrap_or(0.0),
                signed: false,
                dir: Local::pt(1.0, 0.0),
            };
        }
        c.clone()
    }

    /// Builds the pieces of constraint `id`.
    fn build(&mut self, id: usize, c: &Constraint2D) -> (Shape, Vec<(u64, Constraint2D)>) {
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        let helper = |k: usize| HELPER_BASE + k;
        match c {
            Constraint2D::PerpendicularLineCurve {
                geom,
                line1,
                line2,
                curve,
                param,
                fixed,
                ..
            }
            | Constraint2D::TangentLineCurve {
                geom,
                line1,
                line2,
                curve,
                param,
                fixed,
                ..
            } => {
                let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let cpose = self.pose_of(cb);
                let l1 = self.world_point(lb, *line1);
                if fixed.is_none() {
                    let q = to_local(cpose, l1);
                    self.aux[*param] = curve.closest_param(V2::new(q.x, q.y), self.aux[*param]);
                }
                let (found, flagged, p) = self.curve_mate_point(lb, cb);
                if found || (fixed.is_some() && flagged) {
                    let q = to_local(cpose, p);
                    self.aux[*param] = curve.closest_param(V2::new(q.x, q.y), self.aux[*param]);
                }
                let [c0, c1, _] = curve.eval(self.aux[*param]);
                let local = V2::new(line2.x - line1.x, line2.y - line1.y).unit();
                let pieces = vec![
                    (
                        self.flagged_projection(),
                        Constraint2D::PointOnLine {
                            geom: pair(cb, lb),
                            point: lp(c0),
                            line1: *line1,
                            line2: *line2,
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::angle(
                            pair(lb, cb),
                            Local::dir(local.x, local.y),
                            Local::dir(c1.x, c1.y),
                            0,
                            match c {
                                Constraint2D::TangentLineCurve { value, .. } => *value,
                                _ => std::f64::consts::FRAC_PI_2,
                            },
                            0,
                        ),
                    ),
                ];
                (Shape::Single, pieces)
            }
            // A line tangent to a B-spline at an end: two translation-only helpers, each
            // coincident with one of the end's control points, then each on the line.
            Constraint2D::TangentLineBSpline {
                geom,
                line1,
                line2,
                curve,
                end_bias: Some(eb),
                ..
            } => {
                let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let ends = curve.end_pair(V2::new(eb.x, eb.y));
                let keys = ends.map(|_| {
                    let k = self.new_helper(id, false);
                    self.set_stands_for(k, &[lb, cb]);
                    if let Some(h) = self.helpers.iter_mut().find(|h| h.key == k) {
                        h.body.lock_rotation();
                    }
                    k
                });
                let cps = ends.map(|i| Local::pt(curve.points[i].x, curve.points[i].y));
                let world = cps.map(|p| lp(self.world_point(cb, p)));
                let mut pieces = Vec::new();
                for k in 0..2 {
                    pieces.push((
                        self.next_seq(),
                        coincidence(helper(keys[k]), world[k], cb, cps[k]),
                    ));
                }
                for k in 0..2 {
                    pieces.push((
                        self.flagged_projection(),
                        Constraint2D::PointOnLine {
                            geom: pair(helper(keys[k]), lb),
                            point: world[k],
                            line1: *line1,
                            line2: *line2,
                        },
                    ));
                }
                (Shape::Single, pieces)
            }
            Constraint2D::PointPointLimit {
                geom,
                local1,
                local2,
                value,
                at_most,
            } => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let origin = self.world_point(a, *local1);
                let delta = self.world_point(b, *local2).minus(origin);
                let direction = if delta.len() <= ang {
                    V2::new(1., 0.)
                } else {
                    delta.unit()
                };
                let s = helper(self.new_helper(id, false));
                self.set_stands_for(s - HELPER_BASE, &[a, b]);
                let end = origin.plus(direction.scale(*value));
                (
                    Shape::Bound {
                        value: *value,
                        at_most: *at_most,
                    },
                    vec![
                        (self.next_seq(), coincidence(a, *local1, s, lp(origin))),
                        (self.next_seq(), coincidence(s, lp(end), b, *local2)),
                    ],
                )
            }
            // Other bounds and free dimension variables use the original attach order.
            Constraint2D::PointLineLimit { .. }
            | Constraint2D::PointPointVarDistance { .. }
            | Constraint2D::PointLineVarDistance { .. }
            | Constraint2D::SignedPointLineVarDistance { .. } => {
                (Shape::Single, vec![(self.seq_of(id), c.clone())])
            }
            Constraint2D::PointPointDistance {
                geom,
                local1,
                local2,
                value,
                signed,
                ..
            } => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let pa = self.world_point(a, *local1);
                let pb = self.world_point(b, *local2);
                let ab = pb.minus(pa);
                let v = *value;
                if *signed && v.abs() >= lin && ab.len() > ang {
                    let u = ab.unit();
                    let s1 = helper(self.new_helper(id, false));
                    let s2 = helper(self.new_helper(id, true));
                    self.set_stands_for(s1 - HELPER_BASE, &[a, b]);
                    self.set_stands_for(s2 - HELPER_BASE, &[a, b]);
                    let end = pa.plus(u.scale(v));
                    let w = lp(ab);
                    // A directed band: at least 10·ang − π (the lower limit), at most
                    // π − 10·ang (the upper), each paired with the other.
                    let lower = 10.0 * ang - std::f64::consts::PI;
                    let upper_value = std::f64::consts::PI - 10.0 * ang;
                    let limit = |upper: bool| {
                        let (value, partner) = if upper {
                            (upper_value, lower)
                        } else {
                            (lower, upper_value)
                        };
                        let mode = if upper { 1 } else { 2 };
                        Constraint2D::angle(pair(s1, s2), w, w, 3, value, mode)
                            .with_partner(partner)
                    };
                    let pieces = vec![
                        (self.next_seq(), coincidence(a, *local1, s1, lp(pa))),
                        (self.next_seq(), coincidence(s1, lp(end), b, *local2)),
                        (self.next_seq(), limit(false)),
                        (self.next_seq(), limit(true)),
                    ];
                    return (Shape::SignedStick { value: v }, pieces);
                }
                if v.abs() < lin {
                    let piece = coincidence(a, *local1, b, *local2);
                    return (Shape::Single, vec![(self.next_seq(), piece)]);
                }
                let dir = if ab.len() <= ang {
                    V2::new(1.0, 0.0)
                } else {
                    ab.unit()
                };
                let key = self.new_helper(id, false);
                self.set_stands_for(key, &[a, b]);
                let s = helper(key);
                let end = pa.plus(dir.scale(v));
                let pieces = vec![
                    (self.next_seq(), coincidence(a, *local1, s, lp(pa))),
                    (self.next_seq(), coincidence(s, lp(end), b, *local2)),
                ];
                (Shape::Stick { value: v }, pieces)
            }
            // Symmetric ellipses: equal ellipses, the major-axis lines symmetric, the
            // centres symmetric.
            Constraint2D::SymmetricEllipses {
                geom,
                ellipse1,
                ellipse2,
                line1,
                line2,
                line_body,
            } => {
                let c1 = lp(ellipse1.center);
                let c2 = lp(ellipse2.center);
                let pieces = vec![
                    (
                        self.next_seq(),
                        Constraint2D::EqualEllipses {
                            geom: *geom,
                            ellipse1: *ellipse1,
                            ellipse2: *ellipse2,
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::SymmetricLines {
                            geom: *geom,
                            line1a: c1,
                            line1b: lp(ellipse1.center.plus(ellipse1.major)),
                            line2a: c2,
                            line2b: lp(ellipse2.center.plus(ellipse2.major)),
                            axis1: *line1,
                            axis2: *line2,
                            axis_body: *line_body,
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::MirroredPoints {
                            geom: *geom,
                            local1: c1,
                            local2: c2,
                            line1: *line1,
                            line1_body: *line_body,
                            line2: *line2,
                            line2_body: *line_body,
                            value: 0.0,
                        },
                    ),
                ];
                (Shape::Single, pieces)
            }
            Constraint2D::SymmetricCircles {
                geom,
                line1,
                line2,
                line_body,
            } => {
                let (Some(b1), Some(b2)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let o = Local::pt(0.0, 0.0);
                if b1 == b2 && b1 != *line_body {
                    // The centres' symmetry is made on one body: its pieces stand alone and
                    // outlive the rebuild.
                    if let Some(p) = self.prepared.get(&id).filter(|p| p.shape == Shape::Kept) {
                        return (Shape::Kept, p.pieces.clone());
                    }
                    let pieces = self.one_body_symmetry(b1, o, o, *line_body, *line1, *line2);
                    return (Shape::Kept, pieces);
                }
                self.mirrored_points(
                    id,
                    [(b1, o), (b2, o)],
                    *line_body,
                    *line1,
                    *line2,
                    0.0,
                    true,
                )
            }
            Constraint2D::PointOnEllipse {
                geom,
                point,
                ellipse,
                param,
                fixed: true,
            } if self.radii_fixed(c) => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                // The ellipse point at the parameter, held on the ellipse's body.
                let v = ellipse.point(self.aux.get(*param).copied().unwrap_or(0.0));
                let piece = coincidence(a, *point, b, Local::pt(v.x, v.y));
                (Shape::Single, vec![(self.next_seq(), piece)])
            }
            Constraint2D::SymmetricLines {
                geom,
                line1a,
                line1b,
                line2a,
                line2b,
                axis1,
                axis2,
                axis_body,
            } => {
                let (Some(b1), Some(b2)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                if b1 == b2 {
                    // Made at creation, never rebuilt.
                    return match self.prepared.get(&id) {
                        Some(p) if p.shape == Shape::Kept => (Shape::Kept, p.pieces.clone()),
                        _ => (Shape::Empty, Vec::new()),
                    };
                }
                self.symmetric_lines(
                    id,
                    [(b1, *line1a, *line1b), (b2, *line2a, *line2b)],
                    *axis_body,
                    *axis1,
                    *axis2,
                )
            }
            Constraint2D::SymmetricDirections {
                geom,
                dir1,
                dir2,
                line1,
                line2,
                line_body,
            } => {
                let (Some(b1), Some(b2)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                self.symmetric_directions(id, [b1, b2], [*dir1, *dir2], *line_body, *line1, *line2)
            }
            Constraint2D::MirroredPoints {
                geom,
                local1,
                local2,
                line1,
                line1_body,
                line2,
                line2_body,
                value,
            } if line1_body == line2_body => {
                let (Some(b1), Some(b2)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                self.mirrored_points(
                    id,
                    [(b1, *local1), (b2, *local2)],
                    *line1_body,
                    *line1,
                    *line2,
                    *value,
                    id >= SUB_BASE,
                )
            }
            Constraint2D::PointLineDistance {
                point,
                point_body,
                line1,
                line1_body,
                line2,
                line2_body,
                value,
                ..
            } if line1_body == line2_body => {
                let lb = *line1_body;
                let v = *value;
                if v.abs() < lin {
                    let piece = Constraint2D::PointOnLine {
                        geom: pair(*point_body, lb),
                        point: *point,
                        line1: *line1,
                        line2: *line2,
                    };
                    return (Shape::Single, vec![(self.next_seq(), piece)]);
                }
                let pieces = self.point_line_stick(id, *point_body, *point, lb, *line1, *line2, v);
                (
                    Shape::LineStick {
                        value: v,
                        at: 0,
                        line_body: lb,
                    },
                    pieces,
                )
            }
            Constraint2D::LineLineDistance {
                geom,
                a1,
                a2,
                b1,
                b2,
                value,
            } => {
                let (Some(ba), Some(bb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let v = *value;
                let parallel = Constraint2D::angle(
                    pair(ba, bb),
                    Local::dir(a2.x - a1.x, a2.y - a1.y),
                    Local::dir(b2.x - b1.x, b2.y - b1.y),
                    2,
                    0.0,
                    0,
                );
                // Created at zero: when other zero distances already put a point on both
                // lines, only the parallel piece is built.
                if self.zero_lines.contains(&id) && self.lines_already_joined(c) {
                    return (Shape::Single, vec![(self.next_seq(), parallel)]);
                }
                if v.abs() < lin {
                    // Collinear: parallel, and line a's foot of `b1` on line b.
                    let pa = self.world_point(ba, *a1);
                    let da = self.world_point(ba, *a2).minus(pa);
                    let q = self.world_point(bb, *b1);
                    let foot = pa.plus(da.scale(q.minus(pa).dot(da) / da.dot(da)));
                    let on = Constraint2D::PointOnLine {
                        geom: pair(ba, bb),
                        point: to_local(self.pose_of(ba), foot),
                        line1: *b1,
                        line2: *b2,
                    };
                    let pieces = vec![(self.next_seq(), parallel), (self.flagged_projection(), on)];
                    return (Shape::Single, pieces);
                }
                // The parallel piece, then the distance from `a1` to line b as a stick.
                let mut pieces = vec![(self.next_seq(), parallel)];
                pieces.extend(self.point_line_stick(id, ba, *a1, bb, *b1, *b2, v));
                (
                    Shape::LineStick {
                        value: v,
                        at: 1,
                        line_body: bb,
                    },
                    pieces,
                )
            }
            Constraint2D::SignedLineLineDistance {
                geom,
                a1,
                a2,
                b1,
                b2,
                value,
            } => {
                let (Some(ba), Some(bb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let v = *value;
                let parallel = Constraint2D::angle(
                    pair(ba, bb),
                    Local::dir(a2.x - a1.x, a2.y - a1.y),
                    Local::dir(b2.x - b1.x, b2.y - b1.y),
                    2,
                    0.0,
                    0,
                );
                let pa1 = self.world_point(ba, *a1);
                let da = self.world_point(ba, *a2).minus(pa1);
                let pb1 = self.world_point(bb, *b1);
                let pb2 = self.world_point(bb, *b2);
                let db = pb2.minus(pb1);
                if v.abs() < lin {
                    let foot = pa1.plus(da.scale(pb1.minus(pa1).dot(da) / da.dot(da)));
                    let on = Constraint2D::PointOnLine {
                        geom: pair(ba, bb),
                        point: to_local(self.pose_of(ba), foot),
                        line1: *b1,
                        line2: *b2,
                    };
                    let pieces = vec![(self.next_seq(), parallel), (self.flagged_projection(), on)];
                    return (Shape::Single, pieces);
                }
                // The reference points: with no sense set, the centroid of each line's
                // points (projected onto its line); with the sense set, each line's first
                // point.
                let sense = self
                    .constraints
                    .iter()
                    .find(|(h, _)| h.id == id)
                    .is_some_and(|(h, _)| h.sense);
                let (p1, p2) = if sense {
                    (pa1, pb1)
                } else {
                    let pa2 = self.world_point(ba, *a2);
                    let c1 = pa1.plus(pa2).scale(0.5);
                    let c2 = pb1.plus(pb2).scale(0.5);
                    (c1, pb1.plus(db.scale(c2.minus(pb1).dot(db) / db.dot(db))))
                };
                let piece = if self.stored_body(bb).grounded {
                    // Line b cannot move: line a's point is measured from line b turned to
                    // face against line a, so the sign stays that of line b on line a's left.
                    let foot = pa1.plus(da.scale(p1.minus(pa1).dot(da) / da.dot(da)));
                    let ua = da.unit();
                    let mut ub = db.unit();
                    if ub.dot(ua) > 0.0 {
                        ub = ub.scale(-1.0);
                    }
                    let pose_b = self.pose_of(bb);
                    Constraint2D::SignedPointLineDistance {
                        geom: pair(ba, bb),
                        point: to_local(self.pose_of(ba), foot),
                        line1: to_local(pose_b, pb1),
                        line2: to_local(pose_b, pb1.plus(ub)),
                        value: v,
                    }
                } else {
                    Constraint2D::SignedPointLineDistance {
                        geom: pair(bb, ba),
                        point: to_local(self.pose_of(bb), p2),
                        line1: *a1,
                        line2: *a2,
                        value: v,
                    }
                };
                let pieces = vec![(self.next_seq(), piece), (self.next_seq(), parallel)];
                (Shape::Single, pieces)
            }
            // The offset of two circles: their radius difference, then their centres (the
            // body origins) at distance zero, which is a coincidence.
            Constraint2D::OffsetCircles { geom, .. }
            | Constraint2D::OffsetCirclesVar { geom, .. } => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let origin = Local::pt(0.0, 0.0);
                let radii = match *c {
                    Constraint2D::OffsetCirclesVar { geom, swap, var } => {
                        Constraint2D::CircleVarDistance { geom, swap, var }
                    }
                    Constraint2D::OffsetCircles { geom, value, swap } => {
                        Constraint2D::CircleDistance { geom, value, swap }
                    }
                    _ => unreachable!(),
                };
                let pieces = vec![
                    (self.next_seq(), radii),
                    (self.next_seq(), coincidence(a, origin, b, origin)),
                ];
                (Shape::Single, pieces)
            }
            // A circle tangency with a gap and fixed radii: one helper holding both
            // centres where the gap puts them about the midpoint of the tangent points.
            Constraint2D::TangentCircles { geom, gap, .. }
                if gap.abs() > lin && self.radii_fixed(c) =>
            {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let origin = Local::pt(0.0, 0.0);
                let c1 = self.world_point(a, origin);
                let c2 = self.world_point(b, origin);
                let (r1, r2) = (self.radius(a).unwrap_or(0.0), self.radius(b).unwrap_or(0.0));
                let (p1, p2) = gap_centres(c1, r1, c2, r2, *gap, lin);
                let s = helper(self.new_helper(id, false));
                self.set_stands_for(s - HELPER_BASE, &[a, b]);
                let pieces = vec![
                    (self.next_seq(), coincidence(s, lp(p1), a, origin)),
                    (self.next_seq(), coincidence(s, lp(p2), b, origin)),
                ];
                (Shape::Single, pieces)
            }
            // The helper pivots about the fixed-radius centre and carries
            // the contact normal and tangent. The other centre lies on the
            // normal, one variable radius from the tangent.
            Constraint2D::TangentCircles { internal, gap, .. }
                if self.single_variable_circle(c).is_some() =>
            {
                let (fixed, variable, radius) = self.single_variable_circle(c).unwrap();
                let origin = Local::pt(0., 0.);
                let base = self.world_point(fixed, origin);
                let delta = self.world_point(variable, origin).minus(base);
                let radial = if delta.len() <= lin {
                    V2::new(1., 0.)
                } else {
                    delta.unit()
                };
                let encloses = *internal && self.radius(variable).unwrap_or_default() > radius;
                let contact = base.plus(radial.scale(if encloses {
                    -radius - *gap
                } else {
                    radius - *gap
                }));
                let tangent = radial
                    .perp()
                    .scale(if *internal && !encloses { 1. } else { -1. });
                let key = self.new_helper(id, false);
                self.set_stands_for(key, &[fixed, variable]);
                let s = helper(key);
                let pin = self.next_seq();
                let on = self.next_seq();
                self.flag_piece(on);
                let pieces = vec![
                    (pin, coincidence(fixed, origin, s, lp(base))),
                    (
                        on,
                        Constraint2D::PointOnLine {
                            geom: pair(variable, s),
                            point: origin,
                            line1: lp(base),
                            line2: lp(base.plus(radial)),
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::SignedPointLineRadius {
                            geom: pair(variable, s),
                            point: origin,
                            line1: lp(contact),
                            line2: lp(contact.plus(tangent)),
                        },
                    ),
                ];
                (Shape::CircleContact { fixed, radius }, pieces)
            }
            // A circle tangency with both radii variable: one helper per circle, each
            // carrying the line from its centre through its tangent point; each centre on
            // its own helper's line, the two lines coincident (parallel, and the first
            // centre on the second line), the first tangent point on the tangent line at
            // the second, and each tangent point a radius from its centre.
            Constraint2D::TangentCircles { geom, .. } => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                if !(self.is_radius_variable(a) && self.is_radius_variable(b)) {
                    return (Shape::Direct, Vec::new());
                }
                let origin = Local::pt(0.0, 0.0);
                let c1 = self.world_point(a, origin);
                let c2 = self.world_point(b, origin);
                let (r1, r2) = (self.radius(a).unwrap_or(0.0), self.radius(b).unwrap_or(0.0));
                let (t1, t2) = tangent_points(c1, r1, c2, r2, lin);
                let (u1, u2) = (t1.minus(c1), t2.minus(c2));
                let s1 = helper(self.new_helper(id, false));
                let s2 = helper(self.new_helper(id, false));
                let n2 = u2.unit();
                let pieces = vec![
                    (
                        self.flagged_projection(),
                        Constraint2D::PointOnLine {
                            geom: pair(a, s1),
                            point: origin,
                            line1: lp(c1),
                            line2: lp(c1.plus(u1)),
                        },
                    ),
                    (
                        self.flagged_projection(),
                        Constraint2D::PointOnLine {
                            geom: pair(b, s2),
                            point: origin,
                            line1: lp(c2),
                            line2: lp(c2.plus(u2)),
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::angle(pair(s1, s2), lp(u1), lp(u2), 2, 0.0, 0),
                    ),
                    (
                        self.flagged_projection(),
                        Constraint2D::PointOnLine {
                            geom: pair(s1, s2),
                            point: lp(c1),
                            line1: lp(c2),
                            line2: lp(c2.plus(u2)),
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::SignedPointLineDistance {
                            geom: pair(s1, s2),
                            point: lp(t1),
                            line1: lp(t2),
                            line2: lp(t2.plus(V2::new(n2.y, -n2.x))),
                            value: 0.0,
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::RadiusDistance {
                            geom: pair(a, s1),
                            local1: origin,
                            local2: lp(t1),
                            radius_body: a,
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::RadiusDistance {
                            geom: pair(b, s2),
                            local1: origin,
                            local2: lp(t2),
                            radius_body: b,
                        },
                    ),
                ];
                (Shape::Single, pieces)
            }
            // A line-circle tangency: a stick from the centre's foot `Q` on the line along
            // the unit normal `e` towards the centre (the line's left normal when the centre
            // is on the line). With a fixed radius: `Q` on the line, the stick's point
            // `Q + r·e` on the centre, and the stick kept parallel to the line.
            // Construction 1 or 2: the line `L′` (the line turned so the centre is on its
            // left). With a variable radius the centre's signed distance from `L′` moved
            // the gap to its left is the radius (and never negative), against that line's
            // reverse for construction 2. With fixed radii the centre's signed distance
            // from `L′` is `r + gap` (construction 1) or `gap − r` (construction 2); a
            // dimension variable on construction 1 measures from `L′` moved through the
            // circle's point nearest it, the centre never right of `L′`.
            Constraint2D::TangentLineCircle {
                geom,
                line1,
                line2,
                gap,
                con_type: k @ (1 | 2),
                mode,
                ..
            } => {
                let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let r = self.radius(cb).unwrap_or(0.0);
                let o = self.world_point(lb, *line1);
                let mut d = self.world_point(lb, *line2).minus(o).unit();
                let centre = self.world_point(cb, Local::pt(0.0, 0.0));
                if d.cross(centre.minus(o)) < 0.0 {
                    d = d.scale(-1.0).unit();
                }
                let pose = self.pose_of(lb);
                let origin = Local::pt(0.0, 0.0);
                let on =
                    |p: V2<f64>, dir: V2<f64>| (to_local(pose, p), to_local(pose, p.plus(dir)));
                let (l1, l2) = on(o, d);
                if !self.radii_fixed(c) {
                    let shifted = o.plus(perp_unit(d).scale(*gap));
                    let dir = if *k == 1 { d } else { d.scale(-1.0).unit() };
                    let (m1, m2) = on(shifted, dir);
                    let pieces = vec![
                        (
                            self.next_seq(),
                            Constraint2D::SignedPointLineRadius {
                                geom: pair(cb, lb),
                                point: origin,
                                line1: m1,
                                line2: m2,
                            },
                        ),
                        (
                            self.next_seq(),
                            Constraint2D::SignedPointLineLimit {
                                geom: pair(cb, lb),
                                point: origin,
                                line1: m1,
                                line2: m2,
                                value: 0.0,
                                at_most: false,
                            },
                        ),
                    ];
                    return (Shape::Single, pieces);
                }
                let var = self.dimension_variable(id).filter(|_| *k == 1);
                let Some(var) = var else {
                    let value = if *k == 1 { r + gap } else { gap - r };
                    let piece = signed_piece(pair(cb, lb), origin, l1, l2, value, *mode);
                    return (Shape::Single, vec![(self.next_seq(), piece)]);
                };
                let foot = line_closest(o, d, centre);
                let near = foot.plus(centre.minus(foot).unit().scale(r));
                let (p1, p2) = on(near, d);
                let measured = if self.dim_constant(var) {
                    Constraint2D::SignedPointLineDistance {
                        geom: pair(cb, lb),
                        point: origin,
                        line1: p1,
                        line2: p2,
                        value: *gap,
                    }
                } else {
                    Constraint2D::SignedPointLineVarDistance {
                        geom: pair(cb, lb),
                        point: origin,
                        line1: p1,
                        line2: p2,
                        var,
                    }
                };
                let pieces = vec![
                    (self.next_seq(), measured),
                    (
                        self.next_seq(),
                        Constraint2D::SignedPointLineLimit {
                            geom: pair(cb, lb),
                            point: origin,
                            line1: l1,
                            line2: l2,
                            value: 0.0,
                            at_most: false,
                        },
                    ),
                ];
                (Shape::Single, pieces)
            }
            // A line-circle tangency with a gap and a fixed radius: the centre's signed
            // distance from the line, turned so the centre is on its left, is the radius
            // less the gap. A tangent point lies on the line, and a helper placed (and
            // turning about) `H = C + v·u` (`u` the unit vector from the centre to its foot)
            // holds the centre at `H` and the point `T = foot(tangent point) − s·dir`,
            // `s = √(r² − (r − v)²)`, at the tangent point.
            Constraint2D::TangentLineCircle {
                geom,
                line1,
                line2,
                gap,
                tangent_point,
                mode,
                ..
            } if gap.abs() > lin && self.radii_fixed(c) => {
                let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let r = self.radius(cb).unwrap_or(0.0);
                let o = self.world_point(lb, *line1);
                let d = self.world_point(lb, *line2).minus(o);
                let centre = self.world_point(cb, Local::pt(0.0, 0.0));
                let (a, b) = if d.unit().cross(centre.minus(o)) < 0.0 {
                    (
                        *line1,
                        Local::pt(2.0 * line1.x - line2.x, 2.0 * line1.y - line2.y),
                    )
                } else {
                    (*line1, *line2)
                };
                let piece = signed_piece(pair(cb, lb), Local::pt(0.0, 0.0), a, b, r - gap, *mode);
                let mut pieces = vec![(self.next_seq(), piece)];
                if let Some((tb, tl)) = *tangent_point {
                    pieces.push((
                        self.next_seq(),
                        Constraint2D::PointOnLine {
                            geom: pair(tb, lb),
                            point: tl,
                            line1: *line1,
                            line2: *line2,
                        },
                    ));
                    let du = d.unit();
                    let foot = |p: V2<f64>| line_closest(o, du, p);
                    let s = (r * r - (r - gap) * (r - gap)).sqrt();
                    let t = foot(self.world_point(tb, tl)).minus(du.scale(s));
                    let h = centre.plus(foot(centre).minus(centre).unit().scale(*gap));
                    let sk = helper(self.new_helper_at(id, false, h));
                    self.set_stands_for(sk - HELPER_BASE, &[lb, cb]);
                    let pose = self.pose_of(sk);
                    pieces.push((
                        self.next_seq(),
                        coincidence(cb, Local::pt(0.0, 0.0), sk, to_local(pose, h)),
                    ));
                    pieces.push((self.next_seq(), coincidence(sk, to_local(pose, t), tb, tl)));
                }
                (Shape::Single, pieces)
            }
            // With a variable radius: the centre's signed distance from the line, turned so
            // the centre is on its left and moved the gap to its right, is the radius. A
            // tangent point lies on the line and on the circle.
            Constraint2D::TangentLineCircle {
                geom,
                line1,
                line2,
                gap,
                tangent_point,
                ..
            } if gap.abs() > lin => {
                let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let o = self.world_point(lb, *line1);
                let mut u = self.world_point(lb, *line2).minus(o).unit();
                let centre = self.world_point(cb, Local::pt(0.0, 0.0));
                if u.cross(centre.minus(o)) < 0.0 {
                    u = u.scale(-1.0);
                }
                let shifted = o.minus(perp_unit(u).scale(*gap));
                let pose = self.pose_of(lb);
                let piece = Constraint2D::SignedPointLineRadius {
                    geom: pair(cb, lb),
                    point: Local::pt(0.0, 0.0),
                    line1: to_local(pose, shifted),
                    line2: to_local(pose, shifted.plus(u)),
                };
                let mut pieces = vec![(self.next_seq(), piece)];
                if let Some((tb, tl)) = *tangent_point {
                    pieces.push((
                        self.next_seq(),
                        Constraint2D::PointOnLine {
                            geom: pair(tb, lb),
                            point: tl,
                            line1: *line1,
                            line2: *line2,
                        },
                    ));
                    pieces.push((
                        self.next_seq(),
                        Constraint2D::PointOnCircle {
                            geom: pair(tb, cb),
                            point: tl,
                        },
                    ));
                }
                (Shape::Single, pieces)
            }
            Constraint2D::TangentLineCircle {
                geom,
                line1,
                line2,
                tangent_point,
                con_type,
                mode,
                ..
            } => {
                let (Some(lb), Some(cb)) = (geom.body_a, geom.body_b) else {
                    return (Shape::Direct, Vec::new());
                };
                let r = self.radius(cb).unwrap_or(0.0);
                let o = self.world_point(lb, *line1);
                let d = self.world_point(lb, *line2).minus(o);
                let du = d.unit();
                let centre = self.world_point(cb, Local::pt(0.0, 0.0));
                // `Q` the centre's foot; `e` toward the centre, the line's left normal when
                // the centre is within the angular tolerance of the line or for
                // construction 4.
                let q = line_closest(o, du, centre);
                let qc = centre.minus(q);
                let e = if zero_length(qc, ang) || *con_type == 4 {
                    perp_unit(du).unit()
                } else {
                    qc.unit()
                };
                let s = helper(self.new_helper(id, false));
                // `Q` stays on the line through `Q` with normal `e`, fixed on the line's
                // body (a bound for an at-most or at-least mode).
                let la = perp_unit(e.unit()).scale(-1.0);
                let pose = self.pose_of(lb);
                let on_line = signed_piece(
                    pair(s, lb),
                    lp(q),
                    to_local(pose, q),
                    to_local(pose, q.plus(la)),
                    0.0,
                    *mode,
                );
                // The stick's copy of the line direction keeps a zero angle to it (the same
                // sense).
                let parallel = Constraint2D::angle(
                    pair(lb, s),
                    Local::dir(line2.x - line1.x, line2.y - line1.y),
                    lp(d.unit()),
                    0,
                    0.0,
                    0,
                );
                let origin = Local::pt(0.0, 0.0);
                let mut pieces = if self.radii_fixed(c) {
                    vec![
                        (self.next_seq(), on_line),
                        (
                            self.next_seq(),
                            coincidence(s, lp(q.plus(e.scale(r))), cb, origin),
                        ),
                        (self.next_seq(), parallel),
                    ]
                } else {
                    // With a variable radius the stick carries the line `M` through `Q`
                    // with left normal `e`: the centre lies the radius from `M` on its left
                    // (and never on its right), `Q` on the line, the stick parallel to the
                    // line; with a tangent point the centre also stays on the stick's
                    // normal through `Q`.
                    let m1 = lp(q);
                    let m2 = lp(q.plus(V2::new(e.y, -e.x)));
                    let mut pieces = vec![
                        (
                            self.next_seq(),
                            Constraint2D::SignedPointLineRadius {
                                geom: pair(cb, s),
                                point: origin,
                                line1: m1,
                                line2: m2,
                            },
                        ),
                        (self.next_seq(), on_line),
                        (self.next_seq(), parallel),
                    ];
                    if tangent_point.is_some() {
                        pieces.push((
                            self.next_seq(),
                            Constraint2D::PointOnLine {
                                geom: pair(cb, s),
                                point: origin,
                                line1: lp(q),
                                line2: lp(q.plus(e)),
                            },
                        ));
                    }
                    pieces.push((
                        self.next_seq(),
                        Constraint2D::SignedPointLineLimit {
                            geom: pair(cb, s),
                            point: origin,
                            line1: m1,
                            line2: m2,
                            value: 0.0,
                            at_most: false,
                        },
                    ));
                    pieces
                };
                // A tangent point is the stick's foot `Q`; when the radii count as fixed by
                // the solve mode and the point's body is free and has no other constraint,
                // the point lies on the line and on the circle instead.
                if let Some((tb, tl)) = *tangent_point {
                    let as_fixed = self.solve_mode & crate::system::solve_mode::RADII_AS_FIXED != 0;
                    if as_fixed && self.unconstrained_free_body(tb) {
                        pieces.push((
                            self.next_seq(),
                            Constraint2D::PointOnLine {
                                geom: pair(tb, lb),
                                point: tl,
                                line1: *line1,
                                line2: *line2,
                            },
                        ));
                        pieces.push((
                            self.next_seq(),
                            Constraint2D::PointOnCircle {
                                geom: pair(tb, cb),
                                point: tl,
                            },
                        ));
                    } else {
                        pieces.push((self.next_seq(), coincidence(s, lp(q), tb, tl)));
                    }
                }
                (Shape::Single, pieces)
            }
            _ => (Shape::Direct, Vec::new()),
        }
    }

    /// The point-line stick pieces for a distance `v` (at least the linear tolerance) from
    /// the point on `point_body` to the line on `lb`: the point coincident with a new stick
    /// helper, the stick line parallel to the line and its origin
    /// `Q = P + v·unit(F − P)` on the line (`F` the foot of `P`; the line's left normal
    /// when `P` is on the line).
    #[allow(clippy::too_many_arguments)]
    fn point_line_stick(
        &mut self,
        id: usize,
        point_body: usize,
        point: Local,
        lb: usize,
        line1: Local,
        line2: Local,
        v: f64,
    ) -> Vec<(u64, Constraint2D)> {
        let p = self.world_point(point_body, point);
        let o = self.world_point(lb, line1);
        let d = self.world_point(lb, line2).minus(o);
        let foot = o.plus(d.scale(p.minus(o).dot(d) / d.dot(d)));
        let fp = foot.minus(p);
        let u = if fp.len() == 0.0 {
            V2::new(-d.y, d.x).scale(1.0 / d.len())
        } else {
            fp.unit()
        };
        let q = p.plus(u.scale(v));
        let s = HELPER_BASE + self.new_helper(id, false);
        self.set_stands_for(s - HELPER_BASE, &[point_body, lb]);
        vec![
            (self.next_seq(), coincidence(point_body, point, s, lp(p))),
            (
                self.next_seq(),
                Constraint2D::angle(
                    pair(s, lb),
                    lp(d.unit()),
                    Local::dir(line2.x - line1.x, line2.y - line1.y),
                    2,
                    0.0,
                    0,
                ),
            ),
            (
                self.next_seq(),
                Constraint2D::PointOnLine {
                    geom: pair(s, lb),
                    point: lp(q),
                    line1,
                    line2,
                },
            ),
        ]
    }

    /// Whether zero distances already join the two lines of a line-line distance. For each
    /// line, the active zero point-line distances (value below the linear tolerance)
    /// touching that line's body whose own line is collinear with it collect one point per
    /// point body. The lines are joined when one body has the same point (within the
    /// linear tolerance) in both collections, or when an active zero unsigned point-point
    /// distance touches two different bodies of the two collections.
    fn lines_already_joined(&self, c: &Constraint2D) -> bool {
        let Constraint2D::LineLineDistance {
            geom,
            a1,
            a2,
            b1,
            b2,
            ..
        } = c
        else {
            return false;
        };
        let (Some(ba), Some(bb)) = (geom.body_a, geom.body_b) else {
            return false;
        };
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        let collect = |body: usize, l1: Local, l2: Local| -> Vec<(usize, V2<f64>)> {
            let o = self.world_point(body, l1);
            let d = self.world_point(body, l2).minus(o);
            let mut out: Vec<(usize, V2<f64>)> = Vec::new();
            for (h, k) in &self.constraints {
                if !h.active || !k.bodies().contains(&body) {
                    continue;
                }
                // Unsigned and signed point-line distances both count.
                let (point, point_body, line1, line1_body, line2, line2_body, value) = match k {
                    Constraint2D::PointLineDistance {
                        point,
                        point_body,
                        line1,
                        line1_body,
                        line2,
                        line2_body,
                        value,
                        ..
                    } => (
                        point, point_body, line1, line1_body, line2, line2_body, value,
                    ),
                    Constraint2D::SignedPointLineDistance {
                        geom:
                            BodyPair {
                                body_a: Some(a),
                                body_b: Some(b),
                            },
                        point,
                        line1,
                        line2,
                        value,
                    } => (point, a, line1, b, line2, b, value),
                    _ => continue,
                };
                if value.abs() >= lin {
                    continue;
                }
                let ko = self.world_point(*line1_body, *line1);
                let kd = self.world_point(*line2_body, *line2).minus(ko);
                if collinear(o, d, ko, kd, lin, ang) {
                    let p = self.world_point(*point_body, *point);
                    if let Some(e) = out.iter_mut().find(|(b, _)| b == point_body) {
                        e.1 = p;
                    } else {
                        out.push((*point_body, p));
                    }
                }
            }
            out
        };
        let first = collect(ba, *a1, *a2);
        let second = collect(bb, *b1, *b2);
        for (b, p) in &first {
            if let Some((_, q)) = second.iter().find(|(k, _)| k == b) {
                let e = p.minus(*q);
                if e.dot(e) <= lin * lin {
                    return true;
                }
            }
        }
        for (k1, _) in &first {
            for (k2, _) in &second {
                if k1 == k2 {
                    continue;
                }
                let joined = self.constraints.iter().any(|(h, k)| {
                    let zero = matches!(
                        k,
                        Constraint2D::PointPointDistance { signed: false, value, .. }
                            if value.abs() < lin
                    );
                    let bs = k.bodies();
                    h.active && zero && bs.contains(k1) && bs.contains(k2)
                });
                if joined {
                    return true;
                }
            }
        }
        false
    }

    /// Re-snaps the pieces of constraint `id` to the current geometry.
    fn reproject(&mut self, id: usize, c: &Constraint2D) {
        let ang = self.tol.angular_tolerance();
        let Some(prep) = self.prepared.get(&id) else {
            return;
        };
        let shape = prep.shape;
        match (shape, c) {
            (
                Shape::Stick { value } | Shape::SignedStick { value },
                Constraint2D::PointPointDistance {
                    geom,
                    local1,
                    local2,
                    ..
                },
            ) => {
                let (Some(a), Some(b)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                let Some(s1) = self.helper_index(id, 0) else {
                    return;
                };
                let pa = self.world_point(a, *local1);
                let pb = self.world_point(b, *local2);
                let ab = pb.minus(pa);
                let signed = matches!(shape, Shape::SignedStick { .. });
                let dir = if !signed && ab.len() <= ang {
                    V2::new(1.0, 0.0)
                } else {
                    ab.unit()
                };
                let end = pa.plus(dir.scale(value));
                let stick = self.pose_of(s1);
                let at_a = to_local(stick, pa);
                let at_end = to_local(stick, end);
                let s2_pose = self
                    .helper_index(id, 1)
                    .filter(|_| signed)
                    .map(|i| self.pose_of(i));
                let Some(prep) = self.prepared.get_mut(&id) else {
                    return;
                };
                if let Some((_, Constraint2D::CoincidentPoints { local2: l, .. })) =
                    prep.pieces.get_mut(0)
                {
                    *l = at_a;
                }
                if let Some((
                    _,
                    Constraint2D::CoincidentPoints {
                        local1: l,
                        local2: lb,
                        ..
                    },
                )) = prep.pieces.get_mut(1)
                {
                    *l = at_end;
                    *lb = *local2;
                }
                if let Some(s2) = s2_pose
                    && let Some((
                        _,
                        Constraint2D::Angle {
                            dir1: v1, dir2: v2, ..
                        },
                    )) = prep.pieces.get_mut(2)
                {
                    // Only the lower limit's vectors follow the geometry.
                    *v1 = dir_to_local(stick, ab);
                    *v2 = dir_to_local(s2, ab);
                }
            }
            (
                Shape::LineStick {
                    value,
                    at,
                    line_body,
                },
                _,
            ) => {
                let Some(s) = self.helper_index(id, 0) else {
                    return;
                };
                let lb = line_body;
                let stick = self.pose_of(s);
                let (ps_local, q_local, d_local) = match (
                    prep.pieces.get(at),
                    prep.pieces.get(at + 1),
                    prep.pieces.get(at + 2),
                ) {
                    (
                        Some((_, Constraint2D::CoincidentPoints { local2, .. })),
                        Some((_, Constraint2D::Angle { dir1, .. })),
                        Some((_, Constraint2D::PointOnLine { point, .. })),
                    ) => (*local2, *point, *dir1),
                    _ => return,
                };
                // Everything is measured against the stick's own line (its point and
                // direction), so the stick keeps its gap of `value` to the stick point.
                let ps = self.world_point(s, ps_local);
                let q = self.world_point(s, q_local);
                let d = self.state().ctx().pose(s).dir(d_local);
                let foot = q.plus(d.scale(ps.minus(q).dot(d) / d.dot(d)));
                let left = V2::new(-d.y, d.x).scale(1.0 / d.len());
                let line_free = {
                    let b = self.stored_body(lb);
                    !b.grounded && !b.externally_driven
                };
                let Some(prep) = self.prepared.get_mut(&id) else {
                    return;
                };
                if line_free {
                    // The stick line moves: through Ps + v·unit(F − Ps), same direction.
                    let fp = foot.minus(ps);
                    let u = if fp.len() == 0.0 { left } else { fp.unit() };
                    let origin = ps.plus(u.scale(value));
                    if let Some((_, Constraint2D::PointOnLine { point, .. })) =
                        prep.pieces.get_mut(at + 2)
                    {
                        *point = to_local(stick, origin);
                    }
                } else {
                    // The stick point moves: Ps = F + v·unit(Ps − F).
                    let pf = ps.minus(foot);
                    let u = if pf.len() == 0.0 { left } else { pf.unit() };
                    let np = foot.plus(u.scale(value));
                    if let Some((_, Constraint2D::CoincidentPoints { local2, .. })) =
                        prep.pieces.get_mut(at)
                    {
                        *local2 = to_local(stick, np);
                    }
                }
            }
            _ => {}
        }
    }

    /// The constraints the solver works on for the handles `items`: a compound's pieces
    /// (helper bodies resolved to their global index) or the constraint itself, each with
    /// its attach order.
    pub(super) fn expand<'a>(
        &self,
        items: impl IntoIterator<Item = (usize, &'a Constraint2D)>,
    ) -> Vec<(u64, Constraint2D)> {
        let mut out = Vec::new();
        for (id, c) in items {
            if self.dimension_disabled(id) {
                continue;
            }
            self.expand_one(id, c, self.seq_of(id), &mut out);
        }
        out
    }

    /// Appends what the solver works on for constraint `id` (a handle or a nested
    /// compound) with attach order `seq` when it is solved as itself: its pieces, each
    /// nested compound among them expanded in its place.
    fn expand_one(
        &self,
        id: usize,
        c: &Constraint2D,
        seq: u64,
        out: &mut Vec<(u64, Constraint2D)>,
    ) {
        let resolve = |piece: &Constraint2D| self.resolved(piece);
        match self.prepared.get(&id) {
            Some(p) if matches!(p.shape, Shape::Bound { .. }) => {
                if let Some(c) = resolve(&self.moded(id, c.clone())) {
                    out.push((seq, c));
                }
            }
            Some(p) if p.shape == Shape::Empty => {}
            Some(p) if !p.pieces.is_empty() => {
                for (i, (piece_seq, piece)) in p.pieces.iter().enumerate() {
                    if let Some(&(_, sub)) = p.nested.iter().find(|(k, _)| *k == i) {
                        self.expand_one(sub, piece, *piece_seq, out);
                    } else if let Some(piece) = resolve(piece) {
                        out.push((*piece_seq, piece));
                    }
                }
            }
            _ => {
                if let Some(c) = resolve(c) {
                    out.push((seq, c));
                }
            }
        }
    }

    /// The symmetry of two points (each a body and a local point) about line `a → b` on
    /// body `lb`, with the symmetry's value `v`; `piece` when the symmetry is a piece of
    /// another constraint.
    ///
    /// Both points on one body: the pieces made at creation ([`Self::build_at_creation`]),
    /// or none and never met on the line's body. A point on the line's body: the other
    /// point coincides with its mirror image, fixed on that body. Otherwise, in order:
    /// - *held apart* ([`Self::mirror_held_apart`]): two coincidences fix the points on
    ///   the line's body;
    /// - *on a shared line* ([`Self::mirror_on_shared_line`]): that line perpendicular to
    ///   the symmetry line and the two equal distances;
    /// - else, when `v` is within the linear tolerance of zero or below it, and the points
    ///   do not already sit on lines perpendicular to the symmetry line
    ///   ([`Self::points_on_perpendiculars`]), a helper stick parallel to the line's normal
    ///   with the first point on its line through the points' midpoint and the second on
    ///   that line moved `min(v, 0)` along the symmetry line (both points on a line
    ///   marked, see [`super::edges`]); the helper's rotation is locked when the line's
    ///   body has a met angle to a grounded body. Then, unless `v` is below the negative
    ///   tolerance, the pair of equal distances: the first point from the line, the second
    ///   from the line moved `max(v, 0)` along its normal and reversed; and with a helper,
    ///   for `|v|` within the tolerance, the anchor of [`Self::mirror_anchor`] kept at
    ///   least the linear tolerance on its side of the helper's line.
    #[allow(clippy::too_many_arguments)]
    fn mirrored_points(
        &mut self,
        id: usize,
        points: [(usize, Local); 2],
        lb: usize,
        a: Local,
        b: Local,
        v: f64,
        piece: bool,
    ) -> (Shape, Vec<(u64, Constraint2D)>) {
        let [(b1, l1), (b2, l2)] = points;
        if !piece {
            self.held_apart.remove(&id);
        }
        if b1 == b2 {
            return match self.prepared.get(&id) {
                Some(p) if p.shape == Shape::Kept => (Shape::Kept, p.pieces.clone()),
                _ => (Shape::Empty, Vec::new()),
            };
        }
        let (p1, p2) = (self.world_point(b1, l1), self.world_point(b2, l2));
        let la = self.world_point(lb, a);
        let dir = self.world_point(lb, b).minus(la).unit();
        let n = V2::new(-dir.y, dir.x);
        let mirror = |p: V2<f64>| p.minus(n.scale(2.0 * dir.cross(p.minus(la))));
        if b1 == lb || b2 == lb {
            let (on, local, other, image) = if b1 == lb {
                (b2, l2, b1, mirror(p1))
            } else {
                (b1, l1, b2, mirror(p2))
            };
            let fixed = to_local(self.pose_of(other), image);
            let piece = coincidence(on, local, other, fixed);
            return (Shape::Single, vec![(self.next_seq(), piece)]);
        }
        let lin = self.tol.linear_tolerance();
        let axis = (la, dir);
        let points = [(b1, l1, p1), (b2, l2, p2)];
        let held = self.mirror_held_apart(v, points, lb, axis);
        if held.is_some() && !piece {
            self.held_apart.insert(id);
        }
        if let Some(made) =
            held.or_else(|| self.mirror_on_shared_line(v, piece, points, lb, a, b, axis))
        {
            let pieces = made.into_iter().map(|c| (self.next_seq(), c)).collect();
            return (Shape::Single, pieces);
        }
        let mut pieces = Vec::new();
        let mut helper = None;
        let mid = p1.plus(p2).scale(0.5);
        if (v.abs() < lin || v < -lin) && !self.points_on_perpendiculars(b1, p1, b2, p2, lb, dir) {
            let key = self.new_helper(id, false);
            let s = HELPER_BASE + key;
            self.set_stands_for(key, &[b1, b2]);
            if self.axis_turned_by_grounded(lb)
                && let Some(h) = self.helpers.iter_mut().find(|h| h.key == key)
            {
                h.body.lock_rotation();
            }
            // The helper sits at the identity pose: its local frame is the world's.
            let along = Local::dir(n.x, n.y);
            let line_dir = dir_to_local(self.pose_of(lb), n);
            pieces.push((
                self.next_seq(),
                Constraint2D::angle(pair(s, lb), along, line_dir, 2, 0.0, 0),
            ));
            let second = mid.plus(dir.scale(v.min(0.0)));
            for ((body, local), on) in [((b1, l1), mid), ((b2, l2), second)] {
                let seq = self.next_seq();
                self.flag_piece(seq);
                pieces.push((
                    seq,
                    Constraint2D::PointOnLine {
                        geom: pair(body, s),
                        point: local,
                        line1: lp(on),
                        line2: lp(on.plus(n)),
                    },
                ));
            }
            helper = Some(s);
        }
        if v >= -lin {
            let pair_pieces = self.equal_distance_pair([(b1, l1), (b2, l2)], lb, a, b, axis, v);
            for piece in pair_pieces {
                pieces.push((self.next_seq(), piece));
            }
            if v.abs() <= lin
                && let Some(s) = helper
                && let Some((other, at)) = self.mirror_anchor(b1, lb)
            {
                let mut d = n;
                if n.cross(at.minus(mid)) < 0.0 {
                    d = d.scale(-1.0);
                }
                pieces.push((
                    self.next_seq(),
                    signed_piece(
                        pair(other, s),
                        to_local(self.pose_of(other), at),
                        lp(mid),
                        lp(mid.plus(d)),
                        lin,
                        2,
                    ),
                ));
            }
        }
        (Shape::Single, pieces)
    }

    /// The pair of equal distances of a symmetry of two points about the line `a → b` on
    /// `lb` (`axis` in world terms): the first point's distance from the line equals the
    /// second's from the line moved `max(v, 0)` along its normal and reversed. The first
    /// of the pair sits on the first point's edge and gives the solve the equation; the
    /// second, on the second point's edge, is its passive partner.
    fn equal_distance_pair(
        &self,
        points: [(usize, Local); 2],
        lb: usize,
        a: Local,
        b: Local,
        axis: (V2<f64>, V2<f64>),
        v: f64,
    ) -> [Constraint2D; 2] {
        let [(b1, l1), (b2, l2)] = points;
        let (la, dir) = axis;
        let n = V2::new(-dir.y, dir.x);
        let q = la.plus(n.scale(v.max(0.0)));
        let pose = self.pose_of(lb);
        let (qa, qb) = (to_local(pose, q), to_local(pose, q.minus(dir)));
        let half =
            |own: (usize, Local, Local, Local), other: (usize, Local, Local, Local), passive| {
                Constraint2D::EqualPointLineDistances {
                    geom: pair(own.0, lb),
                    point1: own.1,
                    point1_body: own.0,
                    line1a: own.2,
                    line1b: own.3,
                    line1_body: lb,
                    point2: other.1,
                    point2_body: other.0,
                    line2a: other.2,
                    line2b: other.3,
                    line2_body: lb,
                    absolute: false,
                    passive,
                }
            };
        [
            half((b1, l1, a, b), (b2, l2, qa, qb), false),
            half((b2, l2, qa, qb), (b1, l1, a, b), true),
        ]
    }

    /// The first active system constraint (in order of precedence) on `body`'s edges (only
    /// those to `other` when given) for which `pick` holds.
    fn first_on(
        &self,
        body: usize,
        other: Option<usize>,
        pick: impl Fn(usize, &Constraint2D) -> bool,
    ) -> Option<(usize, Constraint2D)> {
        self.body_constraints(body, other, true)
            .into_iter()
            .filter_map(|id| self.resolved(self.constraint(id)?).map(|c| (id, c)))
            .find(|(id, c)| pick(*id, c))
    }

    /// Whether constraint `id` is of family `code`, not driven by a dimension variable,
    /// and (when `equality`) an equality.
    fn plain_of(&self, id: usize, c: &Constraint2D, code: u16, equality: bool) -> bool {
        super::body_kinds::type_code(c) == Some(code)
            && !self.driven_by_variable(id, c)
            && (!equality || self.constraint_mode(id, c) == 0)
    }

    /// Whether constraint `id` is a zero point-line distance (within the linear tolerance,
    /// no dimension variable; an equality when `equality`).
    fn zero_point_line(&self, id: usize, c: &Constraint2D, equality: bool) -> bool {
        self.plain_of(id, c, super::body_kinds::code::POINT_LINE, equality)
            && self.value_or_zero(id).abs() < self.tol.linear_tolerance()
    }

    /// The point and the line a point-line constraint places: the point's body and
    /// position, the line's body, a point of the line and its direction.
    fn point_and_line(&self, c: &Constraint2D) -> Option<PointAndLine> {
        let g = self.geometries(c);
        match (g.first(), g.get(1)) {
            (Some(&(pb, Geo::Point(p))), Some(&(lb, Geo::Line(o, d)))) => Some((pb, p, lb, o, d)),
            _ => None,
        }
    }

    /// The body carrying a line both `b1` and `b2` sit on: walking `b1`'s active system
    /// constraints in order of precedence, the line body of the first zero point-line
    /// distance (no dimension variable) whose line body is not `exclude` and on whose body
    /// a zero point-line distance from `b2` has a colinear line.
    fn shared_line_body(&self, b1: usize, b2: usize, exclude: Option<usize>) -> Option<usize> {
        let (lin, ang) = (self.tol.linear_tolerance(), self.tol.angular_tolerance());
        for id in self.body_constraints(b1, None, true) {
            let Some(c) = self.constraint(id).and_then(|c| self.resolved(c)) else {
                continue;
            };
            if !self.zero_point_line(id, &c, false) {
                continue;
            }
            let Some((_, _, l, o, d)) = self.point_and_line(&c) else {
                continue;
            };
            if exclude == Some(l) {
                continue;
            }
            let hit = self.body_constraints(l, None, true).into_iter().any(|id2| {
                self.constraint(id2)
                    .and_then(|c2| self.resolved(c2))
                    .is_some_and(|c2| {
                        self.zero_point_line(id2, &c2, false)
                            && self.point_and_line(&c2).is_some_and(|(pb, _, _, o2, d2)| {
                                pb == b2 && super::body_kinds::colinear((o, d), (o2, d2), lin, ang)
                            })
                    })
            });
            if hit {
                return Some(l);
            }
        }
        None
    }

    /// The signed point-line distance that holds `b2` off a line on a body `M`, where `b1`
    /// sits on that line by a zero point-line distance (an equality, no dimension
    /// variable, `M` not `l`) and `M`'s line is perpendicular to body `l` by an angle of
    /// ±π/2 (an equality, within the linear tolerance, no dimension variable): the first
    /// such distance (an equality, not zero, no dimension variable), trying the bodies `M`
    /// in the order of `b1`'s constraints.
    fn perpendicular_offset(
        &self,
        l: usize,
        b1: usize,
        b2: usize,
    ) -> Option<(usize, Constraint2D)> {
        let lin = self.tol.linear_tolerance();
        let ms: Vec<usize> = self
            .body_constraints(b1, None, true)
            .into_iter()
            .filter_map(|id| {
                let c = self.resolved(self.constraint(id)?)?;
                if !self.zero_point_line(id, &c, true) {
                    return None;
                }
                Self::other_body(&c, b1).filter(|&m| m != l)
            })
            .collect();
        for m in ms {
            let perpendicular = self.first_on(l, Some(m), |id, c| {
                self.plain_of(id, c, super::body_kinds::code::ANGLE, true)
                    && c.angle_spec()
                        .is_some_and(|s| (s.value.abs() - std::f64::consts::FRAC_PI_2).abs() < lin)
            });
            if perpendicular.is_none() {
                continue;
            }
            if let Some(found) = self.first_on(m, Some(b2), |id, c| {
                self.plain_of(id, c, super::body_kinds::code::SIGNED_POINT_LINE, true)
                    && self.value_or_zero(id).abs() > lin
            }) {
                return Some(found);
            }
        }
        None
    }

    /// The symmetry's points *held apart*: for a value within the linear tolerance of
    /// zero, when the two points are a known distance `d` apart, either by a signed
    /// point-line distance [`Self::perpendicular_offset`] from a line both points sit on
    /// ([`Self::shared_line_body`]) — its point on one of them and its line through the
    /// other, or its point on neither — or else by the first equal point-point distance
    /// between their bodies (not zero, no dimension variable, its points at theirs), and
    /// each point sits on the line of the first zero point-line distance between its body
    /// and the line's body (no dimension variable), that line perpendicular to the
    /// symmetry line: the two coincidences fixing the points on the line's body at
    /// `d / 2` either side of the symmetry line, from where the second point's line meets
    /// it, the first point on its own side.
    fn mirror_held_apart(
        &self,
        v: f64,
        points: [(usize, Local, V2<f64>); 2],
        lb: usize,
        axis: (V2<f64>, V2<f64>),
    ) -> Option<Vec<Constraint2D>> {
        let [(b1, l1, p1), (b2, l2, p2)] = points;
        let lin = self.tol.linear_tolerance();
        if v.abs() > lin {
            return None;
        }
        let offset = self.shared_line_body(b1, b2, None).and_then(|l| {
            self.perpendicular_offset(l, b1, b2)
                .or_else(|| self.perpendicular_offset(l, b2, b1))
        });
        let d = match offset {
            Some((id, c)) => {
                let (pb, p, _, o, dl) = self.point_and_line(&c)?;
                let through = |q: V2<f64>| super::body_kinds::on_line(q, o, dl, lin);
                if pb == b1 && !(same_point(p, p1, lin) && through(p2))
                    || pb == b2 && !(same_point(p, p2, lin) && through(p1))
                {
                    return None;
                }
                self.value_or_zero(id).abs()
            }
            None => {
                let (id, c) = self.first_on(b1, Some(b2), |id, c| {
                    self.plain_of(id, c, super::body_kinds::code::POINT_POINT, true)
                        && self.value_or_zero(id).abs() > lin
                })?;
                let at = |body: usize| match self.geometry_on(&c, body) {
                    Geo::Point(q) => Some(q),
                    _ => None,
                };
                if !same_point(at(b1)?, p1, lin) || !same_point(at(b2)?, p2, lin) {
                    return None;
                }
                self.value_or_zero(id)
            }
        };
        let (la, dir) = axis;
        let across = |body: usize, p: V2<f64>| {
            let (_, c) =
                self.first_on(body, Some(lb), |id, c| self.zero_point_line(id, c, false))?;
            let (_, q, _, o, dl) = self.point_and_line(&c)?;
            (same_point(q, p, lin) && self.perpendicular_to(dl, dir)).then_some(o)
        };
        across(b1, p1)?;
        let o2 = across(b2, p2)?;
        let foot = la.plus(dir.scale(o2.minus(la).dot(dir)));
        let mut n = V2::new(-dir.y, dir.x);
        if dir.cross(p1.minus(la)) < 0.0 {
            n = n.scale(-1.0);
        }
        let t1 = foot.plus(n.scale(d * 0.5));
        let t2 = foot.minus(n.scale(d * 0.5));
        let pose = self.pose_of(lb);
        Some(vec![
            coincidence(b1, l1, lb, to_local(pose, t1)),
            coincidence(b2, l2, lb, to_local(pose, t2)),
        ])
    }

    /// Whether direction `d` is perpendicular to unit direction `dir` (within the angular
    /// tolerance).
    fn perpendicular_to(&self, d: V2<f64>, dir: V2<f64>) -> bool {
        d.unit().dot(dir).abs() <= self.tol.angular_tolerance()
    }

    /// The symmetry's points *on a shared line*: for a top-level symmetry whose value is
    /// within the linear tolerance of zero, whose points do not already sit on lines
    /// perpendicular to the symmetry line, both point bodies (see
    /// [`super::body_kinds`]), when both points sit on a line of another body `L`
    /// ([`Self::shared_line_body`], the line's body excluded) and no angle joins the line's
    /// body and `L`: `L`'s line (that of the first zero point-line distance, an equality,
    /// from the first point's body) perpendicular to the symmetry line, and the pair of
    /// equal distances.
    #[allow(clippy::too_many_arguments)]
    fn mirror_on_shared_line(
        &self,
        v: f64,
        nested: bool,
        points: [(usize, Local, V2<f64>); 2],
        lb: usize,
        a: Local,
        b: Local,
        axis: (V2<f64>, V2<f64>),
    ) -> Option<Vec<Constraint2D>> {
        let [(b1, l1, p1), (b2, l2, p2)] = points;
        let lin = self.tol.linear_tolerance();
        if v.abs() > lin
            || self.points_on_perpendiculars(b1, p1, b2, p2, lb, axis.1)
            || nested
            || !self.is_point_body(b1)
            || !self.is_point_body(b2)
        {
            return None;
        }
        let l = self.shared_line_body(b1, b2, Some(lb))?;
        let first = self.first_on(b1, Some(l), |id, c| self.zero_point_line(id, c, true));
        let angle = |_: usize, c: &Constraint2D| {
            super::body_kinds::type_code(c) == Some(super::body_kinds::code::ANGLE)
        };
        if self.first_on(lb, Some(l), angle).is_some() {
            return None;
        }
        // Without such a distance nothing is made.
        let (_, c1) = first?;
        let (_, _, _, _, ld) = self.point_and_line(&c1)?;
        let mut pieces = vec![Constraint2D::angle(
            pair(l, lb),
            dir_to_local(self.pose_of(l), ld),
            dir_to_local(self.pose_of(lb), axis.1),
            2,
            std::f64::consts::FRAC_PI_2,
            0,
        )];
        pieces.extend(self.equal_distance_pair([(b1, l1), (b2, l2)], lb, a, b, axis, 0.0));
        Some(pieces)
    }

    /// Whether the symmetry line's body `lb` has an active angle (in order of precedence,
    /// the first that qualifies) to a grounded body, and that angle is met.
    fn axis_turned_by_grounded(&self, lb: usize) -> bool {
        self.body_constraints(lb, None, true).into_iter().any(|id| {
            self.constraint(id).is_some_and(|c| {
                self.resolved(c).is_some_and(|r| {
                    super::body_kinds::type_code(&r) == Some(super::body_kinds::code::ANGLE)
                        && Self::other_body(&r, lb).is_some_and(|o| self.body_grounded(o))
                        && self.handle_met(id, c)
                })
            })
        })
    }

    /// Whether body `b` (a global index) is grounded.
    fn body_grounded(&self, b: usize) -> bool {
        let n = self.bodies.len();
        if b < n {
            self.bodies[b].grounded
        } else {
            self.helpers.get(b - n).is_some_and(|h| h.body.grounded)
        }
    }

    /// The *anchor* of a symmetry with a helper: the first active point on a circle on the
    /// line's body `lb` whose circle is on another body `X` gives a point `P` (on `lb`);
    /// when some active constraint on `X` is a point on a circle with `b1` at its other
    /// end, or a tangency (line-circle or circle-circle) of zero value whose tangent point
    /// is on `b1`, and the first active zero point-point distance on `lb` has its point on
    /// its other body at `P`: that other body and `P`.
    fn mirror_anchor(&self, b1: usize, lb: usize) -> Option<(usize, V2<f64>)> {
        use super::body_kinds::code as k;
        let lin = self.tol.linear_tolerance();
        let (_, c) = self.first_on(lb, None, |_, c| {
            super::body_kinds::type_code(c) == Some(k::POINT_ON_CIRCLE)
        })?;
        let g = self.geometries(&c);
        let (&(_, Geo::Point(p)), &(x, _)) = (g.first()?, g.get(1)?) else {
            return None;
        };
        if x == lb {
            return None;
        }
        let ties = self.body_constraints(x, None, true).into_iter().any(|id| {
            self.constraint(id)
                .and_then(|c| self.resolved(c))
                .is_some_and(|c| {
                    match super::body_kinds::type_code(&c) {
                        Some(k::POINT_ON_CIRCLE) => Self::other_body(&c, x) == Some(b1),
                        Some(k::TANGENT_LINE_CIRCLE) => {
                            self.value_or_zero(id).abs() < lin
                                && matches!(
                                    c,
                                    Constraint2D::TangentLineCircle {
                                        tangent_point: Some((t, _)),
                                        ..
                                    } if t == b1
                                )
                        }
                        // A circle-circle tangency carries no tangent point here.
                        _ => false,
                    }
                })
        });
        if !ties {
            return None;
        }
        let (_, d) = self.first_on(lb, None, |id, c| {
            super::body_kinds::type_code(c) == Some(k::POINT_POINT)
                && self.value_or_zero(id).abs() < lin
        })?;
        let other = Self::other_body(&d, lb)?;
        match self.geometry_on(&d, other) {
            Geo::Point(q) if p.minus(q).len() <= lin => Some((other, p)),
            _ => None,
        }
    }

    /// The symmetry of line `lines[0]` and line `lines[1]` (each a body and two local
    /// points) about line `a → c` on body `lb`, on two bodies. Two helpers: the first
    /// carries a point `A` on the first line and that line's normal `D1`, the second a
    /// point `B` on the second line and its normal `D2`, with `A`/`B` and `A + D1`/`B + D2`
    /// symmetric about the axis and each normal parallel to its helper's copy. When the
    /// second line's body is grounded the second line seeds them (`B` its point, `A` that
    /// point's mirror image), otherwise the first.
    fn symmetric_lines(
        &mut self,
        id: usize,
        lines: [(usize, Local, Local); 2],
        lb: usize,
        a: Local,
        c: Local,
    ) -> (Shape, Vec<(u64, Constraint2D)>) {
        let la = self.world_point(lb, a);
        let m = self.world_point(lb, c).minus(la).unit();
        let mn = V2::new(-m.y, m.x);
        let mirror_pt = |p: V2<f64>| p.minus(mn.scale(2.0 * m.cross(p.minus(la))));
        let mirror_dir = |v: V2<f64>| v.minus(mn.scale(2.0 * v.dot(mn)));
        let geo: Vec<(V2<f64>, V2<f64>)> = lines
            .iter()
            .map(|&(b, p, q)| {
                let p = self.world_point(b, p);
                let u = self.world_point(b, q).minus(p).unit();
                (p, V2::new(-u.y, u.x))
            })
            .collect();
        let (p1, n1) = geo[0];
        let (q2, n2) = geo[1];
        let (pa, pb, d1, d2) = if self.stored_body(lines[1].0).grounded {
            (mirror_pt(q2), q2, mirror_dir(n2), n2)
        } else {
            (p1, mirror_pt(p1), n1, mirror_dir(n1))
        };
        let s = [
            HELPER_BASE + self.new_helper(id, false),
            HELPER_BASE + self.new_helper(id, false),
        ];
        for &h in &s {
            self.set_stands_for(h - HELPER_BASE, &[lines[0].0, lines[1].0]);
        }
        let mut pieces = Vec::new();
        // The two point symmetries are made among the other pieces but build their own
        // pieces after them.
        self.next_seq();
        for (k, at) in [pa, pb].into_iter().enumerate() {
            let (body, la1, la2) = lines[k];
            pieces.push((
                self.next_seq(),
                Constraint2D::PointOnLine {
                    geom: pair(s[k], body),
                    point: lp(at),
                    line1: la1,
                    line2: la2,
                },
            ));
        }
        self.next_seq();
        for (k, (n, d)) in [(n1, d1), (n2, d2)].into_iter().enumerate() {
            let body = lines[k].0;
            pieces.push((
                self.next_seq(),
                Constraint2D::angle(
                    pair(body, s[k]),
                    dir_to_local(self.pose_of(body), n),
                    Local::dir(d.x, d.y),
                    2,
                    0.0,
                    0,
                ),
            ));
        }
        let (_, first) =
            self.mirrored_points(id, [(s[0], lp(pa)), (s[1], lp(pb))], lb, a, c, 0.0, true);
        let (_, second) = self.mirrored_points(
            id,
            [(s[0], lp(pa.plus(d1))), (s[1], lp(pb.plus(d2)))],
            lb,
            a,
            c,
            0.0,
            true,
        );
        pieces.extend(first);
        pieces.extend(second);
        (Shape::Single, pieces)
    }

    /// The symmetry of direction `dirs[0]` on `bodies[0]` and `dirs[1]` on `bodies[1]`
    /// about line `a → c` on body `lb`: two helpers, each with the line's point `P`
    /// coincident with the line's, the helpers' points `P + v1` and `P + v2` symmetric
    /// about the line, and each direction keeping its angle zero (codirectional) to its
    /// helper's copy.
    #[allow(clippy::too_many_arguments)]
    fn symmetric_directions(
        &mut self,
        id: usize,
        bodies: [usize; 2],
        dirs: [Local; 2],
        lb: usize,
        a: Local,
        c: Local,
    ) -> (Shape, Vec<(u64, Constraint2D)>) {
        let p = self.world_point(lb, a);
        let v: Vec<V2<f64>> = bodies
            .iter()
            .zip(dirs)
            .map(|(&b, d)| self.state().ctx().pose(b).dir(d))
            .collect();
        let s = [
            HELPER_BASE + self.new_helper(id, false),
            HELPER_BASE + self.new_helper(id, false),
        ];
        for &h in &s {
            self.set_stands_for(h - HELPER_BASE, &bodies);
        }
        let mut pieces = Vec::new();
        for &h in &s {
            pieces.push((self.next_seq(), coincidence(h, lp(p), lb, a)));
        }
        // The point symmetry is made before the angles but builds its own pieces after
        // them.
        self.next_seq();
        let mut angles = Vec::new();
        for k in 0..2 {
            angles.push((
                self.next_seq(),
                Constraint2D::angle(
                    pair(bodies[k], s[k]),
                    dirs[k],
                    Local::dir(v[k].x, v[k].y),
                    0,
                    0.0,
                    0,
                ),
            ));
        }
        let (_, sym) = self.mirrored_points(
            id,
            [(s[0], lp(p.plus(v[0]))), (s[1], lp(p.plus(v[1])))],
            lb,
            a,
            c,
            0.0,
            true,
        );
        pieces.extend(angles);
        pieces.extend(sym);
        (Shape::Single, pieces)
    }

    /// The pieces of a symmetry of two lines on one body `b` about line `a → c` on `lb`:
    /// two points fixed on `b` kept on the axis. Parallel lines: the midpoints between the
    /// first line's point `P` (and `P + u1`) and their feet along the first line's normal on
    /// the second line. Crossing lines: their intersection and the point at unit distance
    /// along both lines on the bisector closer to the axis direction. `None` when an
    /// intersection is missing.
    fn one_body_line_symmetry(
        &mut self,
        b: usize,
        l1: (V2<f64>, V2<f64>),
        l2: (V2<f64>, V2<f64>),
        lb: usize,
        a: Local,
        c: Local,
    ) -> Option<Vec<(u64, Constraint2D)>> {
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        let u1 = l1.1.minus(l1.0).unit();
        let u2 = l2.1.minus(l2.0).unit();
        let perp = |v: V2<f64>| V2::new(-v.y, v.x);
        let (first, second) = if parallel(u1, u2, ang) {
            let a1 = l1.0;
            let a2 = a1.plus(u1);
            let x = intersect((l2.0, u2), (a1, perp(u1)), lin, ang)?;
            let y = intersect((l2.0, u2), (a2, perp(u1)), lin, ang)?;
            (a1.plus(x).scale(0.5), a2.plus(y).scale(0.5))
        } else {
            let x = intersect((l1.0, u1), (l2.0, u2), lin, ang)?;
            let across = (x.plus(u2), perp(u2));
            let i1 = intersect((x.plus(u1), perp(u1)), across, lin, ang)?;
            let i2 = intersect((x.minus(u1), perp(u1)), across, lin, ang)?;
            let m = self
                .world_point(lb, c)
                .minus(self.world_point(lb, a))
                .unit();
            let c1 = i1.minus(x).unit();
            let c2 = i2.minus(x).unit();
            let pick = if m.dot(c2).abs() > m.dot(c1).abs() {
                i2
            } else {
                i1
            };
            (x, pick)
        };
        let pose = self.pose_of(b);
        let mut pieces = Vec::new();
        for p in [first, second] {
            pieces.push((
                self.next_seq(),
                Constraint2D::PointOnLine {
                    geom: pair(b, lb),
                    point: to_local(pose, p),
                    line1: a,
                    line2: c,
                },
            ));
        }
        Some(pieces)
    }

    /// The pieces a constraint makes when it is created. A symmetry of two points on one
    /// body (not the line's body) keeps the segment between them parallel to the line's
    /// normal (the segment's direction, or the normal itself when the points are within the
    /// linear tolerance of each other) and its midpoint on the line, from the geometry at
    /// creation; no later build replaces them.
    pub(super) fn build_at_creation(&mut self, id: usize, c: &Constraint2D) {
        let pieces = match c {
            Constraint2D::MirroredPoints {
                geom,
                local1,
                local2,
                line1,
                line1_body,
                line2,
                line2_body,
                ..
            } => {
                let (Some(b1), Some(b2)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                let lb = *line1_body;
                if b1 != b2 || b1 == lb || *line2_body != lb {
                    return;
                }
                self.one_body_symmetry(b1, *local1, *local2, lb, *line1, *line2)
            }
            Constraint2D::SymmetricLines {
                geom,
                line1a,
                line1b,
                line2a,
                line2b,
                axis1,
                axis2,
                axis_body,
            } => {
                let (Some(b1), Some(b2)) = (geom.body_a, geom.body_b) else {
                    return;
                };
                if b1 != b2 {
                    return;
                }
                let at = |l: Local| self.world_point(b1, l);
                let Some(pieces) = self.one_body_line_symmetry(
                    b1,
                    (at(*line1a), at(*line1b)),
                    (at(*line2a), at(*line2b)),
                    *axis_body,
                    *axis1,
                    *axis2,
                ) else {
                    return;
                };
                pieces
            }
            _ => return,
        };
        self.prepared.insert(
            id,
            Prepared {
                value: c.value().unwrap_or(0.0),
                sense: false,
                kind: c.kind_name(),
                fixed: self.radii_fixed(c),
                pieces,
                shape: Shape::Kept,
                nested: Vec::new(),
                flagged: Vec::new(),
            },
        );
        self.place_pieces(id, c);
    }

    /// The symmetry pieces of points `l1` and `l2` on one body `b` about line `a → c` on
    /// body `lb`: the segment between them parallel to the line's normal (the segment's
    /// direction, or the normal itself when the points are within the linear tolerance of
    /// each other) and its midpoint on the line.
    fn one_body_symmetry(
        &mut self,
        b: usize,
        l1: Local,
        l2: Local,
        lb: usize,
        a: Local,
        c: Local,
    ) -> Vec<(u64, Constraint2D)> {
        let lin = self.tol.linear_tolerance();
        let (p1, p2) = (self.world_point(b, l1), self.world_point(b, l2));
        let la = self.world_point(lb, a);
        let dir = self.world_point(lb, c).minus(la).unit();
        let n = V2::new(-dir.y, dir.x);
        let seg = p2.minus(p1);
        let u = if seg.len() >= lin { seg.unit() } else { n };
        let mid = p1.plus(seg.scale(0.5));
        vec![
            (
                self.next_seq(),
                Constraint2D::angle(
                    pair(b, lb),
                    dir_to_local(self.pose_of(b), u),
                    dir_to_local(self.pose_of(lb), n),
                    2,
                    0.0,
                    0,
                ),
            ),
            (
                self.next_seq(),
                Constraint2D::PointOnLine {
                    geom: pair(b, lb),
                    point: to_local(self.pose_of(b), mid),
                    line1: a,
                    line2: c,
                },
            ),
        ]
    }

    /// Whether each point already sits on a line perpendicular to direction `dir`: the
    /// first zero point-line distance between the point's body and body `lb` (no dimension
    /// variable) has its point within the linear tolerance of the point and its line
    /// perpendicular to `dir`.
    fn points_on_perpendiculars(
        &self,
        b1: usize,
        p1: V2<f64>,
        b2: usize,
        p2: V2<f64>,
        lb: usize,
        dir: V2<f64>,
    ) -> bool {
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        let on_one = |body: usize, at: V2<f64>| {
            let found = self.constraints.iter().find_map(|(h, c)| match c {
                Constraint2D::PointLineDistance {
                    point,
                    point_body,
                    line1,
                    line1_body,
                    line2,
                    value,
                    ..
                } if value.abs() < lin
                    && !self.dim_vars.contains_key(&h.id)
                    && ((*point_body == body && *line1_body == lb)
                        || (*point_body == lb && *line1_body == body)) =>
                {
                    Some((*point, *point_body, *line1, *line2, *line1_body))
                }
                _ => None,
            });
            let Some((point, pb, line1, line2, line_b)) = found else {
                return false;
            };
            let q = self.world_point(pb, point);
            let d = self
                .world_point(line_b, line2)
                .minus(self.world_point(line_b, line1))
                .unit();
            q.minus(at).len() <= lin && d.dot(dir).abs() <= ang
        };
        on_one(b1, p1) && on_one(b2, p2)
    }

    /// The attach order of a user constraint.
    pub(super) fn seq_of(&self, id: usize) -> u64 {
        self.seqs.get(&id).copied().unwrap_or(u64::MAX)
    }

    /// Whether an active constraint was built as never met (see [`Shape::Empty`]), itself
    /// or in a compound nested in it.
    pub(super) fn has_never_met(&self) -> bool {
        self.constraints
            .iter()
            .any(|(h, c)| h.active && !self.own_met_applies(h.id, c) && self.never_met(h.id))
    }

    /// Whether constraint `id` or a compound nested in it was built as never met.
    fn never_met(&self, id: usize) -> bool {
        self.prepared.get(&id).is_some_and(|p| {
            p.shape == Shape::Empty || p.nested.iter().any(|&(_, sub)| self.never_met(sub))
        })
    }

    /// Whether constraint `id` is met by its own row rather than by its pieces: a circle
    /// symmetry whose radii count as fixed.
    pub(super) fn own_met_applies(&self, _id: usize, c: &Constraint2D) -> bool {
        matches!(c, Constraint2D::SymmetricCircles { .. }) && self.radii_fixed(c)
            || matches!(
                c,
                Constraint2D::TangentLineBSpline {
                    end_bias: Some(_),
                    ..
                }
            )
    }

    /// Whether an own met row passes: below the linear tolerance, or at it for a line
    /// tangent to a B-spline end.
    fn own_row_passes(c: &Constraint2D, row: f64, lin: f64) -> bool {
        if matches!(c, Constraint2D::TangentLineBSpline { .. }) {
            row.abs() <= lin
        } else {
            row < lin && -lin < row
        }
    }

    /// Whether every active constraint met by its own row is met at `ctx`: the row below
    /// the linear tolerance.
    pub(super) fn own_rows_met<C: Ctx<f64> + Copy>(&self, ctx: C) -> bool {
        let lin = self.tol.linear_tolerance();
        let mut rows = Vec::new();
        self.constraints.iter().all(|(h, c)| {
            !h.active || !self.own_met_applies(h.id, c) || {
                c.residuals(0, ctx, &mut rows);
                Self::own_row_passes(c, rows[0], lin)
            }
        })
    }

    /// Whether the constraint behind handle `id` is met: every piece of a compound, or the
    /// constraint itself; never for one built as never met.
    pub(super) fn handle_met(&self, id: usize, c: &Constraint2D) -> bool {
        self.met_of(id, c)
    }

    /// Whether constraint `id` (a handle or a nested compound) is met: by its own row when
    /// that applies, never when built as never met, else every piece (each nested compound
    /// by the same rule), or the constraint itself.
    fn met_of(&self, id: usize, c: &Constraint2D) -> bool {
        let Some(resolved) = self.resolved(c) else {
            return false;
        };
        if self.own_met_applies(id, &resolved) {
            let mut rows = Vec::new();
            resolved.residuals(0, self.state().ctx(), &mut rows);
            let lin = self.tol.linear_tolerance();
            return Self::own_row_passes(&resolved, rows[0], lin);
        }
        match self.prepared.get(&id) {
            Some(p) if matches!(p.shape, Shape::Bound { .. }) => {
                self.constraint_met(&self.moded(id, resolved))
            }
            Some(p) if p.shape == Shape::Empty => false,
            Some(p) if !p.pieces.is_empty() => {
                p.pieces.iter().enumerate().all(|(i, (_, piece))| {
                    match p.nested.iter().find(|(k, _)| *k == i) {
                        Some(&(_, sub)) => self.met_of(sub, piece),
                        None => self
                            .resolved(piece)
                            .is_some_and(|q| self.constraint_met(&q)),
                    }
                })
            }
            _ => self.constraint_met(&resolved),
        }
    }

    /// Carry a distance helper along with a closed-form placement. Its
    /// first point meets the user point, its other point meets the foot
    /// on the line. Either orientation of the parallel helper is valid.
    pub(super) fn align_line_stick(&mut self, id: usize) {
        let Some(prep) = self.prepared.get(&id) else {
            return;
        };
        let Shape::LineStick {
            at: 0, line_body, ..
        } = prep.shape
        else {
            return;
        };
        let [
            (
                _,
                Constraint2D::CoincidentPoints {
                    geom,
                    local1,
                    local2,
                },
            ),
            _,
            (
                _,
                Constraint2D::PointOnLine {
                    point,
                    line1,
                    line2,
                    ..
                },
            ),
        ] = prep.pieces.as_slice()
        else {
            return;
        };
        let (Some(i), Some(index)) = (geom.body_a, self.helper_index(id, 0)) else {
            return;
        };
        let p = self.world_point(i, *local1);
        let a = self.world_point(line_body, *line1);
        let n = self.world_point(line_body, *line2).minus(a).unit().perp();
        let target = n.scale(a.minus(p).dot(n));
        let origin = V2::new(local2.x, local2.y);
        let gap = V2::new(point.x, point.y).minus(origin);
        if target.len() <= self.tol.linear_tolerance() || gap.len() <= self.tol.linear_tolerance() {
            return;
        }
        let angle = gap.cross(target).atan2(gap.dot(target));
        let (sin, cos) = angle.sin_cos();
        let h = &mut self.helpers[index - self.bodies.len()].body;
        h.angle = angle;
        h.x = p.x - (origin.x * cos - origin.y * sin);
        h.y = p.y - (origin.x * sin + origin.y * cos);
    }

    /// The helper poses, for the snapshot.
    pub(super) fn helper_poses(&self) -> Vec<(f64, f64, f64, f64)> {
        self.helpers
            .iter()
            .map(|h| (h.body.x, h.body.y, h.body.angle, h.body.norm))
            .collect()
    }

    /// Puts the helper poses back from a snapshot taken with the same helpers.
    pub(super) fn restore_helper_poses(&mut self, snap: &Snapshot) {
        if snap.helpers.len() != self.helpers.len() {
            return;
        }
        for (h, &(x, y, a, n)) in self.helpers.iter_mut().zip(&snap.helpers) {
            h.body.x = x;
            h.body.y = y;
            h.body.angle = a;
            h.body.norm = n;
        }
    }
}

/// The tangent points of a circle tangency: the line through both centres (along `x` when
/// they coincide) meets each circle twice, at `c − r·u` then `c + r·u`; of the four
/// pairs the nearest is taken, an earlier pair winning a tie within `lin`.
/// Whether two directions are parallel either way: their unit vectors (the second
/// flipped onto the first's side) within `tol` of each other.
/// The foot of `p` on the line through `o` with unit direction `du`.
fn line_closest(o: V2<f64>, du: V2<f64>, p: V2<f64>) -> V2<f64> {
    let t = (p.y - o.y) * du.y + (p.x - o.x) * du.x;
    V2::new(t * du.x + o.x, t * du.y + o.y)
}

/// The unit left normal `(−y, x)/|v|` of `v` (zero for a zero vector).
fn perp_unit(v: V2<f64>) -> V2<f64> {
    let l = (v.x * v.x + -v.y * -v.y).sqrt();
    let k = if l == 0.0 { 0.0 } else { 1.0 / l };
    V2::new(-v.y * k, v.x * k)
}

/// Whether `v` is no longer than `tol`.
fn zero_length(v: V2<f64>, tol: f64) -> bool {
    v.y * v.y + v.x * v.x <= tol * tol
}

/// The signed point-line distance piece for `mode`: equal (0), at most (1) or at least
/// (2) `value`.
fn signed_piece(
    geom: BodyPair,
    point: Local,
    line1: Local,
    line2: Local,
    value: f64,
    mode: u8,
) -> Constraint2D {
    match mode {
        1 | 2 => Constraint2D::SignedPointLineLimit {
            geom,
            point,
            line1,
            line2,
            value,
            at_most: mode == 1,
        },
        _ => Constraint2D::SignedPointLineDistance {
            geom,
            point,
            line1,
            line2,
            value,
        },
    }
}

/// Whether a piece of that kind is a compound itself, prepared (built, re-projected) on
/// its own after its parent.
fn nests(c: &Constraint2D) -> bool {
    matches!(
        c,
        Constraint2D::PointPointDistance { .. }
            | Constraint2D::PointLineDistance { .. }
            | Constraint2D::LineLineDistance { .. }
            | Constraint2D::SignedLineLineDistance { .. }
            | Constraint2D::PointOnCircle { .. }
            | Constraint2D::PointOnEllipse { .. }
            | Constraint2D::MirroredPoints { .. }
            | Constraint2D::SymmetricCircles { .. }
            | Constraint2D::SymmetricLines { .. }
            | Constraint2D::SymmetricDirections { .. }
            | Constraint2D::TangentCircles { .. }
            | Constraint2D::TangentLineCircle { .. }
            | Constraint2D::OffsetCircles { .. }
            | Constraint2D::OffsetCirclesVar { .. }
    )
}

fn parallel(u: V2<f64>, v: V2<f64>, tol: f64) -> bool {
    let (u, mut v) = (u.unit(), v.unit());
    if u.dot(v) < 0.0 {
        v = v.scale(-1.0);
    }
    u.minus(v).len() <= tol
}

/// The intersection of line `(p, d)` with line `(q, e)` (unit directions): none for
/// parallel lines, a near-singular system (below `1e-9`) or a point off the second line
/// by the linear tolerance.
fn intersect(l: (V2<f64>, V2<f64>), k: (V2<f64>, V2<f64>), lin: f64, ang: f64) -> Option<V2<f64>> {
    let ((p, d), (q, e)) = (l, k);
    if parallel(d, e, ang) {
        return None;
    }
    let c = d.dot(e);
    let den = c * c - 1.0;
    if den.abs() < 1e-9 {
        return None;
    }
    let w = q.minus(p);
    let t = (c * w.dot(e) - w.dot(d)) / den;
    let x = p.plus(d.scale(t));
    (e.cross(x.minus(q)).abs() <= lin).then_some(x)
}

/// Where a circle tangency with gap `v` puts the centres, about the midpoint `M` of the
/// tangent points: each centre along the centre line `u` on its own side of `M`, at its
/// radius less half the gap (the gap's sign flipped for the larger circle of a pair whose
/// centres lie on one side of `M`).
fn gap_centres(c1: V2<f64>, r1: f64, c2: V2<f64>, r2: f64, v: f64, lin: f64) -> (V2<f64>, V2<f64>) {
    let (t1, t2) = tangent_points(c1, r1, c2, r2, lin);
    let m = t1.plus(t2).scale(0.5);
    let d = c2.minus(c1);
    let u = if d.len() >= 1e-9 {
        d.unit()
    } else {
        V2::new(1.0, 0.0)
    };
    let s1 = c1.minus(m).unit().dot(u);
    let s2 = c2.minus(m).unit().dot(u);
    let same_side = s1 * s2 > 0.0;
    let d1 = if s1 >= 0.0 { u } else { u.scale(-1.0) };
    let d2 = if s2 >= 0.0 { u } else { u.scale(-1.0) };
    let va = if same_side && r2 < r1 { -v } else { v };
    let vb = if same_side && r1 < r2 { -v } else { v };
    (
        m.plus(d1.scale(r1)).minus(d1.scale(va * 0.5)),
        m.plus(d2.scale(r2)).minus(d2.scale(vb * 0.5)),
    )
}

fn tangent_points(c1: V2<f64>, r1: f64, c2: V2<f64>, r2: f64, lin: f64) -> (V2<f64>, V2<f64>) {
    let d = c2.minus(c1);
    let u = if d.len() <= 1e-9 {
        V2::new(1.0, 0.0)
    } else {
        d.unit()
    };
    let (a1, a2) = (c1.minus(u.scale(r1)), c1.plus(u.scale(r1)));
    let (b1, b2) = (c2.minus(u.scale(r2)), c2.plus(u.scale(r2)));
    let dist = |p: V2<f64>, q: V2<f64>| q.minus(p).len();
    let (d11, d12, d21, d22) = (dist(a1, b1), dist(a1, b2), dist(a2, b1), dist(a2, b2));
    let first = if d12 <= d11 { d12 } else { d11 };
    let second = if d22 <= d21 { d22 } else { d21 };
    let m = if second <= first { second } else { first };
    if (m - d11).abs() < lin {
        (a1, b1)
    } else if (m - d12).abs() < lin {
        (a1, b2)
    } else if (m - d21).abs() < lin {
        (a2, b1)
    } else {
        (a2, b2)
    }
}

/// Whether the line through `o2` along `d2` is collinear with the line through `o1` along
/// `d1`: the unit directions (the second flipped onto the first's side) differ by at most
/// `ang`, and `o1` is within `lin` of the second line.
fn collinear(o1: V2<f64>, d1: V2<f64>, o2: V2<f64>, d2: V2<f64>, lin: f64, ang: f64) -> bool {
    let unit = |v: V2<f64>| {
        let l = v.len();
        if l == 0.0 { v } else { v.scale(1.0 / l) }
    };
    let (u1, mut u2) = (unit(d1), unit(d2));
    if u1.dot(u2) < 0.0 {
        u2 = u2.scale(-1.0);
    }
    if u1.minus(u2).len() > ang {
        return false;
    }
    let e = o1.minus(o2);
    if e.dot(e) <= lin * lin {
        return true;
    }
    let foot = o2.plus(u2.scale(e.dot(u2)));
    let f = foot.minus(o1);
    f.dot(f) <= lin * lin
}

#[cfg(test)]
mod tests {
    use super::*;

    fn lines(value: f64) -> Constraint2D {
        Constraint2D::LineLineDistance {
            geom: pair(0, 1),
            a1: Local::pt(0.0, 0.0),
            a2: Local::pt(1.0, 0.0),
            b1: Local::pt(0.0, 0.0),
            b2: Local::pt(1.0, 0.0),
            value,
        }
    }

    fn system() -> ConstraintSystem {
        let mut s = ConstraintSystem::new();
        let mut g = RigidBody::new(0, 0.0, 0.0, 0.0);
        g.set_grounded(true);
        s.add_body(g);
        s.add_body(RigidBody::new(1, 0.5, 2.0, 0.1));
        s.add_body(RigidBody::new(2, 3.0, 0.0, 0.0));
        s
    }

    fn kinds(s: &ConstraintSystem, id: usize) -> Vec<&'static str> {
        s.prepared[&id]
            .pieces
            .iter()
            .map(|(_, p)| p.kind_name())
            .collect()
    }

    #[test]
    fn a_line_line_distance_is_a_parallel_and_a_point_line_stick() {
        let mut s = system();
        let h = s.add_constraint(lines(3.0)).unwrap();
        s.prepare();
        assert_eq!(
            kinds(&s, h.id),
            ["Angle", "CoincidentPoints", "Angle", "PointOnLine"]
        );
        assert!(matches!(
            s.prepared[&h.id].shape,
            Shape::LineStick {
                at: 1,
                line_body: 1,
                ..
            }
        ));
    }

    #[test]
    fn a_zero_line_line_distance_is_collinear() {
        let mut s = system();
        let h = s.add_constraint(lines(0.0)).unwrap();
        s.prepare();
        assert_eq!(kinds(&s, h.id), ["Angle", "PointOnLine"]);
    }

    #[test]
    fn zero_distances_joining_both_lines_leave_only_the_parallel() {
        let mut s = system();
        // The point of body 2 lies on line a (body 0) and on line b (body 1) by zero
        // point-line distances; the line-line distance created at zero then only keeps
        // the lines parallel.
        for lb in [0, 1] {
            s.add_constraint(Constraint2D::PointLineDistance {
                geom: pair(2, lb),
                point: Local::pt(0.0, 0.0),
                point_body: 2,
                line1: Local::pt(0.0, 0.0),
                line1_body: lb,
                line2: Local::pt(1.0, 0.0),
                line2_body: lb,
                value: 0.0,
            })
            .unwrap();
        }
        s.bodies[1] = RigidBody::new(1, 0.0, 0.0, 0.0);
        let h = s.add_constraint(lines(0.0)).unwrap();
        s.prepare();
        assert_eq!(kinds(&s, h.id), ["Angle"]);
    }

    #[test]
    fn swapping_the_variable_circle_rebuilds_the_offset_contact() {
        let mut s = ConstraintSystem::new();
        for (i, r) in [2., 1.].into_iter().enumerate() {
            let mut b = crate::rigid::RigidBody::new(i, if i == 0 { 0. } else { 5. }, 0., 0.);
            b.set_grounded(true);
            s.add_body(b);
            s.set_radius(i, r).unwrap();
        }
        s.set_radius_variable(1, true).unwrap();
        s.add_constraint(Constraint2D::TangentCircles {
            geom: pair(0, 1),
            internal: false,
            gap: 0.5,
        })
        .unwrap();
        s.solve().unwrap();
        assert!((s.radius(1).unwrap() - 3.5).abs() < 1e-8);
        s.set_radius_variable(1, false).unwrap();
        s.set_radius_variable(0, true).unwrap();
        s.set_radius(1, 2.).unwrap();
        s.solve().unwrap();
        assert!((s.radius(0).unwrap() - 3.5).abs() < 1e-8);
        assert!(s.all_constraints_met());
    }

    #[test]
    fn one_variable_circle_follows_the_contact_and_fixed_radius_edits() {
        for (internal, initial, fixed, distance, expected) in [
            (false, 1., 2., 5., 3.),
            (true, 1., 5., 3., 2.),
            (true, 4., 2., 3., 5.),
        ] {
            for variable in [0, 1] {
                let mut s = ConstraintSystem::new();
                for i in [0, 1] {
                    let mut b =
                        crate::rigid::RigidBody::new(i, if i == 0 { 0. } else { distance }, 0., 0.);
                    b.set_grounded(true);
                    s.add_body(b);
                    s.set_radius(i, if i == variable { initial } else { fixed })
                        .unwrap();
                }
                s.set_radius_variable(variable, true).unwrap();
                s.add_constraint(Constraint2D::TangentCircles {
                    geom: pair(0, 1),
                    internal,
                    gap: 0.,
                })
                .unwrap();
                s.solve().unwrap();
                assert!((s.radius(variable).unwrap() - expected).abs() < 1e-8);
                s.set_radius(1 - variable, fixed + 0.25).unwrap();
                s.solve().unwrap();
                let revised = expected + if internal { 0.25 } else { -0.25 };
                assert!((s.radius(variable).unwrap() - revised).abs() < 1e-8);
                assert!(s.all_constraints_met());
            }
        }
    }

    #[test]
    fn both_variable_circles_prioritize_the_three_normal_projections() {
        let mut s = system();
        for b in [1, 2] {
            s.set_radius(b, 1.).unwrap();
            s.set_radius_variable(b, true).unwrap();
        }
        let h = s
            .add_constraint(Constraint2D::TangentCircles {
                geom: pair(1, 2),
                internal: false,
                gap: 0.,
            })
            .unwrap();
        s.prepare();
        let p = &s.prepared[&h.id];
        assert_eq!(p.flagged.len(), 3);
        for (seq, c) in &p.pieces {
            assert_eq!(
                p.flagged.contains(seq),
                matches!(c, Constraint2D::PointOnLine { .. })
            );
            if p.flagged.contains(seq) {
                assert_eq!(s.piece_precs[seq], 5);
            }
        }
    }

    #[test]
    fn a_fixed_radius_circle_tangency_is_a_centre_distance() {
        let mut s = system();
        s.set_radius(1, 1.0).unwrap();
        s.set_radius(2, 2.0).unwrap();
        let tangent = |internal| Constraint2D::TangentCircles {
            geom: BodyPair {
                body_a: Some(1),
                body_b: Some(2),
            },
            internal,
            gap: 0.0,
        };
        let ext = s.add_constraint(tangent(false)).unwrap();
        let int = s.add_constraint(tangent(true)).unwrap();
        s.prepare();
        // External: a stick of r1 + r2 between the centres.
        assert_eq!(kinds(&s, ext.id), ["CoincidentPoints", "CoincidentPoints"]);
        assert!(matches!(s.prepared[&ext.id].shape, Shape::Stick { value } if value == 3.0));
        assert!(matches!(s.prepared[&int.id].shape, Shape::Stick { value } if value == 1.0));
        // Switching to a variable radius replaces the distance helper.
        s.set_radius(2, 1.0).unwrap();
        s.set_radius_variable(1, true).unwrap();
        s.prepare();
        assert_eq!(
            kinds(&s, ext.id),
            ["CoincidentPoints", "PointOnLine", "SignedPointLineRadius"]
        );
        assert!(matches!(
            s.prepared[&ext.id].shape,
            Shape::CircleContact { fixed: 2, .. }
        ));
        s.set_radius_variable(1, false).unwrap();
        s.prepare();
        assert_eq!(kinds(&s, int.id), ["CoincidentPoints"]);
    }
}
