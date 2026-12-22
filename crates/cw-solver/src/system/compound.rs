//! Compound constraints: the constraints the solver replaces by pieces on internal helper
//! bodies.
//!
//! At the start of every solve call a preparation pass visits every constraint. A
//! constraint is (re)built when its value moved by at least the linear tolerance since the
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

use super::{ConstraintSystem, Snapshot};
use crate::constraints::{BodyPair, Constraint2D, Ctx, Local};
use crate::geom::V2;
use crate::rigid::RigidBody;

/// Body indices at or above this value in a stored piece name the owner's helper bodies
/// (`HELPER_BASE + ordinal`).
pub(super) const HELPER_BASE: usize = usize::MAX / 2;

/// The cached value of a constraint that was never built.
pub(super) const UNBUILT: f64 = 999_999_999.0;

/// An internal helper body and the constraint that owns it.
#[derive(Clone, Debug)]
pub(super) struct Helper {
    pub owner: usize,
    pub body: RigidBody,
}

/// What the preparation pass knows of one constraint.
#[derive(Clone, Debug, PartialEq)]
pub(super) struct Prepared {
    /// The value at the last build.
    pub value: f64,
    /// The sense at the last build.
    pub sense: bool,
    /// The pieces with their attach order; empty for a constraint solved as itself.
    pub pieces: Vec<(u64, Constraint2D)>,
    pub shape: Shape,
}

/// Which piece layout a build made (the re-projection reads it).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) enum Shape {
    /// No pieces: the constraint is solved as itself.
    Direct,
    /// One piece that is never re-snapped.
    Single,
    /// Point-point stick: `[A ~ stick, stick end ~ B]`.
    Stick { value: f64 },
    /// Signed point-point stick: `[A ~ stick, stick end ~ B, lower limit, upper limit]`.
    SignedStick { value: f64 },
    /// Point-line stick: `[P ~ stick, stick line parallel, stick origin on the line]`.
    LineStick { value: f64 },
}

/// The inverse of a pose `(p0, p1, tx, ty)` applied to a world point.
fn to_local(pose: [f64; 4], w: V2<f64>) -> Local {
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
    fn world_point(&self, body: usize, l: Local) -> V2<f64> {
        self.state().ctx().pose(body).point(l)
    }

    /// The pose unknowns of a body or helper (by global index).
    fn pose_of(&self, body: usize) -> [f64; 4] {
        self.state().poses[body]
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

    /// Appends a helper body for `owner` at the identity pose; returns its ordinal.
    fn new_helper(&mut self, owner: usize, grounded: bool) -> usize {
        let ordinal = self.helpers.iter().filter(|h| h.owner == owner).count();
        let mut body = RigidBody::new(usize::MAX, 0.0, 0.0, 0.0);
        body.set_grounded(grounded);
        self.helpers.push(Helper { owner, body });
        ordinal
    }

    /// The next attach order.
    fn next_seq(&mut self) -> u64 {
        self.next_seq += 1;
        self.next_seq
    }

    /// Drops every helper body and the pieces of constraint `id`.
    pub(super) fn drop_compound(&mut self, id: usize) {
        self.helpers.retain(|h| h.owner != id);
        self.prepared.remove(&id);
    }

    /// The preparation pass at the start of a solve call: build what changed, then
    /// re-project every constraint.
    pub(super) fn prepare(&mut self) {
        let lin = self.tol.linear_tolerance();
        let items: Vec<(usize, Constraint2D, bool)> = self
            .constraints
            .iter()
            .map(|(h, c)| (h.id, c.clone(), h.sense))
            .collect();
        for (id, c, sense) in items {
            let value = c.value().unwrap_or(0.0);
            // A constraint never built compares against the sentinel value.
            let rebuild = match self.prepared.get(&id) {
                None => (UNBUILT - value).abs() >= lin,
                Some(p) => (p.value - value).abs() >= lin || p.sense != sense,
            };
            if rebuild {
                self.helpers.retain(|h| h.owner != id);
                let (shape, pieces) = self.build(id, &c);
                self.prepared.insert(
                    id,
                    Prepared {
                        value,
                        sense,
                        pieces,
                        shape,
                    },
                );
            }
            self.reproject(id, &c);
        }
    }

    /// Builds the pieces of constraint `id`.
    fn build(&mut self, id: usize, c: &Constraint2D) -> (Shape, Vec<(u64, Constraint2D)>) {
        let lin = self.tol.linear_tolerance();
        let ang = self.tol.angular_tolerance();
        let helper = |k: usize| HELPER_BASE + k;
        match c {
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
                    let end = pa.plus(u.scale(v));
                    let w = lp(ab);
                    let limit = |upper: bool| Constraint2D::AngleLimit {
                        geom: pair(s1, s2),
                        v1: w,
                        v2: w,
                        upper,
                        lower_bound: 10.0 * ang - std::f64::consts::PI,
                        upper_bound: std::f64::consts::PI - 10.0 * ang,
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
                let s = helper(self.new_helper(id, false));
                let end = pa.plus(dir.scale(v));
                let pieces = vec![
                    (self.next_seq(), coincidence(a, *local1, s, lp(pa))),
                    (self.next_seq(), coincidence(s, lp(end), b, *local2)),
                ];
                (Shape::Stick { value: v }, pieces)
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
                let p = self.world_point(*point_body, *point);
                let o = self.world_point(lb, *line1);
                let d = self.world_point(lb, *line2).minus(o);
                let foot = o.plus(d.scale(p.minus(o).dot(d) / d.dot(d)));
                let fp = foot.minus(p);
                let u = if fp.len() == 0.0 {
                    V2::new(-d.y, d.x).scale(1.0 / d.len())
                } else {
                    fp.unit()
                };
                let q = p.plus(u.scale(v));
                let s = helper(self.new_helper(id, false));
                let pieces = vec![
                    (self.next_seq(), coincidence(*point_body, *point, s, lp(p))),
                    (
                        self.next_seq(),
                        Constraint2D::Parallel {
                            geom: pair(s, lb),
                            dir1: lp(d.unit()),
                            dir2: Local::dir(line2.x - line1.x, line2.y - line1.y),
                        },
                    ),
                    (
                        self.next_seq(),
                        Constraint2D::PointOnLine {
                            geom: pair(s, lb),
                            point: lp(q),
                            line1: *line1,
                            line2: *line2,
                        },
                    ),
                ];
                (Shape::LineStick { value: v }, pieces)
            }
            _ => (Shape::Direct, Vec::new()),
        }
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
                    && let Some((_, Constraint2D::AngleLimit { v1, v2, .. })) =
                        prep.pieces.get_mut(2)
                {
                    // Only the lower limit's vectors follow the geometry.
                    *v1 = dir_to_local(stick, ab);
                    *v2 = dir_to_local(s2, ab);
                }
            }
            (Shape::LineStick { value }, Constraint2D::PointLineDistance { line1_body, .. }) => {
                let Some(s) = self.helper_index(id, 0) else {
                    return;
                };
                let lb = *line1_body;
                let stick = self.pose_of(s);
                let (ps_local, q_local, d_local) =
                    match (prep.pieces.first(), prep.pieces.get(1), prep.pieces.get(2)) {
                        (
                            Some((_, Constraint2D::CoincidentPoints { local2, .. })),
                            Some((_, Constraint2D::Parallel { dir1, .. })),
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
                    let b = &self.bodies[lb];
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
                        prep.pieces.get_mut(2)
                    {
                        *point = to_local(stick, origin);
                    }
                } else {
                    // The stick point moves: Ps = F + v·unit(Ps − F).
                    let pf = ps.minus(foot);
                    let u = if pf.len() == 0.0 { left } else { pf.unit() };
                    let np = foot.plus(u.scale(value));
                    if let Some((_, Constraint2D::CoincidentPoints { local2, .. })) =
                        prep.pieces.get_mut(0)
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
            match self.prepared.get(&id) {
                Some(p) if !p.pieces.is_empty() => {
                    for (seq, piece) in &p.pieces {
                        let mut piece = piece.clone();
                        let ok = std::cell::Cell::new(true);
                        piece.map_bodies(|b| {
                            if b >= HELPER_BASE {
                                self.helper_index(id, b - HELPER_BASE).unwrap_or_else(|| {
                                    ok.set(false);
                                    0
                                })
                            } else {
                                b
                            }
                        });
                        if ok.get() {
                            out.push((*seq, piece));
                        }
                    }
                }
                _ => out.push((self.seq_of(id), c.clone())),
            }
        }
        out
    }

    /// The attach order of a user constraint.
    pub(super) fn seq_of(&self, id: usize) -> u64 {
        self.seqs.get(&id).copied().unwrap_or(u64::MAX)
    }

    /// Whether the constraint behind handle `id` is met: every piece of a compound, or the
    /// constraint itself.
    pub(super) fn handle_met(&self, id: usize, c: &Constraint2D) -> bool {
        self.expand([(id, c)])
            .iter()
            .all(|(_, p)| self.constraint_met(p))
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
