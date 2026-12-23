//! The analytic placement stage of a solve: before the numeric solve, a free point whose
//! position the fixed geometry around it fixes is put there in closed form.
//!
//! The case handled: a body that can only translate (no rotation freedom), carrying
//! exactly two active constraints, both to bodies that do not move in this solve:
//! - a point-point distance `r` above the linear tolerance to a fixed point `C`, which
//!   holds the point on the circle of radius `r` about `C`, and
//! - a point-line distance to a fixed line (`l1 → l2`): an unsigned distance `v` holds the
//!   point on the parallel at `|v|` on the side the point is on now (the left side when it
//!   is on the line), a signed one on the parallel at `v` along the left normal, a zero
//!   distance on the line itself. The parallel runs in the line's direction.
//!
//! The circle and the line are intersected: `F` is the foot of `C` on the line and `d` its
//! distance from `C`. Beyond `r` plus the linear tolerance there is no placement. With
//! `m = min(d, r)`, when `r − m` is at least `1e-9` the two roots are `F ± h·u`
//! (`h = √((r − m)(r + m))`, `u` the line's unit direction), `F + h·u` first; otherwise the
//! single root is the midpoint of `F` and `C + r·n` (`n` the unit vector from `C` to `F`,
//! the X axis when `F` is `C`). Of two roots the second is taken only when the rotation
//! about `C` that brings the point there, measured as the unsigned angle from `P − C`, is
//! strictly smaller than the rotation to the first; when any of the three vectors is
//! shorter than the linear tolerance the first root is taken.

use super::ConstraintSystem;
use crate::constraints::Constraint2D;
use crate::geom::V2;

/// The line a point is held on: a point of it and its unit direction.
struct Track {
    on: V2<f64>,
    dir: V2<f64>,
}

impl ConstraintSystem {
    /// Places every free translation-only point the fixed geometry determines (see the
    /// module notes). `movable` limits the bodies that may move, as in the numeric solve.
    /// Returns whether a point moved.
    pub(super) fn analytic_placement(&mut self, movable: Option<&[usize]>) -> bool {
        let mut moved = false;
        for b in 0..self.bodies.len() {
            if !self.moves(b, movable) {
                continue;
            }
            let state = self.bodies[b].state();
            if state.rotation_dof != 0 || state.translation_dof != 2 {
                continue;
            }
            if let Some(target) = self.placement_of(b, movable) {
                let now = self.point_of_body(b);
                let (dx, dy) = (target.x - now.x, target.y - now.y);
                if dx != 0.0 || dy != 0.0 {
                    self.bodies[b].x += dx;
                    self.bodies[b].y += dy;
                    moved = true;
                }
            }
        }
        moved
    }

    /// Whether body `b` may move in a solve limited to `movable`.
    fn moves(&self, b: usize, movable: Option<&[usize]>) -> bool {
        let body = &self.bodies[b];
        !body.grounded && !body.externally_driven && movable.is_none_or(|m| m.contains(&b))
    }

    /// The origin of body `b`'s frame.
    fn point_of_body(&self, b: usize) -> V2<f64> {
        V2::new(self.bodies[b].x, self.bodies[b].y)
    }

    /// The placement of point body `b`, when its constraints are the handled pair.
    fn placement_of(&self, b: usize, movable: Option<&[usize]>) -> Option<V2<f64>> {
        let lin = self.tol.linear_tolerance();
        let on_b: Vec<&Constraint2D> = self
            .active_iter(&[])
            .map(|(_, c)| c)
            .filter(|c| c.bodies().contains(&b))
            .collect();
        if on_b.len() != 2 {
            return None;
        }
        let fixed = |o: usize| o != b && !self.moves(o, movable);
        let mut circle: Option<(V2<f64>, f64, V2<f64>)> = None;
        let mut track: Option<Track> = None;
        for c in on_b {
            match c {
                Constraint2D::PointPointDistance {
                    geom,
                    local1,
                    local2,
                    value,
                    signed: false,
                    ..
                } if value.abs() > lin => {
                    let (own, other, ol) = match (geom.body_a, geom.body_b) {
                        (Some(a), Some(o)) if a == b => (*local1, o, *local2),
                        (Some(o), Some(a)) if a == b => (*local2, o, *local1),
                        _ => return None,
                    };
                    if !fixed(other) || circle.is_some() {
                        return None;
                    }
                    let centre = self.world_point(other, ol);
                    circle = Some((centre, value.abs(), self.world_point(b, own)));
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
                } if *point_body == b && line1_body == line2_body => {
                    if !fixed(*line1_body) || track.is_some() {
                        return None;
                    }
                    let p = self.world_point(b, *point);
                    let l1 = self.world_point(*line1_body, *line1);
                    let l2 = self.world_point(*line1_body, *line2);
                    let dir = unit(l2.minus(l1))?;
                    let side = if cross(dir, p.minus(l1)) < 0.0 {
                        -1.0
                    } else {
                        1.0
                    };
                    let offset = side * value.abs();
                    track = Some(Track {
                        on: l1.plus(left(dir).scale(offset)),
                        dir,
                    });
                }
                Constraint2D::SignedPointLineDistance {
                    geom, line1, line2, ..
                }
                | Constraint2D::PointOnLine {
                    geom, line1, line2, ..
                } => {
                    let value = match c {
                        Constraint2D::SignedPointLineDistance { value, .. } => *value,
                        _ => 0.0,
                    };
                    let (Some(a), Some(lb)) = (geom.body_a, geom.body_b) else {
                        return None;
                    };
                    if a != b || !fixed(lb) || track.is_some() {
                        return None;
                    }
                    let l1 = self.world_point(lb, *line1);
                    let l2 = self.world_point(lb, *line2);
                    let dir = unit(l2.minus(l1))?;
                    track = Some(Track {
                        on: l1.plus(left(dir).scale(value)),
                        dir,
                    });
                }
                _ => return None,
            }
        }
        let ((centre, r, p), track) = (circle?, track?);
        let roots = circle_line(centre, r, &track, lin)?;
        let chosen = match roots {
            Roots::One(q) => q,
            Roots::Two(q1, q2) => {
                let v0 = p.minus(centre);
                let (v1, v2) = (q1.minus(centre), q2.minus(centre));
                if [v0, v1, v2].iter().any(|v| v.len() < lin) {
                    q1
                } else if angle_between(v0, v2) < angle_between(v0, v1) {
                    q2
                } else {
                    q1
                }
            }
        };
        // The constrained point may sit off the body origin: move the body by the point's
        // displacement.
        let own = circle.map(|(_, _, p)| p)?;
        let origin = self.point_of_body(b);
        Some(origin.plus(chosen.minus(own)))
    }
}

/// The intersection of a circle with a line.
enum Roots {
    One(V2<f64>),
    Two(V2<f64>, V2<f64>),
}

/// Circle `centre`, `r` against `track` (see the module notes); `None` when they miss.
fn circle_line(centre: V2<f64>, r: f64, track: &Track, lin: f64) -> Option<Roots> {
    let foot = track
        .on
        .plus(track.dir.scale(centre.minus(track.on).dot(track.dir)));
    let d = foot.minus(centre).len();
    if d > r + lin {
        return None;
    }
    let m = d.min(r);
    if (m - r).abs() >= 1e-9 {
        let h = ((r - m) * (r + m)).sqrt();
        return Some(Roots::Two(
            foot.plus(track.dir.scale(h)),
            foot.minus(track.dir.scale(h)),
        ));
    }
    let n = if foot == centre {
        V2::new(1.0, 0.0)
    } else {
        unit(foot.minus(centre)).unwrap_or(V2::new(0.0, 0.0))
    };
    let on_circle = centre.plus(n.scale(r));
    Some(Roots::One(on_circle.plus(foot).scale(0.5)))
}

fn unit(v: V2<f64>) -> Option<V2<f64>> {
    let l = v.len();
    (l != 0.0).then(|| v.scale(1.0 / l))
}

fn left(v: V2<f64>) -> V2<f64> {
    V2::new(-v.y, v.x)
}

fn cross(a: V2<f64>, b: V2<f64>) -> f64 {
    a.x * b.y - a.y * b.x
}

/// The unsigned angle between two vectors, `acos` of the clamped cosine.
fn angle_between(a: V2<f64>, b: V2<f64>) -> f64 {
    let c = a.dot(b) / (a.len() * b.len());
    c.clamp(-1.0, 1.0).acos()
}
