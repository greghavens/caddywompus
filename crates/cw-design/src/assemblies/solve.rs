//! The assembly solve: rigid placements that satisfy joints and assembly constraints.
//!
//! The unknowns are rigid clusters of occurrence slots (an occurrence alone, or the
//! members of a rigid group moving as one). A cluster that holds a grounded slot is fixed.
//! Every relation contributes residual rows computed from the current placements of the
//! slots; the solve drives all rows to zero with a damped Gauss–Newton
//! (Levenberg–Marquardt) iteration whose steps have the least weighted motion: each
//! cluster's six motion parameters (a rotation vector about the cluster's pivot and a
//! translation) are weighted by the cluster's weight, so a heavy cluster moves only when
//! nothing lighter can satisfy the relations.
//!
//! The Jacobian is formed by forward differences, as the sketch and assembly solver layer
//! of the workspace does.

use crate::properties::solid::{add, cross, dot, norm, scale, sub};
use crate::types::{IDENTITY, Transform};

/// A residual row below this magnitude counts as satisfied (cm, or radians times the
/// unit length).
pub const RESIDUAL_TOLERANCE: f64 = 1e-9;

/// The finite-difference step of the Jacobian.
const STEP: f64 = 1e-7;

/// The iteration limit.
const MAX_ITERATIONS: usize = 200;

/// Writes a relation's residual rows from the placements of all slots.
pub type ResidualFn = Box<dyn Fn(&[Transform], &mut [f64])>;

/// One relation: residual rows computed from the slot placements.
pub struct Relation {
    /// The slots whose placements the rows read.
    pub slots: Vec<usize>,
    /// The number of rows.
    pub rows: usize,
    /// Writes the rows.
    pub residual: ResidualFn,
}

impl std::fmt::Debug for Relation {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Relation")
            .field("slots", &self.slots)
            .field("rows", &self.rows)
            .finish_non_exhaustive()
    }
}

/// How a solve ended (the assembly state of §11.1: 0 failure, 1 inconsistent, else
/// solved).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SolveState {
    /// The solve broke down (a non-finite value); nothing is updated.
    Failed = 0,
    /// The relations cannot all be met; the placements are the closest found.
    Inconsistent = 1,
    /// Every relation is met.
    Solved = 2,
}

/// A rigid cluster of slots.
#[derive(Clone, Debug)]
struct Cluster {
    members: Vec<usize>,
    fixed: bool,
    weight: f64,
    pivot: [f64; 3],
}

/// The system of one assembly solve.
#[derive(Debug, Default)]
pub struct System {
    start: Vec<Transform>,
    cluster_of: Vec<usize>,
    clusters: Vec<Cluster>,
    relations: Vec<Relation>,
}

/// The rotation matrix (row-major 3×3) of a rotation vector.
#[must_use]
pub fn rotation_matrix(w: [f64; 3]) -> [[f64; 3]; 3] {
    let angle = norm(w);
    if angle < 1e-300 {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let k = scale(w, 1.0 / angle);
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    [
        [c + k[0] * k[0] * t, k[0] * k[1] * t - k[2] * s, k[0] * k[2] * t + k[1] * s],
        [k[1] * k[0] * t + k[2] * s, c + k[1] * k[1] * t, k[1] * k[2] * t - k[0] * s],
        [k[2] * k[0] * t - k[1] * s, k[2] * k[1] * t + k[0] * s, c + k[2] * k[2] * t],
    ]
}

/// The placement that rotates by `w` about `pivot` and then translates by `t`.
#[must_use]
pub fn motion(w: [f64; 3], t: [f64; 3], pivot: [f64; 3]) -> Transform {
    let r = rotation_matrix(w);
    let rp = [dot(r[0], pivot), dot(r[1], pivot), dot(r[2], pivot)];
    let shift = add(sub(pivot, rp), t);
    [
        r[0][0], r[0][1], r[0][2], shift[0], //
        r[1][0], r[1][1], r[1][2], shift[1], //
        r[2][0], r[2][1], r[2][2], shift[2], //
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// The orientation and position mismatch of two frames given as placements: the
/// difference of the origins and of each axis (12 rows).
pub fn frame_mismatch(a: &Transform, b: &Transform, out: &mut [f64]) {
    for (row, (i, j)) in [(0, 3), (4, 7), (8, 11)].iter().enumerate() {
        out[row] = a[*j] - b[*j];
        // Columns 0..3 of each row are the axis components.
        for col in 0..3 {
            out[3 + col * 3 + row] = a[i + col] - b[i + col];
        }
    }
}

/// Solves `m · x = b` for a dense square system by elimination with partial pivoting.
fn solve_dense(mut m: Vec<Vec<f64>>, mut b: Vec<f64>) -> Option<Vec<f64>> {
    let n = b.len();
    for col in 0..n {
        let pivot = (col..n).max_by(|x, y| m[*x][col].abs().total_cmp(&m[*y][col].abs()))?;
        if m[pivot][col].abs() < 1e-300 || !m[pivot][col].is_finite() {
            return None;
        }
        m.swap(col, pivot);
        b.swap(col, pivot);
        for row in col + 1..n {
            let f = m[row][col] / m[col][col];
            if f != 0.0 {
                for k in col..n {
                    m[row][k] -= f * m[col][k];
                }
                b[row] -= f * b[col];
            }
        }
    }
    let mut x = vec![0.0; n];
    for row in (0..n).rev() {
        let s: f64 = (row + 1..n).map(|k| m[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / m[row][row];
    }
    x.iter().all(|v| v.is_finite()).then_some(x)
}

impl System {
    /// A system over slots with their current placements; every slot starts as its own
    /// cluster of weight 1.
    #[must_use]
    pub fn new(placements: Vec<Transform>) -> Self {
        let clusters = placements
            .iter()
            .enumerate()
            .map(|(i, p)| Cluster {
                members: vec![i],
                fixed: false,
                weight: 1.0,
                pivot: [p[3], p[7], p[11]],
            })
            .collect();
        Self {
            cluster_of: (0..placements.len()).collect(),
            start: placements,
            clusters,
            relations: Vec::new(),
        }
    }

    /// Joins the clusters of two slots so they move as one rigid body.
    pub fn join(&mut self, a: usize, b: usize) {
        let (ca, cb) = (self.cluster_of[a], self.cluster_of[b]);
        if ca == cb {
            return;
        }
        let moved = std::mem::take(&mut self.clusters[cb].members);
        for m in &moved {
            self.cluster_of[*m] = ca;
        }
        let fixed = self.clusters[cb].fixed;
        let weight = self.clusters[cb].weight;
        let c = &mut self.clusters[ca];
        c.members.extend(moved);
        c.fixed |= fixed;
        c.weight = c.weight.max(weight);
    }

    /// Holds a slot (and its cluster) in place.
    pub fn fix(&mut self, slot: usize) {
        let c = self.cluster_of[slot];
        self.clusters[c].fixed = true;
    }

    /// Whether a slot's cluster is held.
    #[must_use]
    pub fn is_fixed(&self, slot: usize) -> bool {
        self.clusters[self.cluster_of[slot]].fixed
    }

    /// Sets the motion weight of a slot's cluster (higher moves less).
    pub fn set_weight(&mut self, slot: usize, weight: f64) {
        let c = self.cluster_of[slot];
        self.clusters[c].weight = weight;
    }

    /// Whether two slots move as one body.
    #[must_use]
    pub fn same_cluster(&self, a: usize, b: usize) -> bool {
        self.cluster_of[a] == self.cluster_of[b]
    }

    /// Adds a relation.
    pub fn add(&mut self, relation: Relation) {
        self.relations.push(relation);
    }

    /// The free clusters in a fixed order and their parameter offsets.
    fn free(&self) -> Vec<usize> {
        self.clusters
            .iter()
            .enumerate()
            .filter(|(_, c)| !c.fixed && !c.members.is_empty())
            .map(|(i, _)| i)
            .collect()
    }

    /// The placements of all slots for the parameters `x` of the free clusters.
    fn placements(&self, free: &[usize], x: &[f64]) -> Vec<Transform> {
        let mut deltas = vec![IDENTITY; self.clusters.len()];
        for (k, c) in free.iter().enumerate() {
            let p = &x[6 * k..6 * k + 6];
            deltas[*c] = motion([p[0], p[1], p[2]], [p[3], p[4], p[5]], self.clusters[*c].pivot);
        }
        self.start
            .iter()
            .enumerate()
            .map(|(i, s)| crate::matrix::multiply(&deltas[self.cluster_of[i]], s))
            .collect()
    }

    fn residual(&self, placements: &[Transform]) -> Vec<f64> {
        let rows: usize = self.relations.iter().map(|r| r.rows).sum();
        let mut out = vec![0.0; rows];
        let mut at = 0;
        for r in &self.relations {
            (r.residual)(placements, &mut out[at..at + r.rows]);
            at += r.rows;
        }
        out
    }

    /// Solves the system. Returns the state and the placements of every slot (the
    /// starting placements when the solve failed).
    #[must_use]
    pub fn solve(&self) -> (SolveState, Vec<Transform>) {
        let free = self.free();
        let n = 6 * free.len();
        let mut x = vec![0.0; n];
        let mut placements = self.placements(&free, &x);
        let mut r = self.residual(&placements);
        if r.iter().any(|v| !v.is_finite()) {
            return (SolveState::Failed, self.start.clone());
        }
        let met = |r: &[f64]| r.iter().all(|v| v.abs() <= RESIDUAL_TOLERANCE);
        if met(&r) {
            return (SolveState::Solved, placements);
        }
        if n == 0 {
            return (SolveState::Inconsistent, placements);
        }
        let weights: Vec<f64> = free
            .iter()
            .flat_map(|c| std::iter::repeat_n(self.clusters[*c].weight, 6))
            .collect();
        let mut mu = 1e-9;
        for _ in 0..MAX_ITERATIONS {
            let cost: f64 = r.iter().map(|v| v * v).sum();
            // Forward-difference Jacobian, one column per parameter.
            let mut jac = vec![vec![0.0; r.len()]; n];
            for (k, col) in jac.iter_mut().enumerate() {
                let mut xh = x.clone();
                xh[k] += STEP;
                let rh = self.residual(&self.placements(&free, &xh));
                for (j, v) in col.iter_mut().enumerate() {
                    *v = (rh[j] - r[j]) / STEP;
                }
            }
            let jtr: Vec<f64> = jac.iter().map(|c| -dot_n(c, &r)).collect();
            let mut accepted = false;
            for _ in 0..30 {
                let m: Vec<Vec<f64>> = (0..n)
                    .map(|a| {
                        (0..n)
                            .map(|b| {
                                let d = dot_n(&jac[a], &jac[b]);
                                if a == b { d + mu * weights[a] } else { d }
                            })
                            .collect()
                    })
                    .collect();
                let Some(dx) = solve_dense(m, jtr.clone()) else {
                    mu *= 10.0;
                    continue;
                };
                let xn: Vec<f64> = x.iter().zip(&dx).map(|(a, b)| a + b).collect();
                let pn = self.placements(&free, &xn);
                let rn = self.residual(&pn);
                let cn: f64 = rn.iter().map(|v| v * v).sum();
                if cn.is_finite() && cn < cost {
                    x = xn;
                    placements = pn;
                    r = rn;
                    mu = (mu * 0.1).max(1e-15);
                    accepted = true;
                    break;
                }
                mu *= 10.0;
            }
            if met(&r) {
                return (SolveState::Solved, placements);
            }
            if !accepted {
                break;
            }
        }
        if r.iter().any(|v| !v.is_finite()) {
            return (SolveState::Failed, self.start.clone());
        }
        (SolveState::Inconsistent, placements)
    }
}

fn dot_n(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// The rotation vector that turns unit vector `a` onto unit vector `b` (the shortest
/// turn; a half turn about any perpendicular for opposite vectors).
#[must_use]
pub fn turn_between(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    let c = cross(a, b);
    let s = norm(c);
    let d = dot(a, b).clamp(-1.0, 1.0);
    if s < 1e-15 {
        if d > 0.0 {
            return [0.0; 3];
        }
        let p = if a[0].abs() < 0.9 { [1.0, 0.0, 0.0] } else { [0.0, 1.0, 0.0] };
        let axis = cross(a, p);
        return scale(axis, std::f64::consts::PI / norm(axis));
    }
    scale(c, s.atan2(d) / s)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::matrix;

    fn at(x: f64, y: f64, z: f64) -> Transform {
        let mut t = IDENTITY;
        t[3] = x;
        t[7] = y;
        t[11] = z;
        t
    }

    fn origin(t: &Transform) -> [f64; 3] {
        [t[3], t[7], t[11]]
    }

    /// Slot `a`'s placement must equal slot `b`'s placement times `rel`.
    fn rigid(a: usize, b: usize, rel: Transform) -> Relation {
        Relation {
            slots: vec![a, b],
            rows: 12,
            residual: Box::new(move |p, out| {
                frame_mismatch(&p[a], &matrix::multiply(&p[b], &rel), out);
            }),
        }
    }

    #[test]
    fn rotation_vectors_turn_by_their_length() {
        let r = rotation_matrix([0.0, 0.0, std::f64::consts::FRAC_PI_2]);
        assert!((r[0][1] + 1.0).abs() < 1e-15 && (r[1][0] - 1.0).abs() < 1e-15);
        let m = motion([0.0, 0.0, std::f64::consts::PI], [0.0; 3], [1.0, 0.0, 0.0]);
        let p = matrix::apply_point(&m, [2.0, 0.0, 0.0]);
        assert!((p[0] - 0.0).abs() < 1e-12 && p[1].abs() < 1e-12);
        let w = turn_between([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]);
        assert!((w[2] - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        let h = turn_between([0.0, 0.0, 1.0], [0.0, 0.0, -1.0]);
        assert!((norm(h) - std::f64::consts::PI).abs() < 1e-15);
    }

    #[test]
    fn a_fixed_slot_stays_and_the_free_one_moves_onto_it() {
        let mut s = System::new(vec![at(0.0, 0.0, 0.0), at(10.0, 3.0, 0.0)]);
        s.fix(0);
        s.add(rigid(1, 0, at(1.0, 0.0, 0.0)));
        let (state, p) = s.solve();
        assert_eq!(state, SolveState::Solved);
        assert_eq!(origin(&p[0]), [0.0; 3]);
        let o = origin(&p[1]);
        assert!((o[0] - 1.0).abs() < 1e-9 && o[1].abs() < 1e-9);
    }

    #[test]
    fn the_heavier_cluster_moves_least() {
        let mut s = System::new(vec![at(0.0, 0.0, 0.0), at(10.0, 0.0, 0.0)]);
        s.set_weight(0, 1e8);
        s.add(rigid(1, 0, IDENTITY));
        let (state, p) = s.solve();
        assert_eq!(state, SolveState::Solved);
        assert!(origin(&p[0])[0].abs() < 1e-5);
        assert!(origin(&p[1])[0].abs() < 1e-5);
    }

    #[test]
    fn a_rotated_target_is_reached_including_a_half_turn() {
        let half = motion([0.0, 0.0, std::f64::consts::PI], [0.0; 3], [0.0; 3]);
        let mut s = System::new(vec![IDENTITY, at(5.0, 5.0, 5.0)]);
        s.fix(0);
        s.add(rigid(1, 0, half));
        let (state, p) = s.solve();
        assert_eq!(state, SolveState::Solved);
        let mut out = [0.0; 12];
        frame_mismatch(&p[1], &half, &mut out);
        assert!(out.iter().all(|v| v.abs() < 1e-9));
    }

    #[test]
    fn joined_slots_move_together_and_conflicts_are_inconsistent() {
        let mut s = System::new(vec![at(0.0, 0.0, 0.0), at(10.0, 0.0, 0.0), at(20.0, 0.0, 0.0)]);
        s.fix(0);
        s.join(1, 2);
        assert!(s.same_cluster(1, 2));
        s.add(rigid(1, 0, at(2.0, 0.0, 0.0)));
        let (state, p) = s.solve();
        assert_eq!(state, SolveState::Solved);
        assert!((origin(&p[2])[0] - 12.0).abs() < 1e-9);
        // Two incompatible demands on one free slot.
        let mut c = System::new(vec![at(0.0, 0.0, 0.0), at(10.0, 0.0, 0.0)]);
        c.fix(0);
        c.add(rigid(1, 0, at(1.0, 0.0, 0.0)));
        c.add(rigid(1, 0, at(3.0, 0.0, 0.0)));
        let (state, p) = c.solve();
        assert_eq!(state, SolveState::Inconsistent);
        assert!((origin(&p[1])[0] - 2.0).abs() < 1e-6);
    }

    #[test]
    fn a_satisfied_system_is_solved_without_moving_and_nothing_free_is_inconsistent() {
        let mut s = System::new(vec![at(0.0, 0.0, 0.0), at(1.0, 0.0, 0.0)]);
        s.add(rigid(1, 0, at(1.0, 0.0, 0.0)));
        let (state, p) = s.solve();
        assert_eq!(state, SolveState::Solved);
        assert_eq!(origin(&p[1]), [1.0, 0.0, 0.0]);
        let mut f = System::new(vec![at(0.0, 0.0, 0.0), at(1.0, 0.0, 0.0)]);
        f.fix(0);
        f.fix(1);
        f.add(rigid(1, 0, at(2.0, 0.0, 0.0)));
        assert_eq!(f.solve().0, SolveState::Inconsistent);
    }
}
