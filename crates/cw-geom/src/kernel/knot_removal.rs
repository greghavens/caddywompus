//! The modeler's removal of knots a spline does not need: each knot whose removal moves the
//! curve by no more than a tolerance is taken out, one occurrence at a time.
//!
//! The kernel keeps a spline as a list of knots without the outer pair, the knot at index
//! `degree - 1` of that list holding the first control point and each later one the next.
//! It visits the knots from that first one up to, but not including, the one holding the last
//! control point. At each it removes the knot as often as it can, then moves on. One removal
//! of the knot `u` whose run of equal knots starts at `r` (an index into the full knot vector)
//! sweeps the `degree` control points it touches from the left: with `b` the point just
//! computed, `a` the old point and `lo`, `hi` the knots `degree + 1` apart around it,
//! the new point is `(hi - lo) / (u - lo) * (a - b) + b`, rational points taken multiplied by
//! their weights. The removal stands when the last point so computed lies within the
//! tolerance of the old point after it, measured as the sum of the coordinates' absolute
//! differences (the weight counted too); a rational point whose weight falls to `1e-11` or
//! below ends the removal. After a removal the visit goes on at the knot after the run, or,
//! when the run held more than one knot, at the knot before it. A first knot repeated more
//! than `degree + 1` times loses its extra copies, each with the control point after the
//! first; the last knot only loses copies beyond `degree + 1`.

/// One node of the kernel's knot list: its knot, the control point it holds (weighted form
/// not applied; the weight last when rational) and its neighbours.
#[derive(Clone)]
struct Node {
    knot: f64,
    point: Option<[f64; 4]>,
    prev: Option<usize>,
    next: Option<usize>,
}

/// The list and where the visit stands.
struct List {
    nodes: Vec<Node>,
    head: usize,
    tail: usize,
    current: Option<usize>,
    degree: usize,
    rational: bool,
}

impl List {
    fn unlink(&mut self, c: usize) {
        let (p, n) = (self.nodes[c].prev, self.nodes[c].next);
        if let Some(n) = n {
            self.nodes[n].prev = p;
        }
        if let Some(p) = p {
            self.nodes[p].next = n;
        }
    }

    fn weighted(&self, i: usize) -> [f64; 4] {
        let q = self.nodes[i].point.unwrap_or([0.0; 4]);
        if self.rational {
            let w = q[3];
            [w * q[0], w * q[1], w * q[2], q[3]]
        } else {
            q
        }
    }

    /// One removal at the visit's knot; whether it was made.
    fn remove_one(&mut self, tol: f64) -> bool {
        let p = self.degree;
        let Some(mut c) = self.current else {
            return false;
        };
        let u = self.nodes[c].knot;
        let (first, last) = (self.nodes[self.head].knot, self.nodes[self.tail].knot);
        if !(first <= u && u <= last && first != last) {
            return false;
        }
        if u == first {
            let Some(n) = self.nodes[self.head].next else {
                return false;
            };
            if self.nodes[n].knot == first {
                self.unlink(n);
                self.current = Some(self.head);
                return true;
            }
            return false;
        }
        while let Some(q) = self.nodes[c].prev {
            if self.nodes[q].knot != self.nodes[c].knot {
                break;
            }
            c = q;
        }
        if self.nodes[c].knot == last {
            let mut count = 0;
            let mut q = self.nodes[c].next;
            while let Some(i) = q {
                if p <= count {
                    break;
                }
                count += 1;
                q = self.nodes[i].next;
            }
            if count < p {
                return false;
            }
        }
        let resume = match self.nodes[c].next {
            Some(n) if self.nodes[n].knot != self.nodes[c].knot => Some(n),
            _ => self.nodes[c].prev,
        };
        // The knots from `degree` before the run's start to `degree` after it, and the
        // control points of the nodes from the one before it to `degree` after it.
        let mut knots = vec![0.0; 2 * p + 1];
        let at = |j: isize| (j + p as isize) as usize;
        let Some(before) = self.nodes[c].prev else {
            return false;
        };
        let mut q = before;
        for j in (-(p as isize)..=-2).rev() {
            let Some(b) = self.nodes[q].prev else {
                return false;
            };
            q = b;
            knots[at(j)] = self.nodes[q].knot;
        }
        let mut pts = vec![[0.0; 4]; p + 2];
        let mut q = Some(before);
        for j in -1..=p as isize {
            let Some(i) = q else {
                return false;
            };
            knots[at(j)] = self.nodes[i].knot;
            pts[(j + 1) as usize] = self.weighted(i);
            q = self.nodes[i].next;
        }
        let d = if self.rational { 4 } else { 3 };
        for j in 0..p {
            let (a, b) = (pts[j + 1], pts[j]);
            let lo = knots[at(j as isize - p as isize)];
            let hi = knots[at(j as isize + 1)];
            let mut diff = [0.0; 4];
            for i in 0..d {
                diff[i] = a[i] - b[i];
            }
            let alpha = (hi - lo) / (u - lo);
            for i in 0..d {
                pts[j + 1][i] = alpha * diff[i] + b[i];
            }
            if self.rational && pts[j + 1][3] <= 1e-11 {
                return false;
            }
        }
        let mut dist = 0.0;
        for i in 0..d {
            dist += (pts[p + 1][i] - pts[p][i]).abs();
        }
        // A NaN distance does not count as within the tolerance.
        if dist.partial_cmp(&tol) == Some(std::cmp::Ordering::Greater) || dist.is_nan() {
            return false;
        }
        let after = self.nodes[c].next;
        self.unlink(c);
        let mut q = after;
        for k in 0..p.saturating_sub(1) {
            let Some(i) = q else {
                break;
            };
            let h = pts[k + 1];
            self.nodes[i].point = Some(if self.rational {
                let w = h[3];
                [h[0] / w, h[1] / w, h[2] / w, h[3]]
            } else {
                h
            });
            q = self.nodes[i].next;
        }
        self.current = resume;
        true
    }
}

/// A spline's knots, control points and weights (one per control point when rational).
#[derive(Clone, Debug, PartialEq)]
pub struct SplineData {
    /// Its degree.
    pub degree: usize,
    /// The full knot vector, `points.len() + degree + 1` knots.
    pub knots: Vec<f64>,
    /// The control points.
    pub points: Vec<[f64; 3]>,
    /// The weights, when rational.
    pub weights: Option<Vec<f64>>,
}

/// The kernel's knot list of a spline, its visit set at the first knot; `None` for a spline
/// whose knot vector does not fit its control points.
fn build_list(s: &SplineData) -> Option<List> {
    let (p, n) = (s.degree, s.points.len());
    let rational = s.weights.is_some();
    if p == 0
        || n == 0
        || s.knots.len() != n + p + 1
        || s.weights.as_ref().is_some_and(|w| w.len() != n)
    {
        return None;
    }
    let count = n + p - 1;
    let mut nodes: Vec<Node> = (0..count)
        .map(|m| {
            let i = (m + 1) as isize - p as isize;
            let point = (0 <= i && (i as usize) < n).then(|| {
                let q = s.points[i as usize];
                let w = s.weights.as_ref().map_or(0.0, |w| w[i as usize]);
                [q[0], q[1], q[2], w]
            });
            Node {
                knot: s.knots[m + 1],
                point,
                prev: m.checked_sub(1),
                next: (m + 1 < count).then_some(m + 1),
            }
        })
        .collect();
    if let Some(first) = nodes.first_mut() {
        first.prev = None;
    }
    Some(List {
        nodes,
        head: p - 1,
        tail: n + p - 2,
        current: Some(p - 1),
        degree: p,
        rational,
    })
}

/// The spline a knot list holds, read from its first node.
fn read_back(list: &List) -> SplineData {
    let mut first = list.head;
    while let Some(q) = list.nodes[first].prev {
        first = q;
    }
    let mut knots = Vec::new();
    let mut points = Vec::new();
    let mut weights = Vec::new();
    let mut q = Some(first);
    while let Some(i) = q {
        knots.push(list.nodes[i].knot);
        if let Some(pt) = list.nodes[i].point {
            points.push([pt[0], pt[1], pt[2]]);
            weights.push(pt[3]);
        }
        q = list.nodes[i].next;
    }
    let (k0, k1) = (knots[0], knots[knots.len() - 1]);
    knots.insert(0, k0);
    knots.push(k1);
    SplineData {
        degree: list.degree,
        knots,
        points,
        weights: list.rational.then_some(weights),
    }
}

/// The spline the kernel keeps after removing every knot it can without moving the curve by
/// more than `tol`. A spline whose knot vector does not fit its control points is returned
/// unchanged.
pub fn remove_extra_knots(s: &SplineData, tol: f64) -> SplineData {
    let Some(mut list) = build_list(s) else {
        return s.clone();
    };
    while let Some(c) = list.current {
        if c == list.tail {
            break;
        }
        if list.remove_one(tol) {
            while list.remove_one(tol) {}
        }
        list.current = list.current.and_then(|c| list.nodes[c].next);
    }
    read_back(&list)
}

/// The spline after one removal of the knot `u` within `tol`, as the kernel makes it when it
/// smooths a kink: the visit is set at a node of the run of knots equal to `u` (the kernel
/// sets it at the run's last node; a removal starts from the run's first, so any node of the
/// run gives the same removal) and one removal is tried there. Whether the removal stood is
/// not reported, as the kernel does not use it. A spline whose knot vector does not fit its
/// control points is returned unchanged.
pub fn remove_knot_once(s: &SplineData, u: f64, tol: f64) -> SplineData {
    let Some(mut list) = build_list(s) else {
        return s.clone();
    };
    let mut q = Some(list.head);
    while let Some(i) = q {
        #[allow(clippy::float_cmp)]
        if list.nodes[i].knot == u {
            break;
        }
        q = list.nodes[i].next;
    }
    list.current = q;
    list.remove_one(tol);
    read_back(&list)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn hex(s: &str) -> f64 {
        f64::from_bits(u64::from_str_radix(s, 16).unwrap())
    }

    /// Splines the kernel's own removal was run on (tolerance in the record), each with what
    /// it kept: random splines, splines with knots inserted (some then moved by up to `1e-9`),
    /// knots raised in multiplicity, extra end knots and straight splines.
    #[test]
    fn removals_match_the_recorded_kernel() {
        let text = include_str!("knot_removal_vectors.txt");
        let mut cases = 0;
        for line in text
            .lines()
            .filter(|l| !l.starts_with('#') && !l.is_empty())
        {
            let mut t = line.split(' ');
            let mut next = || t.next().unwrap();
            let read = |next: &mut dyn FnMut() -> &'static str| -> SplineData {
                let degree: usize = next().parse().unwrap();
                let rational = next() == "1";
                let n: usize = next().parse().unwrap();
                let points = (0..n)
                    .map(|_| [hex(next()), hex(next()), hex(next())])
                    .collect();
                let weights = rational.then(|| (0..n).map(|_| hex(next())).collect());
                let nk: usize = next().parse().unwrap();
                let knots = (0..nk).map(|_| hex(next())).collect();
                SplineData {
                    degree,
                    knots,
                    points,
                    weights,
                }
            };
            let tol = hex(next());
            let input = read(&mut next);
            let kept = read(&mut next);
            assert_eq!(remove_extra_knots(&input, tol), kept, "{line}");
            cases += 1;
        }
        assert!(cases > 250, "{cases}");
    }

    /// A knot inserted into a cubic leaves again; the curve's own knots stay.
    #[test]
    fn an_inserted_knot_is_removed() {
        let s = SplineData {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
            points: vec![
                [0.0, 0.0, 0.0],
                [0.5, 1.0, 0.0],
                [1.5, 1.0, 0.0],
                [2.0, 0.0, 0.0],
            ],
            weights: None,
        };
        let kept = remove_extra_knots(&s, 1e-11);
        assert_eq!(kept.knots, vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        assert_eq!(
            kept.points,
            vec![[0.0, 0.0, 0.0], [1.0, 2.0, 0.0], [2.0, 0.0, 0.0]]
        );
    }

    /// A knot the curve needs stays, with every control point.
    #[test]
    fn a_needed_knot_stays() {
        let s = SplineData {
            degree: 2,
            knots: vec![0.0, 0.0, 0.0, 0.5, 1.0, 1.0, 1.0],
            points: vec![
                [0.0, 0.0, 0.0],
                [0.5, 1.0, 0.0],
                [1.5, 1.0, 0.0],
                [2.0, 0.1, 0.0],
            ],
            weights: None,
        };
        assert_eq!(remove_extra_knots(&s, 1e-11), s);
    }
}
