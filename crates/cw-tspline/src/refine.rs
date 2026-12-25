//! Local refinement: the knot-vector records that exact edits keep for
//! their control points, so the surface can be refined without changing
//! its shape.
//!
//! Every control point an exact edit touches keeps one or more records.
//! A record pairs a blending function, given by its local knot vectors, with
//! a weight list over the control points as they were before the edit. When
//! the mesh changes, the knot vectors the mesh now implies are compared with
//! the recorded ones; a recorded function with a knot the new mesh lacks is
//! split by knot insertion, and the pieces move to the control points their
//! centres fall on, until every record matches its mesh. The new control
//! points are then the weighted sums the records hold.
//!
//! This module holds the record's knot vectors and the knot insertion that
//! splits them.

use crate::knots::{KnotVectors, NO_KNOT};

/// The parameter directions: `+v`, `+u`, `−v`, `−u`.
pub(crate) const DIRECTIONS: usize = 4;

/// The direction opposite each direction.
const OPPOSITE: [usize; 4] = [2, 3, 0, 1];

/// The local knot vectors of one recorded blending function: a list of
/// spans along each parameter with the function's centre in the middle,
/// and a mark on each interior knot that lies on a crease.
///
/// Along an axis of `n` spans the knots between them are numbered
/// `0 … n − 2`; span `i` from the centre runs, in the positive direction,
/// over list entry `n / 2 + i`, and in the negative direction over entry
/// `(n − 1) / 2 − i`.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct RecordVectors {
    /// The spans along `u`, in parameter order.
    pub u: Vec<f64>,
    /// The spans along `v`, in parameter order.
    pub v: Vec<f64>,
    /// The marked knots along `u`, bit `j` for knot `j`.
    pub u_marks: u16,
    /// The marked knots along `v`.
    pub v_marks: u16,
}

impl RecordVectors {
    /// No knot vectors: the record of a control point the mesh gives none.
    pub(crate) fn empty() -> Self {
        RecordVectors {
            u: Vec::new(),
            v: Vec::new(),
            u_marks: 0,
            v_marks: 0,
        }
    }

    /// The record form of a control point's knot vectors.
    pub(crate) fn from_knots(knots: &KnotVectors) -> Self {
        let s = &knots.spans;
        let bits = |marks: &[bool; 3]| -> u16 {
            marks
                .iter()
                .enumerate()
                .fold(0, |acc, (j, &m)| acc | (u16::from(m) << j))
        };
        RecordVectors {
            u: vec![s[3][1], s[3][0], s[1][0], s[1][1]],
            v: vec![s[2][1], s[2][0], s[0][0], s[0][1]],
            u_marks: bits(&knots.marks[1]),
            v_marks: bits(&knots.marks[0]),
        }
    }

    /// Drops the split between the two axes: every span is read along `v`
    /// and no knot is marked (the kernel's reset of a record's split before
    /// a non-tensor fill).
    pub(crate) fn collapse(&mut self) {
        let mut all = std::mem::take(&mut self.u);
        all.append(&mut self.v);
        self.v = all;
        self.u_marks = 0;
        self.v_marks = 0;
    }

    /// Whether there are no spans at all.
    pub(crate) fn is_empty(&self) -> bool {
        self.u.is_empty() && self.v.is_empty()
    }

    /// Whether direction `d` runs along `u`.
    fn along_u(d: usize) -> bool {
        d == 1 || d == 3
    }

    /// The axis of direction `d`.
    fn axis(&self, d: usize) -> &Vec<f64> {
        if Self::along_u(d) { &self.u } else { &self.v }
    }

    fn axis_mut(&mut self, d: usize) -> &mut Vec<f64> {
        if Self::along_u(d) {
            &mut self.u
        } else {
            &mut self.v
        }
    }

    /// The marks of the axis of direction `d`.
    pub(crate) fn marks(&self, d: usize) -> u16 {
        if Self::along_u(d) {
            self.u_marks
        } else {
            self.v_marks
        }
    }

    fn marks_mut(&mut self, d: usize) -> &mut u16 {
        if Self::along_u(d) {
            &mut self.u_marks
        } else {
            &mut self.v_marks
        }
    }

    /// The list index of span `i` in direction `d`.
    fn span_index(n: usize, d: usize, i: usize) -> Option<usize> {
        let n = n as i64;
        let i = i as i64;
        let index = if d < 2 { n / 2 + i } else { (n - 1) / 2 - i };
        (0..n).contains(&index).then_some(index as usize)
    }

    /// Span `i` in direction `d`; [`NO_KNOT`] past the list.
    pub(crate) fn span(&self, d: usize, i: usize) -> f64 {
        let axis = self.axis(d);
        Self::span_index(axis.len(), d, i).map_or(NO_KNOT, |k| axis[k])
    }

    /// Sets span `i` in direction `d`, if the list has it.
    pub(crate) fn set_span(&mut self, d: usize, i: usize, value: f64) {
        let axis = self.axis_mut(d);
        if let Some(k) = Self::span_index(axis.len(), d, i) {
            axis[k] = value;
        }
    }

    /// The knot that span `i` in direction `d` starts from.
    fn knot_index(n: usize, d: usize, i: usize) -> i64 {
        let n = n as i64;
        let i = i as i64;
        if d < 2 {
            (n - 1) / 2 + i
        } else {
            (n - 2) / 2 - i
        }
    }

    /// Whether the knot span `i` in direction `d` starts from is marked.
    pub(crate) fn is_marked(&self, d: usize, i: usize) -> bool {
        let bit = Self::knot_index(self.axis(d).len(), d, i);
        (0..16).contains(&bit) && self.marks(d) & (1 << bit) != 0
    }

    /// Knot insertion: splits this function at a new knot inside span `k`
    /// (0 or 1) in direction `d`, at distance `distance` from the span's
    /// start. This record keeps one of the two pieces and the other is
    /// returned; the weights of each piece are the record's weights scaled
    /// by the returned factors `(kept, returned)`.
    ///
    /// Each piece keeps the length of the split axis: the axis gains a span
    /// and each piece takes a window of it, the lower window going to the
    /// record when `d` is a positive direction. A sum whose magnitude is
    /// within `tol` of zero gives no factor.
    pub(crate) fn insert_knot(
        &mut self,
        d: usize,
        k: usize,
        distance: f64,
        tol: f64,
    ) -> (f64, f64, RecordVectors) {
        let opp = OPPOSITE[d];
        let s0 = self.span(d, 0);
        let s1 = self.span(d, 1).max(0.0);
        let o0 = self.span(opp, 0).max(0.0);
        let o1 = self.span(opp, 1).max(0.0);
        let f1 = self.is_marked(d, 1);
        let f0 = self.is_marked(d, 0);
        let fo = self.is_marked(opp, 0);
        let away = |sum: f64| sum != 0.0 && (tol + 0.0 < sum || sum < 0.0 - tol);
        let (mut kept, mut moved) = (1.0, 0.0);
        let mut pos = f64::MIN;
        if k == 0 {
            pos = if d < 2 { distance } else { s0 - distance };
            let a = if f1 { s0 } else { s1 };
            let b = if f0 { s0 } else { o0 };
            let sum = a + s0 + b;
            let mut c = 0.0;
            if away(sum) {
                c = ((a + s0) - distance) / sum;
            }
            if a < 0.0 || s0 < 0.0 || b < 0.0 || !c.is_finite() {
                c = 0.0;
            }
            moved = c * kept;
            let mut c = 1.0;
            if !f0 {
                let o1 = if fo { o0 } else { o1 };
                let sum = o0 + s0 + o1;
                if away(sum) {
                    c = 1.0 - (s0 - distance) / sum;
                }
                if s0 < 0.0 || o0 < 0.0 || o1 < 0.0 || !c.is_finite() {
                    c = 1.0;
                }
            }
            kept *= c;
        } else if k == 1 {
            let at = distance + s0;
            let total = s0 + s1;
            pos = if d < 2 { at - s0 } else { total - at };
            let mut c = 0.0;
            if !f1 {
                let b = if f0 { s0 } else { o0 };
                let sum = total + b;
                if away(sum) {
                    c = (total - at) / sum;
                }
                if s1 < 0.0 || s0 < 0.0 || b < 0.0 || !c.is_finite() {
                    c = 0.0;
                }
            }
            moved = c * kept;
        }
        let mut other = self.clone();
        let axis = self.axis(d).clone();
        let n = axis.len();
        let split = Self::span_index(n, d, k);
        // The axis with the split span replaced by its two parts, and the
        // knot marks carried along (the new knot is not marked).
        let mut spans = Vec::with_capacity(n + 1);
        let marks = self.marks(d);
        let mut knot_marks: Vec<bool> = Vec::with_capacity(n);
        for (j, &span) in axis.iter().enumerate() {
            if j > 0 {
                knot_marks.push(marks & (1 << (j - 1)) != 0);
            }
            if Some(j) == split {
                let mut p = pos;
                if p == 0.0 || (p <= tol + 0.0 && 0.0 - tol <= p) {
                    p = 0.0;
                }
                if p == span || (p <= span + tol && span - tol <= p) {
                    p = span;
                }
                spans.push(p);
                knot_marks.push(false);
                spans.push(span - p);
            } else {
                spans.push(span);
            }
        }
        let window = |from: usize| -> (Vec<f64>, u16) {
            let list = spans[from..from + n].to_vec();
            let bits = (0..n.saturating_sub(1)).fold(0u16, |acc, j| {
                acc | (u16::from(knot_marks.get(from + j).copied().unwrap_or(false)) << j)
            });
            (list, bits)
        };
        let (lower, upper) = if split.is_some() {
            (window(0), window(1))
        } else {
            ((axis.clone(), marks), (axis.clone(), marks))
        };
        let (mine, theirs) = if d < 2 {
            (lower, upper)
        } else {
            (upper, lower)
        };
        *self.axis_mut(d) = mine.0;
        *self.marks_mut(d) = mine.1;
        *other.axis_mut(d) = theirs.0;
        *other.marks_mut(d) = theirs.1;
        (kept, moved, other)
    }

    /// Turns the knot vectors by `turns` quarter turns, for a function that
    /// moves to a control point whose directions are numbered from another
    /// side: direction `d` takes what direction `d − turns` held. Only a
    /// function with as many spans along `u` as along `v` turns.
    pub(crate) fn rotate(&mut self, turns: i64) {
        let n = self.u.len();
        if n != self.v.len() {
            return;
        }
        let r = turns.rem_euclid(4) as usize;
        if r == 0 {
            return;
        }
        let reverse = |bits: u16| -> u16 {
            let width = n.saturating_sub(1);
            (0..width).fold(0, |acc, j| acc | (((bits >> j) & 1) << (width - 1 - j)))
        };
        let old = self.clone();
        for d in 0..DIRECTIONS {
            let from = (d + 4 - r) % 4;
            let count = if d < 2 { n - n / 2 } else { n.div_ceil(2) };
            for i in 0..count {
                self.set_span(d, i, old.span(from, i));
            }
        }
        let (u, v) = (old.u_marks, old.v_marks);
        (self.u_marks, self.v_marks) = match r {
            1 => (v, reverse(u)),
            2 => (reverse(u), reverse(v)),
            _ => (reverse(v), u),
        };
    }

    /// Whether two functions are the same within `tol`: the same span count
    /// and knot marks along each axis, and spans within `tol` of each other
    /// wherever both exist, except an end span beyond a marked knot.
    pub(crate) fn same_as(&self, other: &RecordVectors, tol: f64) -> bool {
        for (a, b, ma, mb) in [
            (&self.v, &other.v, self.v_marks, other.v_marks),
            (&self.u, &other.u, self.u_marks, other.u_marks),
        ] {
            let n = a.len();
            if n != b.len() {
                return false;
            }
            if n > 1 {
                for j in 0..n - 1 {
                    if (ma >> j) & 1 != (mb >> j) & 1 {
                        return false;
                    }
                }
            }
            for j in 0..n {
                let skip = (j == 0 && ma & 1 != 0) || (j == 3 && ma & 4 != 0);
                if skip {
                    continue;
                }
                let (x, y) = (a[j], b[j]);
                if 0.0 - tol <= x && 0.0 - tol <= y {
                    let diff = x - y;
                    if tol <= diff && diff != tol || diff < -tol {
                        return false;
                    }
                }
            }
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn uniform() -> RecordVectors {
        RecordVectors {
            u: vec![1.0; 4],
            v: vec![1.0; 4],
            u_marks: 0,
            v_marks: 0,
        }
    }

    #[test]
    fn spans_are_read_outward_from_the_centre() {
        let mut r = uniform();
        r.u = vec![4.0, 3.0, 1.0, 2.0];
        assert_eq!((r.span(1, 0), r.span(1, 1)), (1.0, 2.0));
        assert_eq!((r.span(3, 0), r.span(3, 1)), (3.0, 4.0));
        assert_eq!(r.span(1, 2), NO_KNOT);
    }

    #[test]
    fn knot_insertion_on_uniform_knots_gives_the_textbook_factors() {
        // Inserting 0.5 into the knots −2, −1, 0, 1, 2 at the first span of
        // +u: the function centred on the grip keeps 5/6, the one centred on
        // the new knot takes 1/2.
        let mut r = uniform();
        let (kept, moved, other) = r.insert_knot(1, 0, 0.5, 1e-9);
        assert_eq!(kept, 1.0 - 0.5 / 3.0);
        assert_eq!(moved, 1.5 / 3.0);
        assert_eq!(r.u, vec![1.0, 1.0, 0.5, 0.5]);
        assert_eq!(other.u, vec![1.0, 0.5, 0.5, 1.0]);
        assert_eq!(other.v, r.v);
    }

    #[test]
    fn knot_insertion_beyond_the_first_span_keeps_the_whole_record() {
        let mut r = uniform();
        let (kept, moved, other) = r.insert_knot(3, 1, 0.25, 1e-9);
        assert_eq!(kept, 1.0);
        assert_eq!(moved, (2.0 - 1.25) / 3.0);
        // −u: the record keeps the upper window.
        assert_eq!(r.u, vec![0.25, 1.0, 1.0, 1.0]);
        assert_eq!(other.u, vec![0.75, 0.25, 1.0, 1.0]);
    }

    #[test]
    fn marks_follow_their_knots_and_the_new_knot_is_unmarked() {
        let mut r = uniform();
        r.u_marks = 0b101;
        let (_, _, other) = r.insert_knot(1, 0, 0.5, 1e-9);
        assert_eq!(r.u_marks, 0b001);
        assert_eq!(other.u_marks, 0b100);
    }

    #[test]
    fn a_quarter_turn_moves_each_direction_on() {
        let mut r = uniform();
        r.u = vec![4.0, 3.0, 1.0, 2.0];
        r.v = vec![8.0, 7.0, 5.0, 6.0];
        r.rotate(1);
        assert_eq!((r.span(1, 0), r.span(1, 1)), (5.0, 6.0));
        assert_eq!((r.span(2, 0), r.span(2, 1)), (1.0, 2.0));
        assert_eq!((r.span(3, 0), r.span(3, 1)), (7.0, 8.0));
        assert_eq!((r.span(0, 0), r.span(0, 1)), (3.0, 4.0));
    }

    #[test]
    fn equal_functions_ignore_an_end_span_past_a_marked_knot() {
        let mut a = uniform();
        a.u_marks = 1;
        let mut b = a.clone();
        b.u[0] = 9.0;
        assert!(a.same_as(&b, 1e-9));
        b.u[1] = 9.0;
        assert!(!a.same_as(&b, 1e-9));
    }
}
