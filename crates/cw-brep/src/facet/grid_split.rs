//! Splitting a face's boundary where its grid lines cross it.
//!
//! Each grid direction is handled in turn, in the order the grid was made. Every loop of
//! the face is cut into runs that move steadily across that direction's lines, and every
//! boundary edge of a rising or falling run gets a new point on each line it crosses,
//! unless the line passes within a hundredth of the line spacing of one of the edge's
//! ends. The new points go through [`split_edge`], so on an edge with a curve they can
//! move onto the curve.

use cw_math::Point2;

use super::boundary::WorkingFace;
use super::grid::{Direction, Ladder, SurfaceKind, UvBox, kind_of, trunc};
use super::mesh::{UseId, UseSet};
use super::seam::turns_clockwise;
use super::split::split_edge;

/// Steps across the lines no longer than this are level unless they move even less along
/// the lines.
const LEVEL_STEP: f64 = 1e-6;

/// One direction's grid lines, as the boundary split reads them.
#[derive(Clone, Debug, PartialEq)]
pub struct GridLadder {
    /// [`Direction::U`] for lines of constant u, [`Direction::V`] for lines of constant v.
    pub direction: Direction,
    /// The line count, the end lines and the spacing.
    pub ladder: Ladder,
    /// The lines when they are listed (a spline face's grid); empty when they are equally
    /// spaced from `ladder.lo`.
    pub lines: Vec<f64>,
}

impl GridLadder {
    /// Equally spaced lines.
    #[must_use]
    pub fn equal(direction: Direction, ladder: Ladder) -> Self {
        Self {
            direction,
            ladder,
            lines: Vec::new(),
        }
    }

    /// Listed lines over the box `b`: one interval fewer than lines, the end lines the
    /// least and greatest coordinate of the box's corners across the lines.
    #[must_use]
    pub fn listed(direction: Direction, lines: Vec<f64>, b: &UvBox) -> Self {
        let n = (lines.len() as u32).wrapping_sub(1);
        let probe = Self {
            direction,
            ladder: Ladder {
                n: n as i32,
                lo: 0.0,
                hi: 0.0,
                spacing: 1.0,
            },
            lines: Vec::new(),
        };
        let corner = |u: f64, v: f64| probe.coords(Point2::new(u, v)).1;
        let first = corner(b.u1, b.v1);
        let (mut lo, mut hi) = (first, first);
        for x in [corner(b.u0, b.v0), corner(b.u1, b.v0)] {
            if x < lo {
                lo = x;
            }
            if hi < x {
                hi = x;
            }
        }
        let x = corner(b.u0, b.v1);
        if x < lo {
            lo = x;
        }
        if hi < x {
            hi = x;
        }
        let spacing = if n == 0 || hi == lo {
            1.0
        } else {
            (hi - lo) / f64::from(n)
        };
        Self {
            direction,
            ladder: Ladder {
                n: n as i32,
                lo,
                hi,
                spacing,
            },
            lines,
        }
    }

    /// A point's coordinates seen from the lines: the second is the coordinate across
    /// them (u for lines of constant u, v otherwise), the first the one along them (−v
    /// for lines of constant u, u otherwise).
    pub(crate) fn coords(&self, uv: Point2) -> (f64, f64) {
        match self.direction {
            Direction::U => (-uv.y, uv.x),
            Direction::V => (uv.x, uv.y),
        }
    }

    /// The coordinate of line `i`.
    pub(crate) fn line(&self, i: i32) -> f64 {
        let i = i as u32;
        if self.lines.is_empty() {
            f64::from(i) * self.ladder.spacing + self.ladder.lo
        } else {
            let n = self.ladder.n as u32;
            self.lines[i.min(n) as usize]
        }
    }

    /// The indices of the lines to try between the coordinates `a` and `b` (`a ≤ b`).
    fn range(&self, a: f64, b: f64) -> (i32, i32) {
        let l = &self.ladder;
        if self.lines.is_empty() {
            let mut lo = trunc((a - l.lo) / l.spacing);
            if lo < 1 {
                lo = 1;
            }
            let mut hi = trunc((b - l.lo) / l.spacing);
            if l.n - 1 < hi {
                hi = l.n - 1;
            }
            return (lo, hi);
        }
        let x = &self.lines;
        let n = x.len() - 1;
        let falling = x[n] - x[0] <= 0.0;
        let mut lo = 0;
        for (k, &line) in x.iter().enumerate() {
            let stop = if falling { line < a } else { a < line };
            if stop {
                break;
            }
            lo = k as i32;
        }
        if lo < 1 {
            lo = 1;
        }
        let mut hi = n as i32;
        for k in (0..=n).rev() {
            if x[k] < b {
                break;
            }
            hi = k as i32;
        }
        (lo, hi)
    }

    /// Whether the lines span nothing (no interval, or both end lines equal).
    pub(crate) fn is_degenerate(&self) -> bool {
        self.ladder.n == 0 || self.ladder.hi == self.ladder.lo
    }

    /// The direction along the lines, the way a split point is moved onto a curve.
    fn along(&self) -> Point2 {
        match self.direction {
            Direction::U => Point2::new(0.0, 1.0),
            Direction::V => Point2::new(1.0, 0.0),
        }
    }
}

/// A stretch of a loop that moves steadily across the lines: from `start` to `end`
/// following the uses, rising (1), falling (−1) or level (0), with the coordinate across
/// the lines at each end and whether the loop turns clockwise there, read when the
/// stretch is found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Run {
    pub(crate) start: UseId,
    pub(crate) end: UseId,
    pub(crate) direction: i32,
    pub(crate) start_across: f64,
    pub(crate) end_across: f64,
    pub(crate) start_clockwise: bool,
    pub(crate) end_clockwise: bool,
}

/// The sign of the step from `a` to `b` across the lines; a step within [`LEVEL_STEP`]
/// keeps its sign only when it moves less along the lines than across them.
// The negated comparisons send NaN steps the way the kernel does.
#[allow(clippy::neg_cmp_op_on_partial_ord)]
fn step_sign(a: (f64, f64), b: (f64, f64)) -> i32 {
    let d = b.1 - a.1;
    if !(-LEVEL_STEP <= d) {
        return -1;
    }
    if !(d <= LEVEL_STEP) {
        return 1;
    }
    if (b.0 - a.0).abs() < d.abs() {
        if d <= 0.0 {
            if d < 0.0 { -1 } else { 0 }
        } else {
            1
        }
    } else {
        0
    }
}

/// How the loop turns at the middle of three points: 1 where it starts to rise, −1 where
/// it starts to fall, 0 otherwise.
fn turn_at(c0: (f64, f64), c1: (f64, f64), c2: (f64, f64)) -> f64 {
    let s1 = step_sign(c0, c1);
    let s2 = step_sign(c1, c2);
    if s1 < 1 && 0 < s2 {
        1.0
    } else if s1 < 0 || -1 < s2 {
        0.0
    } else {
        -1.0
    }
}

/// Cuts every loop into its runs across `g`'s lines. The flag is whether the loops
/// enclose a non-negative area (the runs are made either way).
#[allow(clippy::neg_cmp_op_on_partial_ord)]
pub(crate) fn runs(mesh: &UseSet, loops: &[UseId], g: &GridLadder) -> (Vec<Run>, bool) {
    let mut out = Vec::new();
    let c = |u: UseId| g.coords(mesh.get(u).uv);
    'loops: for &l in loops {
        let mut p0 = l;
        let mut c0 = c(p0);
        let mut p1 = mesh.get(p0).next;
        let mut c1 = c(p1);
        let mut p2 = mesh.get(p1).next;
        let mut c2 = c(p2);
        let advance = |p0: &mut UseId,
                       c0: &mut (f64, f64),
                       p1: &mut UseId,
                       c1: &mut (f64, f64),
                       p2: &mut UseId,
                       c2: &mut (f64, f64)| {
            *p0 = *p1;
            *c0 = *c1;
            *p1 = *p2;
            *c1 = *c2;
            *p2 = mesh.get(*p2).next;
            *c2 = c(*p2);
        };
        let mut first;
        let mut turn;
        loop {
            first = p1;
            turn = turn_at(c0, c1, c2);
            if turn != 0.0 {
                break;
            }
            advance(&mut p0, &mut c0, &mut p1, &mut c1, &mut p2, &mut c2);
            if p0 == l {
                continue 'loops;
            }
        }
        loop {
            let start = p1;
            let start_c = c1.1;
            let start_clockwise = turns_clockwise(mesh, p0);
            loop {
                let s = step_sign(c1, c2);
                if f64::from(s) * turn <= 0.0 {
                    break;
                }
                advance(&mut p0, &mut c0, &mut p1, &mut c1, &mut p2, &mut c2);
            }
            let end = p1;
            let end_c = c1.1;
            let end_clockwise = turns_clockwise(mesh, p0);
            let direction = if !(end_c <= start_c) {
                1
            } else if start_c <= end_c {
                0
            } else {
                -1
            };
            out.push(Run {
                start,
                end,
                direction,
                start_across: start_c,
                end_across: end_c,
                start_clockwise,
                end_clockwise,
            });
            loop {
                turn = turn_at(c0, c1, c2);
                if turn != 0.0 {
                    break;
                }
                advance(&mut p0, &mut c0, &mut p1, &mut c1, &mut p2, &mut c2);
                if p1 == first {
                    continue 'loops;
                }
            }
            if p1 == first {
                break;
            }
        }
    }
    let ok = loops.is_empty() || 0.0 <= mesh.area(loops);
    (out, ok)
}

/// The point at fraction `f` from `p`'s start to its next use's start.
fn along_edge(mesh: &UseSet, p: UseId, f: f64) -> Point2 {
    let a = mesh.get(p).uv;
    let b = mesh.get(mesh.get(p).next).uv;
    Point2::new((b.x - a.x) * f + a.x, (b.y - a.y) * f + a.y)
}

/// Splits the edges of a rising run at the lines they cross.
fn split_rising(
    wf: &mut WorkingFace<'_>,
    r: &Run,
    g: &GridLadder,
    tol: f64,
    inside: bool,
    outside: bool,
) {
    let mut p = r.start;
    loop {
        let mut a = g.coords(wf.mesh.get(p).uv).1;
        let next = wf.mesh.get(p).next;
        let b = g.coords(wf.mesh.get(next).uv).1;
        let (lo, hi) = g.range(a, b);
        let mut i = lo;
        while i <= hi {
            let x = g.line(i);
            if (x < a - tol || a + tol < x)
                && (x < b - tol || b + tol < x)
                && a - tol <= x
                && x <= b + tol
            {
                let f = (x - a) / (b - a);
                let uv = along_edge(&wf.mesh, p, f);
                if let Some((n, _)) = split_edge(wf, p, uv, f, g.along(), inside, outside, false) {
                    p = n;
                    a = g.coords(wf.mesh.get(n).uv).1;
                }
            }
            i += 1;
        }
        p = next;
        if next == r.end {
            break;
        }
    }
}

/// Splits the edges of a falling run at the lines they cross, highest line first.
fn split_falling(
    wf: &mut WorkingFace<'_>,
    r: &Run,
    g: &GridLadder,
    tol: f64,
    inside: bool,
    outside: bool,
) {
    let mut p = r.start;
    loop {
        let mut a = g.coords(wf.mesh.get(p).uv).1;
        let next = wf.mesh.get(p).next;
        let b = g.coords(wf.mesh.get(next).uv).1;
        let (lo, hi) = g.range(b, a);
        let mut i = hi;
        while lo <= i {
            let x = g.line(i);
            if (x < a - tol || a + tol < x) && b - tol <= x && b + tol < x && x <= a + tol {
                let f = (x - a) / (b - a);
                let uv = along_edge(&wf.mesh, p, f);
                if let Some((n, _)) = split_edge(wf, p, uv, f, g.along(), inside, outside, false) {
                    p = n;
                    a = g.coords(wf.mesh.get(n).uv).1;
                }
            }
            i -= 1;
        }
        p = next;
        if next == r.end {
            break;
        }
    }
}

/// Splits the face's boundary at every grid line it crosses, the grid directions taken in
/// the order given. The loops are read once, before any split; a direction is skipped
/// when its lines span nothing or the loops enclose a negative area. `outside` says
/// whether an edge touching the outside may be split (edges between two inside uses
/// always may).
pub fn split_on_grid(wf: &mut WorkingFace<'_>, ladders: &[GridLadder], outside: bool) {
    let loops = wf.mesh.loops();
    for g in ladders {
        let (runs, ok) = runs(&wf.mesh, &loops, g);
        if !ok || g.is_degenerate() {
            continue;
        }
        split_runs(wf, &runs, g, true, outside);
    }
}

/// Splits the edges of every rising and falling run at the lines of `g` they cross, unless
/// `g`'s lines span nothing. `inside` and `outside` say whether an edge between two inside
/// uses, and one touching the outside, may be split.
pub(crate) fn split_runs(
    wf: &mut WorkingFace<'_>,
    runs: &[Run],
    g: &GridLadder,
    inside: bool,
    outside: bool,
) {
    if g.is_degenerate() {
        return;
    }
    let tol = g.ladder.spacing * 0.01;
    for r in runs {
        if r.direction < 1 {
            if r.direction < 0 {
                split_falling(wf, r, g, tol, inside, outside);
            }
        } else {
            split_rising(wf, r, g, tol, inside, outside);
        }
    }
}

/// The faceter's boundary update for a face with a grid: nothing when the refinement asks
/// for no grid, or when a face that grids to its edges is a plane, or a cone or cylinder
/// with no singular side, with no edge length, no fewest lines and no grid aspect ratio;
/// otherwise the boundary is split on the grid (see [`split_on_grid`]). `outside`, whether
/// edges touching the outside are split, is the negation of the working face's node flag
/// (set when the faceter's node options or its node count say a single node). With that
/// flag set on a spline face the kernel also steps through its grid lookup alongside the
/// split; that lookup is not modelled.
pub fn update_boundary(wf: &mut WorkingFace<'_>, ladders: &[GridLadder], outside: bool) {
    let r = wf.refinement;
    if r.grid_mode() == 0 {
        return;
    }
    if wf.needs_grid {
        let kind = kind_of(wf.surface);
        let plain =
            kind == SurfaceKind::Plane || (kind == SurfaceKind::Cone && wf.singular_sides == 0);
        if plain
            && r.max_edge_length() == 0.0
            && r.min_u_grid_lines() == 0
            && r.min_v_grid_lines() == 0
            && r.grid_aspect_ratio() == 0.0
        {
            return;
        }
    }
    split_on_grid(wf, ladders, outside);
}
