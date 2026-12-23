//! Outside filter: keeps the raw profile segments that can be seen from outside the profile.
//!
//! The segments are listed in a grid tree whose cells are no larger than 0.2. Starting from a
//! corner cell, the empty cells reachable from the outside are flooded; every cell holding
//! segments that the flood reaches remembers the sides it was reached from. Such a cell is
//! split around any segment end inside it until no end remains, and from each reached side
//! the segments not hidden behind another one are kept.
//!
//! Sets the kernel orders by object address are ordered here by creation index.

use std::collections::{BTreeMap, BTreeSet};

type V2 = [f64; 2];

const CELL: f64 = 0.2;
const GAP: f64 = 1e-5;
const LEFT: u32 = 1;
const RIGHT: u32 = 2;
const BELOW: u32 = 4;
const ABOVE: u32 = 8;

/// One cell of the grid tree.
#[derive(Clone, Debug)]
pub struct Cell {
    /// Sides from which the outside reaches the cell.
    pub flags: u32,
    /// Child cells, column by column.
    pub children: Vec<usize>,
    /// Segments listed in the cell.
    pub pieces: Vec<usize>,
    /// Bounds.
    pub xmin: f64,
    /// Bounds.
    pub xmax: f64,
    /// Bounds.
    pub ymin: f64,
    /// Bounds.
    pub ymax: f64,
}

impl Cell {
    fn new(xmin: f64, xmax: f64, ymin: f64, ymax: f64) -> Self {
        Cell {
            flags: 0,
            children: Vec::new(),
            pieces: Vec::new(),
            xmin,
            xmax,
            ymin,
            ymax,
        }
    }

    fn code(&self, p: V2) -> u32 {
        let mut c = if self.xmin <= p[0] {
            if self.xmax < p[0] { RIGHT } else { 0 }
        } else {
            LEFT
        };
        if self.ymin <= p[1] {
            if self.ymax < p[1] {
                c |= ABOVE;
            }
        } else {
            c |= BELOW;
        }
        c
    }

    /// True when the segment `a b` meets the closed cell.
    #[must_use]
    pub fn touches(&self, a: V2, b: V2) -> bool {
        let ca = self.code(a);
        if ca == 0 {
            return true;
        }
        let cb = self.code(b);
        if cb == 0 {
            return true;
        }
        if ca & cb != 0 {
            return false;
        }
        let (x0, y0, x1, y1) = (a[0], a[1], b[0], b[1]);
        let (xmin, xmax, ymin, ymax) = (self.xmin, self.xmax, self.ymin, self.ymax);
        let y_at = |x: f64| ((x - x0) / (x1 - x0)) * (y1 - y0) + y0;
        let x_at = |y: f64| ((y - y0) / (y1 - y0)) * (x1 - x0) + x0;
        // Crossing of a vertical edge at height `y`: inside the edge, or passing above it from
        // a point below, or below it from a point above.
        let vertical = |y: f64| {
            if ymin <= y {
                y <= ymax || ca == BELOW || cb == BELOW
            } else {
                ca == ABOVE || cb == ABOVE
            }
        };
        let horizontal = |x: f64| {
            if x < xmin {
                ca == RIGHT || cb == RIGHT
            } else {
                x <= xmax || ca == LEFT || cb == LEFT
            }
        };
        match ca | cb {
            3 | 12 => true,
            5 | 9 | 13 => vertical(y_at(xmin)),
            6 | 10 | 14 => vertical(y_at(xmax)),
            7 => horizontal(x_at(ymin)),
            11 => horizontal(x_at(ymax)),
            15 => {
                let edge = if ca == 9 || cb == 9 { xmax } else { xmin };
                let y = y_at(edge);
                (ymin <= y && y <= ymax) || horizontal(x_at(ymin))
            }
            _ => false,
        }
    }
}

fn round_half(x: f64) -> i32 {
    (if x < 0.0 {
        (x - 0.5).ceil()
    } else {
        (x + 0.5).floor()
    }) as i32
}

/// The outside filter over a set of raw segments.
#[derive(Clone, Debug)]
pub struct OutsideFilter {
    /// The segments, in insertion order.
    pub pieces: Vec<(V2, V2)>,
    /// The cells; the root is cell 0.
    pub cells: Vec<Cell>,
}

impl OutsideFilter {
    /// A filter over the box `[minx, maxx] x [miny, maxy]`, widened by a margin.
    #[must_use]
    pub fn new(minx: f64, maxx: f64, miny: f64, maxy: f64) -> Self {
        OutsideFilter {
            pieces: Vec::new(),
            cells: vec![Cell::new(
                (minx - CELL) - GAP,
                maxx + CELL + GAP,
                (miny - CELL) - GAP,
                (maxy + CELL) + GAP,
            )],
        }
    }

    /// Split a leaf larger than the cell size into a grid of slightly overlapping children;
    /// true when `c` stays a leaf.
    pub fn subdivide(&mut self, c: usize) -> bool {
        if self.cells[c].children.is_empty() {
            let cell = &self.cells[c];
            let (w, h) = (cell.xmax - cell.xmin, cell.ymax - cell.ymin);
            let m = if h <= w { w } else { h };
            if CELL < m {
                let (nx, ny) = if h <= w {
                    let n = round_half((w + w) / h);
                    if n < 4 {
                        (n, 2)
                    } else {
                        (round_half(w / h), 1)
                    }
                } else {
                    let n = round_half((h + h) / w);
                    if n < 4 {
                        (2, n)
                    } else {
                        (1, round_half(h / w))
                    }
                };
                let (xmin, xmax, ymin, ymax) = (cell.xmin, cell.xmax, cell.ymin, cell.ymax);
                let mut x0 = xmin;
                for i in 1..=nx {
                    let x1 = if i == nx {
                        xmax
                    } else {
                        (f64::from(i) * w) / f64::from(nx) + xmin + GAP
                    };
                    let mut y0 = ymin;
                    for j in 1..=ny {
                        let y1 = if j == ny {
                            ymax
                        } else {
                            (f64::from(j) * h) / f64::from(ny) + ymin + GAP
                        };
                        let k = self.cells.len();
                        self.cells.push(Cell::new(x0, x1, y0, y1));
                        self.cells[c].children.push(k);
                        y0 = y1 - GAP * 2.0;
                    }
                    x0 = x1 - GAP * 2.0;
                }
            }
        }
        self.cells[c].children.is_empty()
    }

    fn insert_into(&mut self, c: usize, piece: usize) {
        let (a, b) = self.pieces[piece];
        if !self.cells[c].touches(a, b) {
            return;
        }
        if self.subdivide(c) {
            self.cells[c].pieces.push(piece);
        } else {
            for k in self.cells[c].children.clone() {
                self.insert_into(k, piece);
            }
        }
    }

    /// Add the segment `a b`.
    pub fn insert(&mut self, a: V2, b: V2) {
        let piece = self.pieces.len();
        self.pieces.push((a, b));
        self.insert_into(0, piece);
    }

    /// Mark and queue the leaves under `c` that share more than a sliver of `edge` with it.
    fn neighbours(&mut self, c: usize, queue: &mut BTreeSet<usize>, edge: (V2, V2), flag: u32) {
        let (p, q) = edge;
        if !self.cells[c].touches(p, q) {
            return;
        }
        if !self.cells[c].children.is_empty() {
            for k in self.cells[c].children.clone() {
                self.neighbours(k, queue, edge, flag);
            }
            return;
        }
        let cell = &self.cells[c];
        let (hi, lo, e1, e0) = match flag {
            LEFT | RIGHT => (cell.ymax, cell.ymin, q[1], p[1]),
            BELOW | ABOVE => (cell.xmax, cell.xmin, q[0], p[0]),
            _ => {
                queue.insert(c);
                return;
            }
        };
        let ov = if e1 <= e0 {
            let top = if hi <= e0 { hi } else { e0 };
            let bottom = if e1 <= lo { lo } else { e1 };
            top - bottom
        } else {
            let top = if hi <= e1 { hi } else { e1 };
            let bottom = if e0 <= lo { lo } else { e0 };
            top - bottom
        };
        if GAP * 2.1 < ov {
            self.cells[c].flags |= flag;
            queue.insert(c);
        }
    }

    /// List `pieces` into cell `c`, refining it as needed.
    fn fill(&mut self, c: usize, pieces: &[usize]) {
        for &piece in pieces {
            let (a, b) = self.pieces[piece];
            if self.cells[c].touches(a, b) {
                if self.subdivide(c) {
                    self.cells[c].pieces.push(piece);
                } else {
                    for k in self.cells[c].children.clone() {
                        self.insert_into(k, piece);
                    }
                }
            }
        }
    }

    /// Split leaf `c` into strips that leave out a thin band around `p` on the reached sides.
    fn split(&mut self, c: usize, p: V2) {
        let cell = self.cells[c].clone();
        let add = |fs: &mut Self, flags: u32, b: (f64, f64, f64, f64)| {
            let k = fs.cells.len();
            let mut n = Cell::new(b.0, b.1, b.2, b.3);
            n.flags = flags;
            fs.cells.push(n);
            fs.fill(k, &cell.pieces);
            fs.cells[c].children.push(k);
        };
        let f = cell.flags & (BELOW | ABOVE);
        if f != 0 {
            let x = GAP + p[0];
            if x < cell.xmax {
                add(self, f, (x, cell.xmax, cell.ymin, cell.ymax));
            }
            let x = p[0] - GAP;
            if cell.xmin < x {
                add(self, f, (cell.xmin, x, cell.ymin, cell.ymax));
            }
        }
        let f = cell.flags & (LEFT | RIGHT);
        if f != 0 {
            let y = p[1] - GAP;
            if cell.ymin < y {
                add(self, f, (cell.xmin, cell.xmax, cell.ymin, y));
            }
            let y = GAP + p[1];
            if y < cell.ymax {
                add(self, f, (cell.xmin, cell.xmax, y, cell.ymax));
            }
        }
        self.cells[c].pieces.clear();
        self.cells[c].flags = 0;
    }

    /// From one reached side of leaf `c`, keep the segments not hidden behind another.
    fn sweep(&self, c: usize, out: &mut BTreeSet<usize>, side: u32) {
        let eps = GAP * 0.1;
        let cell = &self.cells[c];
        let along_y = side == LEFT || side == RIGHT;
        let (lo, hi) = if along_y {
            (cell.ymin, cell.ymax)
        } else {
            (cell.xmin, cell.xmax)
        };
        let near = side == LEFT || side == BELOW;
        let key = |t: f64, (a, b): (V2, V2)| {
            if along_y {
                ((t - a[1]) / (b[1] - a[1])) * (b[0] - a[0]) + a[0]
            } else {
                ((t - a[0]) / (b[0] - a[0])) * (b[1] - a[1]) + a[1]
            }
        };
        let front = |k: (f64, f64), e: (f64, f64)| {
            if near {
                e.0 - eps > k.0 || e.1 - eps > k.1
            } else {
                k.0 - eps > e.0 || k.1 - eps > e.1
            }
        };
        let hides = |k: (f64, f64), e: (f64, f64)| {
            if near {
                eps + e.0 > k.0 && eps + e.1 > k.1
            } else {
                eps + k.0 > e.0 && eps + k.1 > e.1
            }
        };
        let mut kept: BTreeMap<usize, (f64, f64)> = BTreeMap::new();
        for &piece in &cell.pieces {
            let seg = self.pieces[piece];
            let k = (key(lo, seg), key(hi, seg));
            if kept.is_empty() {
                kept.entry(piece).or_insert(k);
                continue;
            }
            if out.contains(&piece) || kept.values().any(|&e| front(k, e)) {
                let gone: Vec<usize> = kept
                    .iter()
                    .filter(|&(_, &e)| hides(k, e))
                    .map(|(&p, _)| p)
                    .collect();
                for g in gone {
                    kept.remove(&g);
                }
                kept.entry(piece).or_insert(k);
            }
        }
        out.extend(kept.keys());
    }

    /// Keep what can be seen of leaf `c` from its reached sides.
    fn emit(&mut self, c: usize, out: &mut BTreeSet<usize>) {
        let pieces = self.cells[c].pieces.clone();
        for piece in pieces {
            let (a, b) = self.pieces[piece];
            for p in [a, b] {
                if self.cells[c].code(p) == 0 {
                    self.split(c, p);
                    for k in self.cells[c].children.clone() {
                        if self.cells[k].flags != 0 {
                            self.emit(k, out);
                        }
                    }
                    return;
                }
            }
        }
        let flags = self.cells[c].flags;
        for side in [LEFT, RIGHT, BELOW, ABOVE] {
            if flags & side != 0 {
                self.sweep(c, out, side);
            }
        }
    }

    /// Flood the outside from the first corner leaf and return the visible segments.
    #[must_use]
    pub fn process(&mut self) -> Vec<usize> {
        let mut start = 0;
        while let Some(&k) = self.cells[start].children.first() {
            start = k;
        }
        let mut queue = BTreeSet::from([start]);
        let mut visited = BTreeSet::new();
        let mut boundary = BTreeSet::new();
        while let Some(c) = queue.pop_first() {
            if !self.cells[c].pieces.is_empty() {
                boundary.insert(c);
            } else if visited.insert(c) {
                let cell = &self.cells[c];
                let (x0, x1, y0, y1) = (cell.xmin, cell.xmax, cell.ymin, cell.ymax);
                self.neighbours(0, &mut queue, ([x0, y0], [x0, y1]), RIGHT);
                self.neighbours(0, &mut queue, ([x0, y1], [x1, y1]), BELOW);
                self.neighbours(0, &mut queue, ([x1, y1], [x1, y0]), LEFT);
                self.neighbours(0, &mut queue, ([x1, y0], [x0, y0]), ABOVE);
            }
        }
        let mut out = BTreeSet::new();
        for c in boundary {
            self.emit(c, &mut out);
        }
        out.into_iter().collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_segment_hidden_inside_a_square_is_filtered_out() {
        let sq = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let mut f = OutsideFilter::new(0.0, 1.0, 0.0, 1.0);
        for i in 0..4 {
            f.insert(sq[i], sq[(i + 1) % 4]);
        }
        f.insert([0.4, 0.45], [0.6, 0.55]);
        assert_eq!(f.process(), vec![0, 1, 2, 3]);
    }
}
