//! The grip walk: the knot walk that starts at one grip of a vertex.
//!
//! A vertex with extra grips (its grip group) lays them out sector by
//! sector round its ring. Sector `s` sits between ring positions `s` and
//! `s + 1` and holds the grips `a` rows out along position `s` (1 to
//! `rows[s]`) and `b` rows out along `s + 1` (0 to `rows[s + 1]`), `b` by
//! `b` and `a` by `a`. Offsets `(s, a, b)` name a grip inside the group;
//! `(0, 0, 0)` is the vertex's position grip.
//!
//! A [`GripWalker`] carries the offsets of the grip it has reached inside
//! the group of the vertex it stands at, and a [`Walker`] for the walk
//! across the surface. Each step either moves one row inside the group,
//! a zero span, or steps the surface walker on and enters the group of
//! the vertex it arrives at.

use std::collections::BTreeMap;

use crate::tsm::{TsmSurface, VertexDirection};
use crate::walker::{AT_VERTEX, Links, Walker};

/// The ring position of a vertex's orienting link, by turn index.
const RING_BASE: [i32; 4] = [0, 3, 2, 1];

/// `x mod n`, non-negative; 0 when `n` is 0.
fn wrap(x: i32, n: i32) -> i32 {
    if n == 0 { 0 } else { x.rem_euclid(n) }
}

/// One vertex's grip group.
#[derive(Clone, Debug)]
struct Group {
    /// The rows along each ring position.
    rows: Vec<i32>,
    /// The start of each sector's block in `cells`.
    starts: Vec<usize>,
    /// The grips of the sectors, block by block.
    cells: Vec<i32>,
}

impl Group {
    fn new(rows: &[u32], cells: &[i32]) -> Self {
        let rows: Vec<i32> = rows.iter().map(|&r| r as i32).collect();
        let n = rows.len();
        let mut starts = Vec::with_capacity(n);
        let mut at = 0usize;
        for k in 0..n {
            starts.push(at);
            let size = rows[k].max(0) as usize * (rows[(k + 1) % n].max(0) as usize + 1);
            at += size;
        }
        Group {
            rows,
            starts,
            cells: cells.to_vec(),
        }
    }

    fn n(&self) -> i32 {
        self.rows.len() as i32
    }

    fn row(&self, k: i32) -> i32 {
        usize::try_from(k)
            .ok()
            .and_then(|k| self.rows.get(k).copied())
            .unwrap_or(0)
    }

    /// The grip `a0 + 1` rows along `k` and `b` along `k + 1`.
    fn cell(&self, k: i32, a0: i32, b: i32) -> i32 {
        let Ok(ku) = usize::try_from(k) else {
            return -1;
        };
        let Some(&start) = self.starts.get(ku) else {
            return -1;
        };
        let index = start as i64 + i64::from(b) * i64::from(self.row(k)) + i64::from(a0);
        usize::try_from(index)
            .ok()
            .and_then(|i| self.cells.get(i).copied())
            .unwrap_or(-1)
    }

    /// The last grip of sector `k`'s block.
    fn last_cell(&self, k: i32) -> i32 {
        let rows = self.row(k);
        let next = self.row(wrap(k + 1, self.n())) + 1;
        let Ok(ku) = usize::try_from(k) else {
            return -1;
        };
        let Some(&start) = self.starts.get(ku) else {
            return -1;
        };
        let index = start as i64 + i64::from(rows) * i64::from(next) - 1;
        usize::try_from(index)
            .ok()
            .and_then(|i| self.cells.get(i).copied())
            .unwrap_or(-1)
    }
}

/// The grip groups of a surface, over its link structure.
pub(crate) struct Groups<'s> {
    links: Links<'s>,
    /// Whether the surface has a grip map at all.
    table: bool,
    /// Per grip record, its owning vertex (`-1` for none).
    owners: Vec<i32>,
    /// Per vertex, its position grip.
    position_grips: BTreeMap<i32, i32>,
    /// Per vertex with extra grips, its group.
    groups: BTreeMap<i32, Group>,
}

impl<'s> Groups<'s> {
    pub(crate) fn new(surface: &'s TsmSurface) -> Self {
        let links = Links::new(surface);
        let Some(map) = &surface.grip_map else {
            return Groups {
                links,
                table: false,
                owners: Vec::new(),
                position_grips: BTreeMap::new(),
                groups: BTreeMap::new(),
            };
        };
        let mut owners = Vec::with_capacity(map.owners.len());
        let mut position_grips = BTreeMap::new();
        for (g, owner) in map.owners.iter().enumerate() {
            match owner {
                Some((v, is_position)) => {
                    owners.push(*v);
                    if *is_position {
                        position_grips.insert(*v, g as i32);
                    }
                }
                None => owners.push(-1),
            }
        }
        let groups = map
            .layouts
            .iter()
            .filter(|(_, (rows, _))| !rows.is_empty())
            .map(|(&v, (rows, cells))| (v, Group::new(rows, cells)))
            .collect();
        Groups {
            links,
            table: true,
            owners,
            position_grips,
            groups,
        }
    }

    pub(crate) fn links(&self) -> &Links<'s> {
        &self.links
    }

    /// The vertex owning a grip, `-1` for none.
    pub(crate) fn owner(&self, grip: i32) -> i32 {
        if grip == -1 {
            return -1;
        }
        if !self.table {
            return grip;
        }
        usize::try_from(grip)
            .ok()
            .and_then(|g| self.owners.get(g).copied())
            .unwrap_or(-1)
    }

    /// A vertex's position grip, `-1` for none.
    pub(crate) fn position_grip(&self, vertex: i32) -> i32 {
        if vertex == -1 {
            return -1;
        }
        if !self.table {
            return vertex;
        }
        self.position_grips.get(&vertex).copied().unwrap_or(-1)
    }

    /// Whether a grip is its owner's position grip.
    pub(crate) fn is_position(&self, grip: i32) -> bool {
        let owner = self.owner(grip);
        owner != -1 && self.position_grip(owner) == grip
    }

    fn group(&self, vertex: i32) -> Option<&Group> {
        self.groups.get(&vertex)
    }

    /// Every grip of a vertex in the kernel's iteration order: the group's
    /// grips block by block, then the position grip.
    pub(crate) fn grips_of(&self, vertex: i32) -> Vec<i32> {
        let mut out: Vec<i32> = self
            .group(vertex)
            .map(|g| g.cells.iter().copied().filter(|&c| c != -1).collect())
            .unwrap_or_default();
        let position = self.position_grip(vertex);
        if position != -1 {
            out.push(position);
        }
        out
    }

    /// Whether a vertex has extra grips.
    pub(crate) fn has_group(&self, vertex: i32) -> bool {
        self.group(vertex).is_some_and(|g| g.n() != 0)
    }

    /// The number of grips along ring position `k`, the vertex's own
    /// included: 1 without a group.
    pub(crate) fn line_count(&self, vertex: i32, k: i32) -> i32 {
        match self.group(vertex) {
            Some(g) if g.n() != 0 => {
                let n = self.links.positions(vertex);
                g.row(wrap(k, n)) + 1
            }
            _ => 1,
        }
    }

    /// The number of grips across the line at ring position `k`: those
    /// along `k + 1`, or 1 when sector `k` is cut short (its last grip
    /// missing).
    pub(crate) fn cross_count(&self, vertex: i32, k: i32) -> i32 {
        let Some(g) = self.group(vertex).filter(|g| g.n() != 0) else {
            return 1;
        };
        let k = wrap(k, self.links.positions(vertex));
        let mut c = g.row(wrap(k + 1, g.n())) + 1;
        if g.row(k) > 0 && g.last_cell(k) == -1 {
            c = 1;
        }
        c
    }

    /// The grip at offsets `(s, a, b)` of a vertex's group, `-1` for none.
    pub(crate) fn grip_at(&self, vertex: i32, s: i32, a: i32, b: i32) -> i32 {
        if a < 0 || b < 0 {
            return -1;
        }
        if a == 0 && b == 0 {
            return self.position_grip(vertex);
        }
        let Some(g) = self.group(vertex).filter(|g| g.n() != 0) else {
            return -1;
        };
        let s_next = wrap(s + 1, g.n());
        if a < self.line_count(vertex, s) && b < self.line_count(vertex, s_next) {
            if a != 0 {
                return g.cell(s, a - 1, b);
            }
            return g.cell(s_next, b - 1, 0);
        }
        -1
    }

    /// Whether offsets `(s, a, b)` lie inside a vertex's group.
    pub(crate) fn grip_exists(&self, vertex: i32, s: i32, a: i32, b: i32) -> bool {
        if a < 0 || b < 0 {
            return false;
        }
        let Some(g) = self.group(vertex).filter(|g| g.n() != 0) else {
            return a == 0 && b == 0;
        };
        (0..g.n()).contains(&s) && a - 1 < g.row(s) && b < g.row(wrap(s + 1, g.n())) + 1
    }

    /// The offsets `(s, a, b)` of a grip in its owner's group.
    pub(crate) fn offsets_of(&self, grip: i32) -> (i32, i32, i32) {
        let owner = self.owner(grip);
        if self.position_grip(owner) == grip {
            return (0, 0, 0);
        }
        let Some(g) = self.group(owner).filter(|g| g.n() != 0) else {
            return (0, 0, 0);
        };
        for k in 0..g.n() {
            let rows = g.row(k);
            let next = g.row(wrap(k + 1, g.n())) + 1;
            for a0 in 0..rows {
                for b in 0..next {
                    if g.cell(k, a0, b) == grip {
                        return (k, a0 + 1, b);
                    }
                }
            }
        }
        (0, 0, 0)
    }

    /// The number of grips a walk passes along ring position `pos` of a
    /// vertex: with `real` set and `pos` a link of the vertex, the grips
    /// either side of the line (one more where an end-condition span of 0
    /// meets a single grip line); otherwise the grips across the line.
    pub(crate) fn grips_along(&self, vertex: i32, pos: i32, real: bool) -> i32 {
        if !self.has_group(vertex) {
            return 1;
        }
        let n = self.links.positions(vertex);
        if real && let Some(&(link, _)) = self.links.ring(vertex).iter().find(|&&(_, p)| p == pos) {
            let before = wrap(pos - 1, n);
            let after = wrap(pos + 1, n);
            let c = self.line_count(vertex, before) - 1 + self.line_count(vertex, after);
            let edge = self.links.edge(link);
            let surface = self.links.surface();
            if surface.end_condition_records.get(&edge) == Some(&0.0) {
                let q = if self.links.face(link) != -1 {
                    before
                } else {
                    after
                };
                if self.line_count(vertex, q) == 1 {
                    return c + 1;
                }
            }
            return c;
        }
        let mut c = self.cross_count(vertex, pos);
        let rec_n = self.group(vertex).map_or(0, Group::n);
        let before = wrap(pos - 1, rec_n);
        if self.cross_count(vertex, before) == self.line_count(vertex, pos) {
            c += self.line_count(vertex, before) - 1;
        }
        c
    }

    /// The fewer of [`Groups::grips_along`] at either end of an edge.
    pub(crate) fn edge_grips(&self, edge: i32, real: bool) -> i32 {
        let Some((first, _)) = usize::try_from(edge)
            .ok()
            .and_then(|e| self.links.surface().edges.get(e).copied().flatten())
        else {
            return 1;
        };
        let end = |link: i32| {
            self.grips_along(
                self.links.vertex(link),
                self.links.ring_position(link),
                real,
            )
        };
        let a = end(first) as u32;
        let b = end(self.links.opp(first)) as u32;
        a.min(b) as i32
    }

    /// Whether ring position `pos` of a vertex is a virtual position past
    /// a border link.
    pub(crate) fn past_border(&self, vertex: i32, pos: i32) -> bool {
        let n = self.links.positions(vertex);
        let mut found = None;
        for (link, p) in self.links.ring(vertex) {
            let span = 1 + self.links.turn_flags(link);
            if (0..span).any(|d| wrap(p + d, n) == pos) {
                found = Some((link, p));
                break;
            }
        }
        match found {
            Some((link, p)) => self.links.face(link) == -1 && p != pos,
            None => false,
        }
    }

    /// Whether a vertex has a direction (it is not cut out of the walk).
    fn directed(&self, vertex: i32) -> bool {
        self.links.vertex_record(vertex).1 != VertexDirection::Invalid
    }
}

/// Offsets `(s, a, b)` in sector form: `a > 0` or `a = b = 0`.
pub(crate) fn sector_form(s: i32, a: i32, b: i32, n: i32) -> (i32, i32, i32) {
    if a == 0 && b == 0 {
        return (0, 0, 0);
    }
    if a < 0 && b < 0 {
        if n != 4 {
            return (0, 0, -1);
        }
        return ((s + 2).rem_euclid(4), -a, -b);
    }
    if b < 0 {
        if n == 0 {
            return (0, -b, a);
        }
        return (wrap(s - 1, n), -b, a);
    }
    if a > 0 {
        return (s, a, b);
    }
    if b == 0 {
        return (wrap(s + 2, n), -a, 0);
    }
    (wrap(s + 1, n), b, -a)
}

/// A walk of the line of grips at ring position `s` of a vertex, row
/// `row` out: the grips of sector `s − 1` along it, then those of sector
/// `s` across it.
pub(crate) struct GripLine {
    vertex: i32,
    s: i32,
    backwards: bool,
    column: i32,
    row: i32,
    pub(crate) lo: i32,
    pub(crate) hi: i32,
    /// The row the line keeps to: its own, or 0 at a vertex without a
    /// grip group.
    band: i32,
}

impl GripLine {
    pub(crate) fn new(groups: &Groups<'_>, vertex: i32, s: i32, backwards: bool) -> Self {
        let row = groups.line_count(vertex, s) - 1;
        let mut line = Self::bounded(groups, vertex, s, row, backwards);
        line.column = if backwards { line.hi } else { line.lo };
        line
    }

    /// The line at ring position `s` through a given cell: row `row` out,
    /// standing at column `column`.
    pub(crate) fn at_cell(
        groups: &Groups<'_>,
        vertex: i32,
        s: i32,
        column: i32,
        row: i32,
        backwards: bool,
    ) -> Self {
        let mut line = Self::bounded(groups, vertex, s, row, backwards);
        line.row = row;
        line.column = column;
        line
    }

    /// The current column.
    pub(crate) fn column(&self) -> i32 {
        self.column
    }

    /// The current row.
    pub(crate) fn row(&self) -> i32 {
        self.row
    }

    /// The grip the line stands on, `-1` for none.
    pub(crate) fn current(&self, groups: &Groups<'_>) -> i32 {
        self.grip(groups)
    }

    /// The offsets of the cell the line stands on, in sector form.
    pub(crate) fn cell_offsets(&self, groups: &Groups<'_>) -> (i32, i32, i32) {
        self.offsets(groups)
    }

    /// Moves along the line's own row, once past its end when it runs out.
    pub(crate) fn step(&mut self, groups: &Groups<'_>) {
        self.next(groups, self.band, self.band);
    }

    /// Whether the line has run out of its row.
    pub(crate) fn is_past(&self) -> bool {
        !self.in_range(self.band, self.band)
    }

    fn bounded(groups: &Groups<'_>, vertex: i32, s: i32, row: i32, backwards: bool) -> Self {
        let mut line = GripLine {
            vertex,
            s,
            backwards,
            column: 0,
            row,
            lo: 0,
            hi: 0,
            band: row,
        };
        if let Some(g) = groups.group(vertex).filter(|g| g.n() != 0) {
            let n = groups.links.positions(vertex);
            let before = wrap(s - 1, n);
            line.lo = if row != 0 && g.row(s) >= 1 && g.last_cell(s) == -1 {
                0
            } else {
                1 - groups.line_count(vertex, wrap(s + 1, n))
            };
            line.hi = if row != 0 && g.row(before) > 0 && g.last_cell(before) == -1 {
                0
            } else {
                groups.line_count(vertex, before) - 1
            };
        } else {
            line.row = 0;
            line.band = 0;
        }
        line.column = if backwards { line.hi } else { line.lo };
        line
    }

    fn in_range(&self, rowmin: i32, rowmax: i32) -> bool {
        self.row <= rowmax && self.row >= rowmin
    }

    fn grip(&self, groups: &Groups<'_>) -> i32 {
        if self.column < 1 {
            groups.grip_at(self.vertex, self.s, self.row, -self.column)
        } else {
            let n = groups.links.positions(self.vertex);
            groups.grip_at(self.vertex, wrap(self.s - 1, n), self.column, self.row)
        }
    }

    /// Moves to the next grip on the line, or once past its end.
    fn next(&mut self, groups: &Groups<'_>, rowmin: i32, rowmax: i32) {
        loop {
            if self.backwards {
                self.column -= 1;
                if self.column < self.lo {
                    self.column = self.hi;
                    self.row -= 1;
                }
            } else {
                self.column += 1;
                if self.column > self.hi {
                    self.column = self.lo;
                    self.row -= 1;
                }
            }
            if !self.in_range(rowmin, rowmax) || self.grip(groups) != -1 {
                return;
            }
        }
    }

    fn offsets(&self, groups: &Groups<'_>) -> (i32, i32, i32) {
        match groups.group(self.vertex).filter(|g| g.n() != 0) {
            Some(g) => sector_form(self.s, self.row, -self.column, g.n()),
            None => (0, 0, 0),
        }
    }
}

/// A grip walker.
#[derive(Clone, Debug)]
pub(crate) struct GripWalker {
    /// The sector of the grip reached.
    pub s: i32,
    /// Its rows along the sector's first position.
    pub a: i32,
    /// Its rows along the sector's second position.
    pub b: i32,
    /// The approach side the walk keeps (0 either).
    pub side: u8,
    /// Which side of the heading the offsets lie (0 neither, 1 or 2).
    pub side_mode: u8,
    /// The surface walker.
    pub inner: Walker,
    /// Whether the walk is still inside the group it started in.
    pub grouped: bool,
    /// The span of the last step.
    pub value: f64,
    cached_vertex: i32,
    cached_positions: i32,
}

impl GripWalker {
    /// A walker from `grip` heading towards the `k`-th ring direction.
    pub(crate) fn new(groups: &Groups<'_>, grip: i32, k: i32) -> Self {
        let (s, a, b) = groups.offsets_of(grip);
        let mut w = GripWalker {
            s,
            a,
            b,
            side: 0,
            side_mode: 0,
            inner: Walker::invalid(),
            grouped: true,
            value: 0.0,
            cached_vertex: -1,
            cached_positions: 0,
        };
        let v = groups.owner(grip);
        if !groups.directed(v) {
            return w;
        }
        let n = groups.links.positions(v);
        let (pos, mode) = if a == 0 && b == 0 {
            (k, 2)
        } else {
            match (k - s).rem_euclid(4) {
                0 => (s, 2),
                1 => (wrap(s + 1, n), 2),
                2 => (s, 0),
                _ => (wrap(s + 1, n), 0),
            }
        };
        w.start(groups, v, pos, mode);
        w
    }

    fn start(&mut self, groups: &Groups<'_>, v: i32, pos: i32, mode: u8) {
        let links = &groups.links;
        if !groups.directed(v) {
            self.inner = Walker::invalid();
            return;
        }
        let n = links.positions(v);
        let zero = self.s == 0 && self.a == 0 && self.b == 0;
        let after = match mode {
            0 => {
                self.inner = Walker::at_position(links, v, pos, 2, 0);
                self.side_mode = self.compute_side_mode(groups);
                self.head_straight(groups, v);
                return;
            }
            2 => {
                self.inner = Walker::at_position(links, v, pos, 0, 0);
                self.side_mode = self.compute_side_mode(groups);
                return;
            }
            1 => {
                let q = wrap(pos + 1, n);
                if !groups.past_border(v, q) && (wrap(self.s + 2, n) != q || zero) {
                    self.head_alongside(groups, v, q);
                    return;
                }
                wrap(pos - 1, n)
            }
            3 => {
                let q = wrap(pos - 1, n);
                if !groups.past_border(v, q) {
                    let beside = (wrap(self.s - 1, n) == q && self.b != 0)
                        || (wrap(self.s - 2, n) == q && self.b == 0);
                    if !beside || zero {
                        self.head_alongside(groups, v, q);
                        return;
                    }
                }
                wrap(pos + 1, n)
            }
            _ => return,
        };
        self.inner = Walker::at_position(links, v, after, 2, 0);
        self.side_mode = self.compute_side_mode(groups);
        if self.inner.valid && self.inner.more {
            return;
        }
        self.head_straight(groups, v);
    }

    fn head_alongside(&mut self, groups: &Groups<'_>, v: i32, q: i32) {
        self.inner = Walker::at_position(&groups.links, v, q, 0, 0);
        self.side_mode = self.compute_side_mode(groups);
    }

    fn head_straight(&mut self, groups: &Groups<'_>, v: i32) {
        let p = self.straight_position(groups);
        if p != -1 {
            self.inner = Walker::at_position(&groups.links, v, p, 0, 0);
        }
    }

    fn at_vertex(&self) -> bool {
        self.inner.valid && self.inner.param == AT_VERTEX
    }

    pub(crate) fn inner_vertex(&self, groups: &Groups<'_>) -> i32 {
        if self.at_vertex() {
            groups.links.vertex(self.inner.link)
        } else {
            -1
        }
    }

    fn refresh(&mut self, groups: &Groups<'_>) {
        if self.at_vertex() {
            let v = groups.links.vertex(self.inner.link);
            if v != self.cached_vertex {
                self.cached_vertex = v;
                self.cached_positions = groups.links.positions(v);
            }
        }
    }

    /// The ring positions round the vertex the walk stands at (4 off a
    /// vertex).
    fn ring_size(&mut self, groups: &Groups<'_>) -> i32 {
        if !self.at_vertex() {
            return 4;
        }
        self.refresh(groups);
        self.cached_positions
    }

    fn is_zero(&self) -> bool {
        self.s == 0 && self.a == 0 && self.b == 0
    }

    /// Which side of the heading the offsets lie; may drop the surface
    /// walker when they lie on neither.
    fn compute_side_mode(&mut self, groups: &Groups<'_>) -> u8 {
        let links = &groups.links;
        if self.is_zero() {
            return 0;
        }
        if self.inner.valid && self.inner.more {
            let p = self.inner.heading_position(links, 0);
            if self.s == p {
                return if self.b == 0 { 0 } else { 1 };
            }
            let n = self.ring_size(groups);
            if wrap(self.s - 1, n) == p && (self.b == 0 || n == 4) {
                return 1;
            }
            if wrap(self.s + 1, n) == p {
                return 2;
            }
            if n == 4 && wrap(self.s + 2, n) == p && self.b != 0 {
                return 2;
            }
            if self.b == 0 {
                if (n == 4 || self.side == 1) && wrap(self.s - 2, n) == p {
                    return 0;
                }
                if self.side == 2 && wrap(self.s + 2, n) == p {
                    return 0;
                }
            }
            self.inner = Walker::invalid();
            return 0;
        }
        let p = self.inner.heading_position(links, 2);
        if self.s == p && self.b == 0 {
            return 0;
        }
        let n = if self.at_vertex() {
            self.refresh(groups);
            self.cached_positions
        } else {
            4
        };
        if wrap(self.s + 1, n) == p {
            return 1;
        }
        if self.s == p {
            return 2;
        }
        let n = self.ring_size(groups);
        if wrap(self.s - 1, n) == p && self.b == 0 {
            return 2;
        }
        self.inner = Walker::invalid();
        0
    }

    /// The ring position straight on from the walk's vertex, `-1` for
    /// none.
    fn straight_position(&mut self, groups: &Groups<'_>) -> i32 {
        let links = &groups.links;
        if !self.at_vertex() {
            return -1;
        }
        let u = links.vertex(self.inner.link);
        if links.is_regular(u) || (self.inner.valid && self.inner.more) {
            return self.inner.heading_position(links, 0);
        }
        let p = self.inner.heading_position(links, 2);
        let r = if self.side_mode == 1 || (self.side_mode == 0 && self.side == 1) {
            wrap(p - 2, self.ring_size(groups))
        } else if self.side_mode == 2 || (self.side_mode == 0 && self.side == 2) {
            wrap(p + 2, self.ring_size(groups))
        } else {
            return -1;
        };
        if groups.past_border(u, r) { -1 } else { r }
    }

    /// The parameter direction (0 to 3) of the walk's heading turned by
    /// `r`, as seen from the grip reached.
    pub(crate) fn direction(&mut self, groups: &Groups<'_>, r: u8) -> i32 {
        let links = &groups.links;
        if !self.grouped || (self.a == 0 && self.b == 0) {
            return self.inner.heading_position(links, r);
        }
        self.refresh(groups);
        let n = self.cached_positions;
        let (c0, _, _) = sector_form(self.s, self.a, self.b, n);
        let d = if self.inner.valid && self.inner.more {
            let p = self.inner.heading_position(links, 0);
            if c0 == p {
                c0
            } else if c0 == wrap(p + 1, n) && self.side_mode != 2 {
                c0 - 1
            } else if c0 == wrap(p - 1, n) && self.side_mode != 1 {
                c0 + 1
            } else if c0 == wrap(p + 2, n) && self.side_mode != 2 {
                c0 - 2
            } else {
                c0 + 2
            }
        } else {
            let p = self.inner.heading_position(links, 2);
            if c0 == p {
                c0 + 2
            } else if c0 == wrap(p + 1, n) && self.side_mode != 1 {
                c0 + 1
            } else if c0 == wrap(p - 1, n) && self.side_mode != 2 {
                c0 - 1
            } else {
                c0
            }
        };
        (RING_BASE[usize::from(r & 3)] + d.rem_euclid(4)).rem_euclid(4)
    }

    /// The rows of the group still ahead of the walk along its heading:
    /// inside an edge, half the grips along it less the rows walked.
    pub(crate) fn rows_ahead(&mut self, groups: &Groups<'_>) -> i32 {
        if self.inner.valid && self.inner.param >= 0.0 {
            let edge = groups.links.edge(self.inner.link);
            return groups.edge_grips(edge, true) / 2 - self.a;
        }
        if self.a == 0 && self.b == 0 {
            return 0;
        }
        let r = self.direction(groups, 0);
        let (c0, c1, c2) = sector_form(self.s, self.a, self.b, self.cached_positions);
        if c0.rem_euclid(4) == r {
            c1
        } else if (c0 + 1).rem_euclid(4) == r {
            c2
        } else if (c0 + 2).rem_euclid(4) == r {
            -c1
        } else {
            -c2
        }
    }

    /// Which side of the heading the grip reached lies: negative on the
    /// left, positive on the right, 0 on the line.
    pub(crate) fn side_of_line(&mut self, groups: &Groups<'_>) -> i32 {
        if !(self.at_vertex() && self.grouped && (self.a != 0 || self.b != 0)) {
            return 0;
        }
        let r = self.direction(groups, 0);
        let (c0, c1, c2) = sector_form(self.s, self.a, self.b, self.cached_positions);
        if c0.rem_euclid(4) == r {
            -c2
        } else if (c0 + 1).rem_euclid(4) == r {
            c1
        } else if (c0 + 2).rem_euclid(4) == r {
            c2
        } else {
            -c1
        }
    }

    /// The grip at the walker's offsets, `-1` once it has left the group.
    pub(crate) fn grip_here(&self, groups: &Groups<'_>) -> i32 {
        if !self.grouped {
            return -1;
        }
        groups.grip_at(self.inner_vertex(groups), self.s, self.a, self.b)
    }

    /// One step of the walk; its span is left in [`GripWalker::value`].
    pub(crate) fn step(&mut self, groups: &Groups<'_>) {
        let links = &groups.links;
        self.value = 0.0;
        if self.at_vertex() && !groups.directed(links.vertex(self.inner.link)) {
            self.inner = Walker::invalid();
            return;
        }
        let id = self.grip_here(groups);
        let p = self.straight_position(groups);
        if self.at_vertex() {
            if self.a == 0 && self.b == 0 {
                if p == -1 {
                    let u = links.vertex(self.inner.link);
                    if groups.has_group(u) {
                        self.inner = Walker::invalid();
                        self.value = 0.0;
                        return;
                    }
                    if self.inner.valid {
                        self.inner.advance(links);
                    }
                    self.value = self.inner.value;
                    return;
                }
                self.s = p;
                self.a = 1;
                self.b = 0;
            } else if self.s == p {
                self.a += 1;
            } else if self.side_mode == 1 {
                if p != -1 && self.s != wrap(p + 1, self.ring_size(groups)) {
                    self.inner = Walker::invalid();
                } else {
                    self.b -= 1;
                }
            } else if self.side_mode == 2 {
                if p == -1 {
                    if self.b != 0 {
                        self.a -= 1;
                    } else {
                        self.b = 1;
                    }
                } else if self.s == wrap(p - 2, self.ring_size(groups)) {
                    self.a -= 1;
                } else if self.s == wrap(p - 1, self.ring_size(groups)) {
                    self.b += 1;
                } else {
                    self.inner = Walker::invalid();
                }
            } else if p == -1 {
                self.a -= 1;
            } else {
                let mut moved = false;
                if self.side == 1 || self.ring_size(groups) == 4 {
                    let n = self.ring_size(groups);
                    if wrap(p + 2, n) == self.s {
                        self.a -= 1;
                        moved = true;
                    }
                }
                if !moved && self.side == 2 {
                    let n = self.ring_size(groups);
                    if wrap(p - 2, n) == self.s {
                        self.a -= 1;
                        moved = true;
                    }
                }
                if !moved {
                    self.inner = Walker::invalid();
                }
            }
            if self.a < 0 {
                let n = self.ring_size_or_four(groups);
                let (a, b) = (self.b, -self.a);
                self.s = wrap(self.s + 1, n);
                self.a = a;
                self.b = b;
            } else if self.b < 0 {
                let n = self.ring_size_or_four(groups);
                let (a, b) = (-self.b, self.a);
                self.s = wrap(self.s - 1, n);
                self.a = a;
                self.b = b;
            }
            if groups.grip_exists(self.inner_vertex(groups), self.s, self.a, self.b) {
                return;
            }
        } else if self.a > 0 {
            self.a -= 1;
            return;
        }

        // Leaving the group: count the grips along the line the walk
        // leaves by, and the place of the one it left from.
        let mut passed = -1;
        let mut place = 0;
        if id != -1 && p != -1 {
            let u = self.inner_vertex(groups);
            passed = match groups.group(u).filter(|g| g.n() != 0) {
                Some(g) if groups.table => {
                    let c = groups.cross_count(u, p);
                    let before = wrap(p - 1, g.n());
                    if groups.cross_count(u, before) == groups.line_count(u, p) {
                        c - 1 + groups.line_count(u, before)
                    } else {
                        c
                    }
                }
                _ => 1,
            };
            let mut line = GripLine::new(groups, u, p, true);
            let (rowmin, rowmax) = (line.row, line.row);
            while line.in_range(rowmin, rowmax) && line.grip(groups) != id {
                line.next(groups, rowmin, rowmax);
                place += 1;
            }
        }
        if self.at_vertex() && !self.inner.more && p != -1 {
            let u = links.vertex(self.inner.link);
            self.inner = Walker::at_position(links, u, p, 0, 0);
        }
        if self.inner.valid {
            self.inner.advance(links);
        }
        let mut id = id;
        let mut across = -1;
        if id != -1 && self.at_vertex() {
            let u = links.vertex(self.inner.link);
            if groups.directed(u) {
                across = groups.grips_along(u, self.inner.heading_position(links, 2), false);
            } else {
                self.grouped = false;
                id = -1;
            }
        } else {
            self.grouped = false;
            id = -1;
        }
        self.value = self.inner.value;
        if !self.inner.valid {
            return;
        }
        if !self.at_vertex() {
            let edge = links.edge(self.inner.link);
            self.s = 0;
            self.a = groups.edge_grips(edge, false) - 1;
            self.b = 0;
            return;
        }
        let u = links.vertex(self.inner.link);
        if !groups.directed(u) {
            self.s = 0;
            self.a = 0;
            self.b = 0;
            self.side_mode = 0;
            return;
        }
        let q = self.inner.heading_position(links, 2);
        if id != -1 && passed == across {
            let mut line = GripLine::new(groups, u, q, false);
            let (rowmin, rowmax) = (line.row, line.row);
            for _ in 0..place {
                line.next(groups, rowmin, rowmax);
            }
            let (s, a, b) = line.offsets(groups);
            self.s = s;
            self.a = a;
            self.b = b;
        } else {
            self.grouped = false;
            if groups.has_group(u) {
                self.s = q;
                self.a = groups.line_count(u, q) - 1;
            } else {
                self.s = 0;
                self.a = 0;
            }
            self.b = 0;
        }
        let p2 = self.inner.heading_position(links, 2);
        self.side_mode = if self.is_zero() {
            0
        } else {
            let n = self.ring_size(groups);
            if wrap(p2 - 1, n) == self.s {
                1
            } else if (p2 == self.s && self.b > 0) || (wrap(p2 + 1, n) == self.s && self.b == 0) {
                2
            } else {
                0
            }
        };
        if self.inner.valid && self.inner.more {
            return;
        }
        let p3 = self.straight_position(groups);
        if p3 == -1 {
            return;
        }
        let u = self.inner_vertex(groups);
        self.inner = Walker::at_position(links, u, p3, 0, 0);
    }

    fn ring_size_or_four(&mut self, groups: &Groups<'_>) -> i32 {
        if self.at_vertex() {
            self.refresh(groups);
            self.cached_positions
        } else {
            4
        }
    }
}
