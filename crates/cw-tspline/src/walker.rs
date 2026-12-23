//! The walker of the knot-vector walk: a position on the surface's link
//! structure and a heading.
//!
//! A walker stands either at a vertex ([`AT_VERTEX`] parameter) or inside
//! an edge, `param` along its link from the link's origin. Its heading is
//! a link and a turn:
//!
//! * turn 0 heads along the link;
//! * turns 1 and 3 head into the virtual ring position just after or just
//!   before the link (a T-junction into a face, or the outside of a
//!   border);
//! * turn 2 has no heading (the walk is stuck), and turn [`NO_TURN`] marks
//!   a position not yet headed.
//!
//! The mode chooses which side a heading is approached from when it lands
//! on a virtual position: 0 either, 1 and 2 one side each.

use crate::face_frame::{FaceFrame, OPPOSITE_SIDE};
use crate::tsm::{TsmSurface, VertexDirection};

/// The parameter of a walker standing at a vertex.
pub(crate) const AT_VERTEX: f64 = -1.0;

/// The turn of a walker that has no heading yet.
pub(crate) const NO_TURN: u8 = 4;

/// The turn that heads from a vertex in parameter direction `d` relative
/// to the vertex's own direction `(d − own) mod 4`.
const TURN_OF_OFFSET: [u8; 4] = [0, 3, 2, 1];

/// The ring position of a vertex's orienting link, by vertex direction.
const RING_BASE: [i32; 6] = [0, 3, 2, 1, 0, 176];

/// A turn one position on.
const TURN_NEXT: [u8; 6] = [1, 2, 3, 0, 0, 1];
/// A turn one position back.
const TURN_PREV: [u8; 6] = [3, 0, 1, 2, 120, 147];

/// [`REVERSED_TURN`] widened to every turn value.
const REVERSED_TURN_WIDE: [u8; 6] = [2, 3, 0, 1, 5, 4];

/// The turn an edge walker keeps when it is headed by turn 2 or 3: it
/// reverses onto the opposite link.
const REVERSED_TURN: [u8; 4] = [2, 3, 0, 1];

/// A walker.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Walker {
    /// Whether the walker stands anywhere.
    pub valid: bool,
    /// The approach mode (0, 1 or 2).
    pub mode: u8,
    /// The heading link, `-1` for none.
    pub link: i32,
    /// [`AT_VERTEX`], or the distance along the link from its origin.
    pub param: f64,
    /// The turn.
    pub turn: u8,
    /// Whether the walk can go on past the next step.
    pub more: bool,
    /// The value of the last step.
    pub value: f64,
    /// Whether the cached neighbourhood is current.
    pub normalized: bool,
    /// The faces round the walker (see [`Walker::normalize`]).
    pub faces: [i32; 4],
    /// The links round the walker (see [`Walker::normalize`]).
    pub sides: [i32; 4],
}

/// The link structure a walker moves on.
pub(crate) struct Links<'s> {
    surface: &'s TsmSurface,
}

impl<'s> Links<'s> {
    pub(crate) fn new(surface: &'s TsmSurface) -> Self {
        Links { surface }
    }

    pub(crate) fn surface(&self) -> &'s TsmSurface {
        self.surface
    }

    /// A link's record; every cell `-1` for a link that does not exist.
    pub(crate) fn cells(&self, link: i32) -> [i32; 7] {
        usize::try_from(link)
            .ok()
            .and_then(|l| self.surface.links.get(l).copied().flatten())
            .unwrap_or([-1; 7])
    }

    pub(crate) fn prev(&self, link: i32) -> i32 {
        self.cells(link)[0]
    }

    pub(crate) fn next(&self, link: i32) -> i32 {
        self.cells(link)[1]
    }

    pub(crate) fn opp(&self, link: i32) -> i32 {
        self.cells(link)[2]
    }

    pub(crate) fn vertex(&self, link: i32) -> i32 {
        self.cells(link)[3]
    }

    pub(crate) fn face(&self, link: i32) -> i32 {
        self.cells(link)[4]
    }

    pub(crate) fn edge(&self, link: i32) -> i32 {
        self.cells(link)[5]
    }

    pub(crate) fn turn_flags(&self, link: i32) -> i32 {
        self.cells(link)[6] & 3
    }

    /// A link's edge interval.
    pub(crate) fn interval(&self, link: i32) -> f64 {
        usize::try_from(self.edge(link))
            .ok()
            .and_then(|e| self.surface.edges.get(e).copied().flatten())
            .map_or(0.0, |(_, interval)| interval)
    }

    /// An edge's end-condition interval; an edge without one reads as a
    /// zero span.
    pub(crate) fn end_condition(&self, edge: i32) -> f64 {
        self.surface
            .end_condition_records
            .get(&edge)
            .copied()
            .unwrap_or(0.0)
    }

    /// A vertex's orienting link and direction.
    pub(crate) fn vertex_record(&self, vertex: i32) -> (i32, VertexDirection) {
        usize::try_from(vertex)
            .ok()
            .and_then(|v| self.surface.vertices.get(v).copied().flatten())
            .unwrap_or((-1, VertexDirection::Invalid))
    }

    /// The number of ring positions of a vertex: each link leaving it and
    /// the virtual positions after it.
    pub(crate) fn positions(&self, vertex: i32) -> i32 {
        let (first, _) = self.vertex_record(vertex);
        if first < 0 {
            return 0;
        }
        let mut count = 0;
        let mut link = first;
        for _ in 0..self.surface.links.len() {
            count += 1 + self.turn_flags(link);
            link = self.opp(self.prev(link));
            if link == first {
                break;
            }
        }
        count
    }

    /// Whether a vertex has four ring positions and a parameter direction.
    pub(crate) fn is_regular(&self, vertex: i32) -> bool {
        self.positions(vertex) == 4 && self.vertex_record(vertex).1 != VertexDirection::Invalid
    }

    /// The link of an edge that leaves `vertex`, `-1` for none.
    pub(crate) fn edge_leaving(&self, edge: i32, vertex: i32) -> i32 {
        let Some((first, _)) = usize::try_from(edge)
            .ok()
            .and_then(|e| self.surface.edges.get(e).copied().flatten())
        else {
            return -1;
        };
        if first < 0 {
            return -1;
        }
        let mut link = first;
        loop {
            if self.vertex(link) == vertex {
                return link;
            }
            link = self.opp(link);
            if link == first {
                return -1;
            }
        }
    }

    /// The other end of an edge from `vertex`.
    pub(crate) fn edge_other_end(&self, edge: i32, vertex: i32) -> i32 {
        let link = self.edge_leaving(edge, vertex);
        if link == -1 {
            -1
        } else {
            self.vertex(self.opp(link))
        }
    }

    /// The ring position of a link round its origin, counted
    /// counter-clockwise from the vertex's orienting link, which sits at
    /// the position of the vertex's direction; `-1` for a vertex without a
    /// direction.
    pub(crate) fn ring_position(&self, link: i32) -> i32 {
        let vertex = self.vertex(link);
        let (orienting, direction) = self.vertex_record(vertex);
        if direction == VertexDirection::Invalid {
            return -1;
        }
        let mut p = RING_BASE[direction as usize];
        let mut x = link;
        while x != orienting {
            x = self.next(self.opp(x));
            p += 1 + self.turn_flags(x);
        }
        let n = self.positions(vertex);
        if n == 0 { 0 } else { p.rem_euclid(n) }
    }

    /// The real links of a vertex's ring with their positions, from the
    /// orienting link counter-clockwise.
    pub(crate) fn ring(&self, vertex: i32) -> Vec<(i32, i32)> {
        let (first, direction) = self.vertex_record(vertex);
        let n = self.positions(vertex);
        if first < 0 || direction == VertexDirection::Invalid || n == 0 {
            return Vec::new();
        }
        let mut p = RING_BASE[direction as usize];
        if p >= n {
            p -= n;
        }
        let mut out = Vec::new();
        let mut link = first;
        loop {
            out.push((link, p));
            p = (p + 1 + self.turn_flags(link)) % n;
            link = self.opp(self.prev(link));
            if link == first || out.len() > self.surface.links.len() {
                return out;
            }
        }
    }
    /// The link of `link`'s edge that leaves `vertex`, `-1` for none.
    pub(crate) fn edge_link_from(&self, link: i32, vertex: i32) -> i32 {
        if self.vertex(link) == vertex {
            link
        } else if self.vertex(self.opp(link)) == vertex {
            self.opp(link)
        } else {
            -1
        }
    }
}

impl Walker {
    /// A walker that stands nowhere.
    pub(crate) fn invalid() -> Self {
        Walker {
            valid: false,
            mode: 0,
            link: -1,
            param: 0.0,
            turn: NO_TURN,
            more: true,
            value: 0.0,
            normalized: false,
            faces: [-1; 4],
            sides: [-1; 4],
        }
    }

    /// A walker at a vertex, heading in parameter direction `direction`
    /// (0 north, 1 east, 2 south, 3 west) relative to the vertex.
    pub(crate) fn at_vertex(links: &Links<'_>, vertex: i32, mode: u8, direction: u8) -> Self {
        let mut w = Walker {
            valid: true,
            mode,
            ..Walker::invalid()
        };
        let (orienting, own) = links.vertex_record(vertex);
        if own == VertexDirection::Invalid {
            w.valid = false;
            return w;
        }
        w.stand_at(links, vertex);
        let own = links.vertex_record(links.vertex(w.link)).1 as u8;
        let offset = (i32::from(direction) - i32::from(own) + 4).rem_euclid(4) as usize;
        w.set_heading(links, orienting, TURN_OF_OFFSET[offset]);
        w
    }

    /// Puts the walker at a vertex, on its orienting link, without a
    /// heading.
    pub(crate) fn stand_at(&mut self, links: &Links<'_>, vertex: i32) {
        self.link = links.vertex_record(vertex).0;
        self.param = AT_VERTEX;
        self.turn = NO_TURN;
    }

    fn invalidate(&mut self) {
        self.link = -1;
        self.turn = NO_TURN;
        self.valid = false;
        self.normalized = false;
    }

    /// Heads the walker `turn` ring positions round from `link`.
    pub(crate) fn set_heading(&mut self, links: &Links<'_>, link: i32, turn: u8) {
        self.normalized = false;
        let mut link = link;
        if self.valid && self.param == AT_VERTEX {
            let here = links.vertex(self.link);
            if links.vertex(link) != here {
                link = links.edge_link_from(link, here);
            }
        }
        if link == -1 {
            return;
        }
        self.more = true;
        if !self.valid || self.param != AT_VERTEX {
            if turn <= 1 {
                if links.vertex(link) != links.vertex(self.link) {
                    self.param = links.interval(link) - self.param;
                }
                self.link = link;
                self.turn = turn;
                if turn == 1 {
                    self.more = links.face(self.link) != -1;
                }
            } else {
                if links.vertex(links.opp(link)) != links.vertex(self.link) {
                    self.param = links.interval(link) - self.param;
                }
                self.link = links.opp(link);
                self.turn = REVERSED_TURN[usize::from(turn & 3)];
                if self.turn == 1 {
                    self.more = links.face(self.link) != -1;
                }
            }
            return;
        }
        let here = links.vertex(self.link);
        if links.vertex_record(here).1 == VertexDirection::Invalid {
            self.turn = 2;
            self.more = false;
            return;
        }
        let (ccw, mut remaining) = match turn {
            0 => {
                self.link = link;
                self.turn = 0;
                return;
            }
            1 => {
                let back = self.mode == 1;
                (!back, if back { 3 } else { 1 })
            }
            3 => {
                let back = self.mode == 2;
                (back, if back { 3 } else { 1 })
            }
            2 => {
                let origin = links.vertex(link);
                if self.mode == 1 || (self.mode == 0 && links.is_regular(origin)) {
                    (false, 2)
                } else if self.mode == 2 {
                    (true, 2)
                } else {
                    self.link = link;
                    self.turn = 2;
                    self.more = false;
                    return;
                }
            }
            _ => {
                self.invalidate();
                return;
            }
        };
        let mut current = link;
        let mut following;
        loop {
            let flags;
            if ccw {
                flags = links.turn_flags(current);
                following = links.opp(links.prev(current));
            } else {
                following = links.next(links.opp(current));
                flags = links.turn_flags(following);
            }
            remaining -= 1 + flags;
            if flags != 0 {
                if remaining == -1 {
                    if flags == 1 {
                        if ccw {
                            self.more = links.face(current) != -1;
                            self.link = current;
                            self.turn = 1;
                            return;
                        }
                        self.more = links.face(following) != -1;
                        if self.more && self.mode != 1 {
                            self.link = following;
                            self.turn = 1;
                        } else {
                            self.link = current;
                            self.turn = 3;
                        }
                        return;
                    }
                    if flags != 2 {
                        return;
                    }
                    let turn = if self.mode == 0 {
                        self.link = following;
                        u8::from(ccw) * 2 + 1
                    } else {
                        self.link = current;
                        2
                    };
                    self.finish_virtual(links, turn, ccw, current, following);
                    return;
                }
                if remaining == -2 {
                    self.link = current;
                    let turn = u8::from(!ccw) * 2 + 1;
                    self.finish_virtual(links, turn, ccw, current, following);
                    return;
                }
            }
            current = following;
            if remaining <= 0 {
                break;
            }
        }
        self.link = following;
        self.turn = 0;
    }

    /// Fills the neighbourhood of the walker: `sides[k]` is the link at the
    /// `k`-th position round from the heading (`-1` where that position is
    /// virtual or unknown) and `faces[k]` the face beside it. Kept until
    /// the walker moves.
    pub(crate) fn normalize(&mut self, links: &Links<'_>) {
        if self.normalized {
            return;
        }
        self.normalized = true;
        self.faces = [-1; 4];
        self.sides = [-1; 4];
        if !self.valid {
            return;
        }
        let at_vertex = self.param == AT_VERTEX;
        if at_vertex && links.vertex_record(links.vertex(self.link)).1 == VertexDirection::Invalid {
            return;
        }
        let cw = |x: i32| links.next(links.opp(x));
        let ccw = |x: i32| links.opp(links.prev(x));
        let fl = |x: i32| links.turn_flags(x);
        let f = |x: i32| links.face(x);
        let l = self.link;
        let (mode, more) = (self.mode, self.more);
        let (fa, si) = (&mut self.faces, &mut self.sides);
        match self.turn {
            3 => {
                si[3] = l;
                fa[2] = f(l);
                fa[3] = f(links.opp(l));
                match fl(l) {
                    0 => {
                        let l2 = ccw(l);
                        si[2] = l2;
                        fa[1] = f(l2);
                        if fl(l2) == 0 {
                            let l3 = ccw(l2);
                            si[1] = l3;
                            fa[0] = f(l3);
                            if mode == 2 && fl(l3) == 0 && more {
                                si[0] = ccw(l3);
                            }
                        } else {
                            if mode == 2 && fl(l2) == 1 && more {
                                si[0] = ccw(l2);
                            }
                            fa[0] = f(l2);
                        }
                    }
                    1 => {
                        fa[1] = f(l);
                        let l2 = ccw(l);
                        si[1] = l2;
                        fa[0] = f(l2);
                        if mode == 2 && fl(l2) == 0 && more {
                            si[0] = ccw(l2);
                        }
                    }
                    _ => {
                        fa[0] = f(l);
                        fa[1] = f(l);
                        if mode == 2 && more {
                            si[0] = ccw(l);
                        }
                    }
                }
            }
            2 => {
                si[2] = l;
                let c = cw(l);
                fa[1] = f(l);
                fa[2] = f(c);
                if fl(l) == 0 {
                    si[1] = ccw(l);
                    fa[0] = f(ccw(l));
                } else {
                    fa[0] = fa[1];
                }
                if fl(c) == 0 {
                    si[3] = c;
                    fa[3] = f(links.opp(c));
                } else {
                    fa[3] = fa[2];
                }
            }
            1 if at_vertex => {
                si[1] = l;
                fa[0] = f(l);
                let l2 = cw(l);
                fa[1] = f(l2);
                let close = |x: i32, fa: &mut [i32; 4], si: &mut [i32; 4]| {
                    si[3] = x;
                    fa[2] = f(x);
                    fa[3] = f(links.opp(x));
                    if mode == 1 && fl(cw(x)) == 0 && more {
                        si[0] = cw(x);
                    }
                };
                match fl(l2) {
                    0 => {
                        si[2] = l2;
                        let l3 = cw(l2);
                        if fl(l3) != 0 {
                            fa[2] = f(l3);
                            fa[3] = f(l3);
                            if mode == 1 && fl(l3) == 1 && more {
                                si[0] = l3;
                            }
                        } else {
                            close(l3, fa, si);
                        }
                    }
                    1 => close(l2, fa, si),
                    _ => {
                        fa[2] = f(l2);
                        fa[3] = f(l2);
                        if mode == 1 && more {
                            si[0] = l2;
                        }
                    }
                }
            }
            1 => {
                si[1] = l;
                si[3] = links.opp(l);
                fa[0] = f(l);
                fa[3] = f(l);
                fa[1] = f(links.opp(l));
                fa[2] = f(links.opp(l));
            }
            0 if !at_vertex => {
                fa[2] = f(l);
                fa[3] = f(l);
                fa[0] = f(links.opp(l));
                fa[1] = f(links.opp(l));
                si[0] = l;
                si[2] = links.opp(l);
            }
            0 if mode == 0 => {
                si[0] = l;
                fa[3] = f(l);
                let mut c = cw(l);
                fa[0] = f(c);
                let mut a = fl(l);
                let mut b = fl(c);
                let mut aa = ccw(l);
                if a == 0 {
                    si[3] = aa;
                    fa[2] = f(aa);
                    a = fl(aa) + 1;
                    aa = ccw(aa);
                } else {
                    fa[2] = fa[3];
                }
                if b == 0 {
                    si[1] = c;
                    c = cw(c);
                    fa[1] = f(c);
                    b = fl(c) + 1;
                } else {
                    fa[1] = fa[0];
                }
                if a == 1 && b == 1 && aa == c {
                    si[2] = aa;
                }
            }
            0 if mode == 1 => {
                let (mut link, mut sub) = (l, 0);
                for (fs, ss) in [(3, 0), (2, 3), (1, 2), (0, 1)] {
                    fa[fs] = f(link);
                    si[ss] = if sub == 0 { link } else { -1 };
                    if sub < fl(link) {
                        sub += 1;
                    } else {
                        link = ccw(link);
                        sub = 0;
                    }
                }
            }
            0 => {
                let (mut link, mut sub) = (l, 0);
                for k in 0..4 {
                    fa[k] = if sub == 0 {
                        f(links.opp(link))
                    } else {
                        f(link)
                    };
                    si[k] = if sub == 0 { link } else { -1 };
                    if sub > 0 {
                        sub -= 1;
                    } else {
                        link = cw(link);
                        sub = fl(link);
                    }
                }
            }
            _ => {}
        }
    }

    /// The ring position the heading points to, turned `r` positions.
    pub(crate) fn heading_position(&self, links: &Links<'_>, r: u8) -> i32 {
        let mut p = links.ring_position(self.link);
        if !self.valid || !self.more {
            match self.turn {
                1 => p -= 1,
                3 => p += 1,
                _ => {}
            }
            match r {
                1 => p += 1,
                3 => p -= 1,
                0 => {
                    p += if self.turn != 3 && self.mode != 1 {
                        2
                    } else {
                        -2
                    }
                }
                _ => {}
            }
        } else {
            match self.turn {
                1 => p += 1,
                3 => p -= 1,
                _ => {}
            }
            match r {
                1 => p -= 1,
                3 => p += 1,
                2 => {
                    p += if self.turn != 1 && self.mode != 2 {
                        2
                    } else {
                        -2
                    }
                }
                _ => {}
            }
        }
        let n = links.positions(links.vertex(self.link));
        if n == 0 { 0 } else { p.rem_euclid(n) }
    }

    /// Heads the walker at its vertex towards ring position `p` with turn
    /// `turn`, landing beside the nearest real link when `p` is virtual.
    pub(crate) fn head_at_position(&mut self, links: &Links<'_>, p: i32, turn: u8) {
        let vertex = links.vertex(self.link);
        let ring = links.ring(vertex);
        let n = links.positions(vertex);
        if ring.is_empty() || n == 0 {
            return;
        }
        let p = p.rem_euclid(n);
        let k = ring
            .iter()
            .position(|&(link, q)| {
                let f = links.turn_flags(link);
                q == p || (f >= 1 && (q + 1) % n == p) || (f >= 2 && (q + 2) % n == p)
            })
            .unwrap_or(0);
        let (a, pa) = ring[k];
        if pa == p {
            self.set_heading(links, a, turn);
            self.normalized = false;
            return;
        }
        let (b, pb) = ring[(k + 1) % ring.len()];
        let da = (p - pa).rem_euclid(n);
        let db = (pb - p).rem_euclid(n);
        match self.mode {
            0 => match turn {
                0 => {
                    if da == 1 {
                        self.set_heading(links, a, 1)
                    } else {
                        self.set_heading(links, b, 3)
                    }
                }
                1 => {
                    if db == 1 {
                        self.set_heading(links, b, 0)
                    } else {
                        self.set_heading(links, b, 3)
                    }
                }
                2 => {
                    if n != 4 {
                        if da == 1 {
                            self.set_heading(links, a, 1)
                        } else {
                            self.set_heading(links, b, 3)
                        }
                        self.more = false;
                        self.turn = REVERSED_TURN_WIDE[usize::from(self.turn)];
                    } else if da == 1 {
                        self.set_heading(links, a, 3)
                    } else {
                        self.set_heading(links, b, 1)
                    }
                }
                3 => {
                    if da == 1 {
                        self.set_heading(links, a, 0)
                    } else {
                        self.set_heading(links, a, 1)
                    }
                }
                _ => {
                    self.invalidate();
                }
            },
            mode => {
                let (link, d) = if mode == 1 { (b, db) } else { (a, da) };
                let turn = rotate_turn(turn, d, mode == 1);
                self.set_heading(links, link, turn);
            }
        }
        self.normalized = false;
    }

    /// Heads along `edge` from the walker's vertex with `turn`; does
    /// nothing inside an edge.
    pub(crate) fn head_along_edge(&mut self, links: &Links<'_>, edge: i32, turn: u8) {
        let vertex = if self.valid && self.param == AT_VERTEX {
            links.vertex(self.link)
        } else {
            -1
        };
        let link = links.edge_leaving(edge, vertex);
        self.set_heading(links, link, turn);
    }

    /// Heads from `vertex` along the walker's edge, with the turn reversed.
    pub(crate) fn head_from_vertex(&mut self, links: &Links<'_>, vertex: i32, turn: u8) {
        self.normalized = false;
        let link = links.edge_leaving(links.edge(self.link), vertex);
        self.set_heading(links, link, REVERSED_TURN_WIDE[usize::from(turn)]);
    }

    /// The vertex `k` positions round: inside an edge its end ahead or
    /// behind, at a vertex the far end of the side link; `-1` for none.
    pub(crate) fn vertex_toward(&mut self, links: &Links<'_>, k: u8) -> i32 {
        self.normalize(links);
        if !self.valid || self.param != AT_VERTEX {
            if self.turn == k {
                return links.vertex(links.next(self.link));
            }
            if self.turn == REVERSED_TURN_WIDE[usize::from(k)] {
                return links.vertex(self.link);
            }
            return -1;
        }
        let edge = self.side_edge(links, usize::from(k));
        if edge == -1 {
            return -1;
        }
        links.edge_other_end(edge, links.vertex(self.link))
    }

    /// The walker turned `r` positions round (1 left, 2 back, 3 right), with
    /// its value cleared.
    pub(crate) fn rotated(&self, links: &Links<'_>, r: u8) -> Walker {
        let mut probe = *self;
        let mut out = *self;
        out.value = 0.0;
        if r == 0 {
            return out;
        }
        if !self.valid || self.param != AT_VERTEX {
            let a = probe.vertex_toward(links, 0);
            let b = probe.vertex_toward(links, 1);
            let (v, t) = if a == -1 {
                (b, [0, 0, 3, 2][usize::from(r & 3)])
            } else {
                (a, [0, 3, 2, 1][usize::from(r & 3)])
            };
            if r <= 3 {
                out.head_from_vertex(links, v, t);
            }
            return out;
        }
        let s = probe.side_edge(links, usize::from(r & 3));
        if s != -1 {
            out.head_along_edge(links, s, 0);
            return out;
        }
        let pos = self.heading_position(links, r);
        let vertex = links.vertex(self.link);
        let n = links.positions(vertex);
        let ring = links.ring(vertex);
        let at = |q: i32| (pos + q).rem_euclid(n.max(1));
        match self.mode {
            1 => {
                for &(link, q) in &ring {
                    if q == at(1) {
                        out.head_along_edge(links, links.edge(link), 3);
                        return out;
                    }
                    if q == at(2) {
                        out.head_along_edge(links, links.edge(link), 2);
                        return out;
                    }
                }
            }
            2 => {
                for &(link, q) in &ring {
                    if q == at(-1) {
                        out.head_along_edge(links, links.edge(link), 1);
                        return out;
                    }
                    if q == at(-2) {
                        out.head_along_edge(links, links.edge(link), 2);
                        return out;
                    }
                }
            }
            _ if n == 4 || r != 2 || self.turn == 2 => {
                for &(link, q) in &ring {
                    if q == at(-1) {
                        out.head_along_edge(links, links.edge(link), 1);
                        return out;
                    }
                    if q == at(1) {
                        out.head_along_edge(links, links.edge(link), 3);
                        return out;
                    }
                }
            }
            _ => {
                let p = self.heading_position(links, 0);
                out.head_at_position(links, p, 2);
            }
        }
        out
    }
    /// The edge of the link `k` positions round, `-1` for none.
    pub(crate) fn side_edge(&mut self, links: &Links<'_>, k: usize) -> i32 {
        self.normalize(links);
        match self.sides[k] {
            -1 => -1,
            link => links.edge(link),
        }
    }

    /// A walker at a vertex headed at ring position `p` with `turn`.
    pub(crate) fn at_position(links: &Links<'_>, vertex: i32, p: i32, turn: u8, mode: u8) -> Self {
        let mut w = Walker {
            valid: true,
            mode,
            ..Walker::invalid()
        };
        if links.vertex_record(vertex).1 == VertexDirection::Invalid {
            w.valid = false;
            return w;
        }
        let n = links.positions(vertex);
        let p = if n == 0 { 0 } else { p.rem_euclid(n) };
        w.stand_at(links, vertex);
        w.head_at_position(links, p, turn);
        w
    }

    /// One step of the walk. The step's knot interval is left in
    /// [`Walker::value`], `-1` when there is none.
    pub(crate) fn advance(&mut self, links: &Links<'_>) {
        self.value = -1.0;
        if !self.valid {
            self.invalidate();
            return;
        }
        if !self.more {
            self.final_value(links);
            self.invalidate();
            return;
        }
        let l = self.link;
        if self.turn == 2 && self.param == AT_VERTEX && self.mode != 0 {
            if self.mode == 1 {
                self.link = links.next(links.opp(l));
                self.turn = 1;
            }
            if self.mode == 2 {
                self.link = links.opp(links.prev(l));
                self.turn = 3;
            }
        }
        if self.turn != 1 && self.turn != 3 {
            let l = self.link;
            let d = links.interval(l);
            self.value = if self.param == AT_VERTEX {
                d
            } else {
                d - self.param
            };
            self.stand_at(links, links.vertex(links.next(l)));
            self.set_heading(links, l, 2);
            self.normalized = false;
            return;
        }
        self.cross(links);
        self.normalized = false;
    }

    /// The value of a walk that cannot go on: the end-condition interval
    /// past a border, or the mean of the two ring positions either side of
    /// the heading.
    fn final_value(&mut self, links: &Links<'_>) {
        if self.param >= 0.0 {
            let edge = links.edge(self.link);
            if let Some(&value) = links.surface().end_condition_records.get(&edge) {
                self.value = value;
            }
            return;
        }
        let e3 = self.side_edge(links, 3);
        let e1 = self.side_edge(links, 1);
        self.normalize(links);
        if self.faces[3] == -1 && self.faces[0] == -1 {
            if e3 != -1 && e1 != -1 {
                let (a, b) = (links.end_condition(e1), links.end_condition(e3));
                self.value = if a < b { a } else { b };
            } else if e3 != -1 {
                self.value = links.end_condition(e3);
            } else if e1 != -1 {
                self.value = links.end_condition(e1);
            }
            return;
        }
        let vertex = links.vertex(self.link);
        if self.mode != 0 || links.vertex_record(vertex).1 == VertexDirection::Invalid {
            return;
        }
        let n = links.positions(vertex);
        let p = links.ring_position(self.link) - RING_BASE[usize::from(self.turn).min(5)];
        let (i1, i2) = if n == 0 {
            (0, 0)
        } else {
            (p.rem_euclid(n), (p + 4).rem_euclid(n))
        };
        let (mut x1, mut x2) = (0.0, 0.0);
        for (link, q) in links.ring(vertex) {
            for sub in 0..=links.turn_flags(link) {
                let mut pos = q + sub;
                if pos >= n {
                    pos -= n;
                }
                if pos == i1 {
                    x1 = position_value(links, vertex, link, sub, pos);
                }
                if pos == i2 {
                    x2 = position_value(links, vertex, link, sub, pos);
                }
            }
        }
        self.value = (x2 + x1) * 0.5;
    }

    /// Crosses the face the heading points into.
    fn cross(&mut self, links: &Links<'_>) {
        let l = self.link;
        let x = if self.turn == 1 { l } else { links.opp(l) };
        let Some(mut fp) = usize::try_from(links.face(x))
            .ok()
            .and_then(|f| FaceFrame::new(links.surface(), f))
        else {
            self.invalidate();
            return;
        };
        if !fp.has_reflex() && fp.is_cached() {
            self.cross_rectangle(links, &mut fp, x);
        } else if fp.sides == 4 {
            self.cross_quad(links, &mut fp);
        } else if fp.has_reflex() || fp.is_cached() {
            self.invalidate();
        } else {
            self.cross_polygon(links, &mut fp);
        }
    }

    /// Crosses a four-sided face that carries its side lengths.
    fn cross_rectangle(&mut self, links: &Links<'_>, fp: &mut FaceFrame<'_>, x: i32) {
        let tol = fp.tol();
        let lengths = [fp.length(0), fp.length(1), fp.length(2), fp.length(3)];
        fp.seek_link(x as usize);
        let s = fp.side as usize;
        let target = OPPOSITE_SIDE[s & 3];
        let entry = if self.param == AT_VERTEX {
            fp.go_home();
            frame_point(fp)
        } else if self.link == x {
            fp.point_at(self.param)
        } else {
            fp.point_from(links.vertex(links.opp(x)), self.param)
        };
        let on_v = s == 1 || s == 3;
        let c = if on_v { entry.1 } else { entry.0 };
        fp.length(0);
        while !(fp.side as usize == target && fp.turn_flags(fp.link) == 0) {
            fp.next();
        }
        fp.rebase_here();
        fp.length(0);
        let mut t = -1.0;
        loop {
            if !fp.is_irregular() {
                fp.go_home();
                let (u0, v0) = (fp.u, fp.v);
                fp.next();
                let (mut u1, v1) = (fp.u, fp.v);
                if fp.sides != 4 && u0 > u1 {
                    u1 = fp.sides as f64 * fp.lengths[0];
                }
                let (lo, hi) = if on_v {
                    (v1.min(v0), v1.max(v0))
                } else {
                    (u1.min(u0), u1.max(u0))
                };
                if lo - tol <= c && c <= hi + tol {
                    t = (c - lo) / (hi - lo);
                    break;
                }
            }
            fp.step_home(1);
            fp.go_home();
            if fp.side as usize != target {
                break;
            }
        }
        let snap_at = if target >= 2 { 0.0 } else { 1.0 };
        let mut snapped = false;
        if is_close(t, snap_at, tol) {
            fp.move_by(1);
            if fp.turn_flags(fp.link) != 0 {
                fp.move_by(1);
                self.stand_at(links, links.vertex(fp.link as i32));
                fp.go_home();
                self.set_heading(links, fp.link as i32, 1);
                snapped = true;
            }
        }
        if !snapped {
            fp.go_home();
            let seg = fp.link as i32;
            let d = links.interval(seg);
            let mut p = t * d;
            if target >= 2 {
                p = d - p;
            }
            self.param = p;
            self.link = seg;
            self.turn = 0;
            self.set_heading(links, seg, 3);
        }
        let te = match s {
            0 => c / lengths[0],
            1 => c / lengths[3],
            2 => (lengths[0] - c) / lengths[0],
            3 => (lengths[3] - c) / lengths[3],
            _ => -99.0,
        };
        let s = s & 3;
        self.value = (1.0 - te) * lengths[PREV_SIDE[s]] + te * lengths[NEXT_SIDE[s]];
    }

    /// Crosses a four-sided face measured from its links: the walk lands on
    /// the nearest point of the opposite side straight across.
    fn cross_quad(&mut self, links: &Links<'_>, fp: &mut FaceFrame<'_>) {
        let tol = fp.tol();
        let l0 = fp.length(0);
        let l1 = fp.length(1);
        let l2 = fp.length(2);
        let l3 = fp.length(3);
        let (ue, ve) = if self.turn == 1 {
            fp.seek_link(self.link as usize);
            if self.valid && self.param == AT_VERTEX {
                fp.go_home();
                frame_point(fp)
            } else {
                fp.point_at(self.param)
            }
        } else {
            fp.seek_link(links.opp(self.link) as usize);
            fp.step_home(1);
            fp.go_home();
            frame_point(fp)
        };
        let s = fp.side as usize;
        let d02 = l0 - l2;
        let d31 = l3 - l1;
        if d02 > tol || -tol > d02 || d31 > tol || -tol > d31 || fp.sides != 4 {
            self.invalidate();
            return;
        }
        let target = OPPOSITE_SIDE[s & 3];
        fp.go_home();
        let start = fp.link as i32;
        let mut best = if target == 1 || target == 2 {
            f64::MAX
        } else {
            -f64::MAX
        };
        let (mut seg, mut p) = (-1, 0.0);
        let on_v = s == 1 || s == 3;
        let new_rule = links.surface().behavior_version >= 5_000_000;
        loop {
            fp.go_home();
            if fp.side as usize == target {
                let (u0, v0) = frame_point(fp);
                let candidate = fp.link as i32;
                fp.step_home(1);
                fp.go_home();
                let (u1, v1) = frame_point(fp);
                let edge = links.edge(candidate);
                let same = edge == links.edge(start)
                    || (self.valid
                        && self.param == AT_VERTEX
                        && edge == links.edge(links.prev(start)));
                let skip = same
                    && (!new_rule
                        || if on_v {
                            is_close(ve, v0, tol)
                        } else {
                            is_close(ue, u0, tol)
                        });
                if !skip {
                    let hit = match target {
                        0 => (v0 - tol <= ve && v0 > best && u0 <= ue + tol && ue - tol <= u1)
                            .then_some((ue - u0, ve - v0, v0)),
                        1 => (ue <= u0 + tol && u0 < best && v0 <= ve + tol && ve - tol <= v1)
                            .then_some((ve - v0, u0 - ue, u0)),
                        2 => (ve <= v0 + tol && v0 < best && ue - tol <= u0 && u1 <= ue + tol)
                            .then_some((u0 - ue, v0 - ve, v0)),
                        _ => (u0 - tol <= ue && u0 > best && ve - tol <= v0 && v1 <= ve + tol)
                            .then_some((v0 - ve, ue - u0, u0)),
                    };
                    if let Some((along, span, key)) = hit
                        && edge != links.edge(start)
                    {
                        seg = candidate;
                        p = along;
                        best = key;
                        self.value = span;
                    }
                }
            } else {
                fp.step_home(1);
            }
            fp.go_home();
            if fp.link as i32 == start {
                break;
            }
        }
        if seg == -1 {
            self.invalidate();
            return;
        }
        if links.turn_flags(seg) != 0 && is_close(p, 0.0, tol) {
            let u = links.vertex(seg);
            if !links.is_regular(u) && self.mode == 0 {
                self.link = seg;
                self.param = AT_VERTEX;
                self.turn = 3;
                self.more = false;
                return;
            }
            self.stand_at(links, u);
            self.set_heading(links, seg, 3);
            return;
        }
        let next = links.next(seg);
        if links.turn_flags(next) != 0 && is_close(p, links.interval(seg), tol) {
            let u = links.vertex(next);
            if !links.is_regular(u) && self.mode == 0 {
                self.link = links.opp(seg);
                self.param = AT_VERTEX;
                self.turn = 1;
                self.more = false;
                return;
            }
            self.stand_at(links, u);
            self.set_heading(links, seg, 1);
            return;
        }
        self.param = p;
        self.link = seg;
        self.turn = 0;
        self.head_from_vertex(links, links.vertex(seg), 1);
    }

    /// Crosses a face with other than four sides, taken as a regular
    /// polygon of the first side's length: the walk leaves through the
    /// side two on, forwards or backwards by which half of its side it
    /// entered, or ends in the middle.
    fn cross_polygon(&mut self, links: &Links<'_>, fp: &mut FaceFrame<'_>) {
        let tol = fp.tol();
        if self.valid && self.param >= 0.0 {
            fp.seek_edge(links.edge(self.link));
        } else if self.valid && self.param == AT_VERTEX {
            fp.seek_vertex(links.vertex(self.link));
        } else {
            fp.seek_vertex(-1);
        }
        let l0 = fp.length(0);
        let c = if self.valid && self.param == AT_VERTEX {
            fp.seek_vertex(links.vertex(self.link));
            fp.coords_at(0).0
        } else {
            fp.point_at(self.param).0
        };
        fp.corner(false);
        let a = c - fp.coords_at(0).0;
        let middle = is_close(2.0 * a, l0, tol);
        if l0 - tol > 2.0 * a || (middle && self.mode == 1) {
            fp.step_home(-1);
            fp.corner(false);
            self.value = fp.length(0);
            fp.step_home(-1);
            let mut a = a;
            loop {
                fp.go_home();
                let d = fp.interval(fp.link);
                if a <= tol + d {
                    break;
                }
                a -= d;
                fp.step_home(-1);
            }
            fp.go_home();
            let d = fp.interval(fp.link);
            if is_close(a, d, tol) {
                fp.go_home();
                self.stand_at(links, links.vertex(fp.link as i32));
                fp.go_home();
            } else {
                let r = (d - a).min(d);
                fp.go_home();
                self.param = r;
                self.link = fp.link as i32;
                self.turn = 0;
                fp.go_home();
            }
        } else if 2.0 * a > l0 + tol || (middle && self.mode == 2) {
            fp.step_home(1);
            fp.corner(true);
            self.value = fp.length(0);
            fp.step_home(1);
            fp.corner(true);
            let mut r = l0 - a;
            loop {
                fp.go_home();
                let d = fp.interval(fp.link);
                if r <= tol + d {
                    break;
                }
                r -= d;
                fp.step_home(1);
            }
            fp.go_home();
            let d = fp.interval(fp.link);
            if is_close(r, d, tol) {
                fp.move_by(1);
                self.stand_at(links, links.vertex(fp.link as i32));
                fp.move_by(1);
            } else {
                fp.go_home();
                self.param = r.max(0.0);
                self.link = fp.link as i32;
                self.turn = 0;
                fp.go_home();
            }
        } else {
            self.valid = false;
            self.normalized = false;
            fp.go_home();
            self.link = fp.link as i32;
            self.value = l0 * 0.5;
            return;
        }
        self.set_heading(links, fp.link as i32, 3);
    }

    fn finish_virtual(
        &mut self,
        links: &Links<'_>,
        turn: u8,
        ccw: bool,
        current: i32,
        following: i32,
    ) {
        self.turn = turn;
        let face_link = if ccw { current } else { following };
        self.more = links.face(face_link) != -1;
    }
}

/// The side before each side of a four-sided face.
const PREV_SIDE: [usize; 4] = [3, 0, 1, 2];
/// The side after each side of a four-sided face.
const NEXT_SIDE: [usize; 4] = [1, 2, 3, 0];

/// Whether `a` is `b`, or within `tol` of it.
fn is_close(a: f64, b: f64, tol: f64) -> bool {
    a == b || (a <= b + tol && b - tol <= a)
}

/// The frame's parameter point, the origin on an irregular frame.
fn frame_point(fp: &FaceFrame<'_>) -> (f64, f64) {
    if fp.is_irregular() {
        (0.0, 0.0)
    } else {
        (fp.u, fp.v)
    }
}

/// The interval of ring position `pos` of `vertex`, `sub` positions after
/// the real link `link`: the edge's interval for the link itself; past a
/// border the end condition of the link's edge; inside a face the span of
/// the step across it.
fn position_value(links: &Links<'_>, vertex: i32, link: i32, sub: i32, pos: i32) -> f64 {
    if sub == 0 {
        return links.interval(link);
    }
    if links.face(link) == -1 {
        return links.end_condition(links.edge(link));
    }
    let mut w = Walker::at_position(links, vertex, pos, 0, 0);
    w.advance(links);
    w.value
}

/// A turn rotated `d` positions, the other way round when `flip`.
fn rotate_turn(turn: u8, d: i32, flip: bool) -> u8 {
    let t = usize::from(turn).min(5);
    match (d.rem_euclid(4), flip) {
        (1, false) | (3, true) => TURN_NEXT[t],
        (2, _) => REVERSED_TURN_WIDE[t],
        (3, false) | (1, true) => TURN_PREV[t],
        _ => turn,
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use crate::creation::{PlaneInput, build_plane_cage};
    use crate::tsm::encode_cage;
    use cw_math::{Point3, Vector3};

    fn plane(n: u32) -> TsmSurface {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            f64::from(n),
            f64::from(n),
        )
        .unwrap();
        input.x_face_count = n;
        input.y_face_count = n;
        encode_cage(&build_plane_cage(&input), &TsmSurface::new())
    }

    /// At an interior vertex the four directions head along four links.
    #[test]
    fn interior_vertex_headings() {
        let s = plane(3);
        let links = Links::new(&s);
        let v = (0..s.vertices.len() as i32)
            .find(|&v| {
                links.positions(v) == 4 && {
                    let (first, _) = links.vertex_record(v);
                    let mut l = first;
                    let mut all_faces = true;
                    for _ in 0..4 {
                        all_faces &= links.face(l) != -1 && links.turn_flags(l) == 0;
                        l = links.opp(links.prev(l));
                    }
                    all_faces
                }
            })
            .expect("an interior vertex");
        let heads: Vec<_> = (0..4).map(|d| Walker::at_vertex(&links, v, 0, d)).collect();
        for w in &heads {
            assert!(w.valid && w.turn == 0 && w.param == AT_VERTEX);
            assert_eq!(links.vertex(w.link), v);
        }
        let mut ids: Vec<_> = heads.iter().map(|w| w.link).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 4);
    }

    /// At an interior vertex the neighbourhood holds the four links round
    /// the heading, the one straight on in slot 2.
    #[test]
    fn interior_neighbourhood() {
        let s = plane(3);
        let links = Links::new(&s);
        let v = (0..s.vertices.len() as i32)
            .find(|&v| {
                let (first, _) = links.vertex_record(v);
                let mut l = first;
                let mut ok = true;
                for _ in 0..4 {
                    ok &= links.face(l) != -1 && links.turn_flags(l) == 0;
                    l = links.opp(links.prev(l));
                }
                ok && l == first
            })
            .expect("an interior vertex");
        let mut w = Walker::at_vertex(&links, v, 0, 0);
        w.normalize(&links);
        assert!(w.sides.iter().all(|&l| l != -1));
        let straight = links.opp(links.prev(links.opp(links.prev(w.link))));
        assert_eq!(w.sides[2], straight);
        assert!(w.faces.iter().all(|&f| f != -1));
    }

    /// Rotating an interior walker visits its four links; two turns head
    /// straight on.
    #[test]
    fn rotations_at_an_interior_vertex() {
        let s = plane(3);
        let links = Links::new(&s);
        let v = (0..s.vertices.len() as i32)
            .find(|&v| {
                let (first, _) = links.vertex_record(v);
                let mut l = first;
                let mut ok = true;
                for _ in 0..4 {
                    ok &= links.face(l) != -1 && links.turn_flags(l) == 0;
                    l = links.opp(links.prev(l));
                }
                ok && l == first
            })
            .expect("an interior vertex");
        let w = Walker::at_vertex(&links, v, 0, 0);
        let mut probe = w;
        probe.normalize(&links);
        let turned: Vec<_> = (0..4).map(|r| w.rotated(&links, r)).collect();
        assert_eq!(turned[2].link, probe.sides[2]);
        let mut ids: Vec<_> = turned.iter().map(|t| t.link).collect();
        ids.sort_unstable();
        ids.dedup();
        assert_eq!(ids.len(), 4);
        assert!(turned.iter().all(|t| t.turn == 0 && t.value == 0.0));
    }
    /// At a border vertex one direction heads into the outside.
    #[test]
    fn border_vertex_heading_outwards() {
        let s = plane(3);
        let links = Links::new(&s);
        let v = (0..s.vertices.len() as i32)
            .find(|&v| {
                let (first, _) = links.vertex_record(v);
                let mut l = first;
                let mut n = 0;
                for _ in 0..8 {
                    n += 1;
                    l = links.opp(links.prev(l));
                    if l == first {
                        break;
                    }
                }
                n == 3 && links.positions(v) == 4
            })
            .expect("a border vertex");
        let turns: Vec<_> = (0..4)
            .map(|d| Walker::at_vertex(&links, v, 0, d).turn)
            .collect();
        assert_eq!(turns.iter().filter(|&&t| t == 0).count(), 3);
        assert_eq!(turns.iter().filter(|&&t| t == 1 || t == 3).count(), 1);
    }

    /// The 3 × 3 plane with face (1, 1) split by an edge between the
    /// middles of its lower and upper sides, and the record numbers of
    /// the two new points.
    fn t_junction_plane() -> (TsmSurface, usize, usize) {
        let mut input = PlaneInput::new(
            Some(Point3::ORIGIN),
            Some(Vector3::X),
            Some(Vector3::Y),
            3.0,
            3.0,
        )
        .unwrap();
        input.x_face_count = 3;
        input.y_face_count = 3;
        let mut cage = build_plane_cage(&input);
        let edge_between = |cage: &crate::cage::Cage, a: Point3, b: Point3| {
            cage.edges()
                .find(|e| {
                    let (p, q) = (
                        cage.position_of(e.start().index()),
                        cage.position_of(e.end().index()),
                    );
                    (p == a && q == b) || (p == b && q == a)
                })
                .expect("edge")
                .id()
                .index()
        };
        let bottom = edge_between(
            &cage,
            Point3::new(1.0, 1.0, 0.0),
            Point3::new(2.0, 1.0, 0.0),
        );
        let top = edge_between(
            &cage,
            Point3::new(1.0, 2.0, 0.0),
            Point3::new(2.0, 2.0, 0.0),
        );
        let inserted = crate::ops::insert_points_simple(
            &mut cage,
            &[
                crate::ops::PointLocation::Edge {
                    edge: bottom,
                    fraction: 0.5,
                },
                crate::ops::PointLocation::Edge {
                    edge: top,
                    fraction: 0.5,
                },
            ],
        );
        let record = |v: u32| cage.raw_vertex(v).unwrap().record() as usize;
        let (lower, upper) = (record(inserted.vertices[0]), record(inserted.vertices[1]));
        (encode_cage(&cage, &TsmSurface::new()), lower, upper)
    }

    const T: f64 = 1.0 / 3.0;

    /// Straight steps take each edge's interval; a step off the border
    /// ends the walk with the border's end-condition interval, zero
    /// without records.
    #[test]
    fn straight_steps_and_the_border() {
        let s = plane(3);
        let links = Links::new(&s);
        let interior = |v: i32| {
            let (first, _) = links.vertex_record(v);
            let mut l = first;
            let mut ok = true;
            for _ in 0..4 {
                ok &= links.face(l) != -1 && links.turn_flags(l) == 0;
                l = links.opp(links.prev(l));
            }
            ok && l == first
        };
        let v = (0..s.vertices.len() as i32).find(|&v| interior(v)).unwrap();
        for d in 0..4 {
            let mut w = Walker::at_vertex(&links, v, 0, d);
            let mut values = Vec::new();
            for _ in 0..4 {
                w.advance(&links);
                values.push(w.value);
                if !w.valid {
                    break;
                }
            }
            // An interior vertex of the 3 × 3 plane is one or two steps
            // from the border in each direction.
            assert!(values.len() == 2 || values.len() == 3, "{values:?}");
            let (last, steps) = values.split_last().unwrap();
            assert!(steps.iter().all(|&x| (x - T).abs() < 1e-12), "{values:?}");
            assert_eq!(*last, 0.0, "{values:?}");
        }
    }

    /// A border edge's end-condition record is the value past it.
    #[test]
    fn end_condition_past_the_border() {
        let mut s = plane(3);
        let edges: Vec<i32> = (0..s.edges.len() as i32).collect();
        for e in edges {
            s.end_condition_records.insert(e, 0.25);
        }
        let links = Links::new(&s);
        let border = (0..s.vertices.len() as i32)
            .find(|&v| {
                let (first, _) = links.vertex_record(v);
                links.face(first) == -1 || links.face(links.opp(first)) == -1
            })
            .unwrap();
        let mut found = false;
        for d in 0..4 {
            let mut w = Walker::at_vertex(&links, border, 0, d);
            if w.more {
                continue;
            }
            w.advance(&links);
            assert_eq!(w.value, 0.25);
            assert!(!w.valid);
            found = true;
        }
        assert!(found);
    }

    /// From a T-junction the walk crosses the face below to the middle of
    /// the bottom border edge, taking the face's height.
    #[test]
    fn crossing_a_face_from_a_t_junction() {
        let (s, lower, _) = t_junction_plane();
        let links = Links::new(&s);
        let lower = lower as i32;
        let crossing = (0..4)
            .map(|d| Walker::at_vertex(&links, lower, 0, d))
            .find(|w| w.turn == 1 || w.turn == 3)
            .expect("a heading into a face");
        let mut w = crossing;
        w.advance(&links);
        assert!(w.valid);
        assert!((w.value - T).abs() < 1e-12, "{}", w.value);
        assert!((w.param - T / 2.0).abs() < 1e-12, "{}", w.param);
        let edge = links.edge(w.link);
        assert!(links.face(w.link) == -1 || links.face(links.opp(w.link)) == -1);
        assert!(edge >= 0);
        // Carried side lengths take the rectangle crossing, which agrees.
        let mut cached = s.clone();
        for face in cached.faces.iter_mut().flatten() {
            face[1] |= crate::face_frame::CACHED_LENGTHS;
        }
        let links_c = Links::new(&cached);
        let mut wc = Walker::at_vertex(&links_c, lower, 0, crossing_direction(&links, lower));
        wc.advance(&links_c);
        assert!(wc.valid);
        assert!((wc.value - T).abs() < 1e-12, "{}", wc.value);
        assert!((wc.param - T / 2.0).abs() < 1e-12, "{}", wc.param);
        assert_eq!(links_c.edge(wc.link), edge);
    }

    fn crossing_direction(links: &Links<'_>, v: i32) -> u8 {
        (0..4)
            .find(|&d| {
                let w = Walker::at_vertex(links, v, 0, d);
                w.turn == 1 || w.turn == 3
            })
            .unwrap()
    }
}
