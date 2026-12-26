//! One refinement step of a non-tensor patch: the knot intervals the
//! refinement reads across each half-edge, the new coefficients of every
//! face, edge and node, and the split of the mesh, so that a function's
//! blend can be re-expressed on the finer control points.

use super::{EDGE_CREASED, NODE_SHARP, NONE, NodeRing, PatchMesh};

/// The surface settings one refinement step reads.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rules {
    /// The star knot rule (0 the mean of two opposite spans, 1 polar).
    pub star_rule: i32,
    /// The surface's behaviour version.
    pub behavior_version: u32,
}

/// No interval worked out for a half-edge.
const UNSET: f64 = f64::MAX;

/// The star knot rule that takes a weighted geometric mean of the spans
/// round an extraordinary node instead of the mean of the two opposite
/// ones.
const POLAR: i32 = 1;

impl PatchMesh {
    fn pair_of(h: i32) -> i32 {
        if h == NONE { NONE } else { h >> 1 }
    }

    fn twin_or_none(h: i32) -> i32 {
        if h == NONE { NONE } else { PatchMesh::twin(h) }
    }

    /// The spokes round `node`, from its first half-edge on: each with its
    /// edge's length. Where the walk reaches a border, empty spokes follow:
    /// at the home node as many as bring the ring to the control point's
    /// ring positions (when that is not four), elsewhere enough to make
    /// four, carrying the border knot intervals.
    pub(crate) fn spoke_list(&self, node: i32) -> Vec<(i32, f64)> {
        let start = usize::try_from(node)
            .ok()
            .and_then(|n| self.nodes.get(n))
            .map_or(NONE, |n| n.half_edge);
        self.spoke_list_from(start)
    }

    /// [`Self::spoke_list`] of the node `start` leaves, walked from the
    /// spoke `start` on.
    pub(crate) fn spoke_list_from(&self, start: i32) -> Vec<(i32, f64)> {
        let mut out = Vec::new();
        let first_pair = Self::pair_of(start);
        let mut cur = start;
        loop {
            out.push((cur, self.pair_length(Self::pair_of(cur))));
            let old_pair = Self::pair_of(cur);
            cur = self.next(Self::twin_or_none(cur));
            if self.face_of(cur) == NONE {
                let k = self.ring_valence(cur);
                if self.node_of(cur) == self.home && self.positions != 4 {
                    for _ in 0..(self.positions - k).max(0) {
                        out.push((NONE, -1.0));
                    }
                } else if k == 2 || k == 3 {
                    if k == 2 {
                        out.push((NONE, self.pair_knot(old_pair, false)));
                    }
                    out.push((NONE, self.pair_knot(Self::pair_of(cur), false)));
                }
            }
            if Self::pair_of(cur) == first_pair {
                return out;
            }
        }
    }

    /// The spokes round the node half-edge `h` leaves, counted by walking
    /// the ring from it.
    fn ring_valence(&self, h: i32) -> i32 {
        let mut count = 0;
        let mut x = h;
        loop {
            x = self.next(Self::twin_or_none(x));
            count += 1;
            if x == h || count > 2 * self.edges.len() as i32 + 2 {
                return count;
            }
        }
    }

    /// Steps `ring` back until it stands on edge `pair` (not on an empty
    /// spoke) or has gone round once.
    fn back_to_pair(&self, ring: &mut NodeRing, pair: i32) {
        let k = ring.idx;
        loop {
            if Self::pair_of(ring.cur) == pair && ring.sub == 0 {
                return;
            }
            ring.back(self);
            if ring.idx == k {
                return;
            }
        }
    }

    /// Steps `ring` back until it stands at spoke `idx` or has gone round
    /// once.
    fn back_to_index(&self, ring: &mut NodeRing, idx: i32) {
        let k = ring.idx;
        loop {
            if ring.idx == idx {
                return;
            }
            ring.back(self);
            if ring.idx == k {
                return;
            }
        }
    }

    /// The span along a ring's current spoke: the edge's length, or the
    /// border knot interval on an empty spoke next to it.
    fn ring_span(&self, ring: &NodeRing) -> f64 {
        if ring.cur == NONE {
            return -1.0;
        }
        match ring.sub {
            0 => self.pair_length(ring.cur >> 1),
            1 => self.pair_knot(ring.cur >> 1, false),
            _ => self.pair_knot(Self::pair_of(self.prev(ring.cur)), false),
        }
    }

    /// The knot interval refinement reads across each half-edge, indexed
    /// by half-edge: for every spoke `h` of every node, the interval for
    /// its twin. At a sharp node it is the spoke's own length. A node
    /// holding a crease takes it from the spoke across the crease. Where
    /// two other spokes are creased, the spoke's own length again. A
    /// four-spoke node otherwise takes the opposite spoke (or the spoke's
    /// own length along a creased border); any other the mean of the two
    /// spokes two away, or under the polar star rule a weighted geometric
    /// mean of all of them.
    pub(crate) fn across_intervals(&self, star_rule: i32) -> Vec<f64> {
        let mut out = vec![UNSET; 2 * self.edges.len()];
        for n in 0..self.nodes.len() as i32 {
            let list = self.spoke_list(n);
            for (i, &(h, _)) in list.iter().enumerate() {
                if h == NONE {
                    continue;
                }
                let t = PatchMesh::twin(h);
                let value = self.interval_for(n, h, i as i32, &list, star_rule);
                if let Some(slot) = usize::try_from(t).ok().and_then(|t| out.get_mut(t)) {
                    *slot = value;
                }
            }
        }
        out
    }

    fn interval_for(&self, n: i32, h: i32, i: i32, list: &[(i32, f64)], star_rule: i32) -> f64 {
        let t = PatchMesh::twin(h);
        let pair = h >> 1;
        let node = &self.nodes[n as usize];
        if node.flags & NODE_SHARP != 0 {
            return self.pair_length(pair);
        }
        if let Some(&(c0, c1)) = self.creases.get(&n) {
            if c0 < 0 || c1 < 0 {
                let mut ring = NodeRing::new(self, n);
                let a = if c0 < 0 {
                    !c0
                } else {
                    self.back_to_pair(&mut ring, c0);
                    ring.idx
                };
                let b = if c1 < 0 {
                    -1 - c1
                } else {
                    self.back_to_pair(&mut ring, c1);
                    ring.idx
                };
                self.back_to_pair(&mut ring, pair);
                if ring.idx == a {
                    self.back_to_index(&mut ring, b);
                    return self.ring_span(&ring);
                }
                if ring.idx == b {
                    self.back_to_index(&mut ring, a);
                    return self.ring_span(&ring);
                }
            } else if c0 == pair {
                return self.pair_length(c1);
            } else if c1 == pair {
                return self.pair_length(c0);
            }
        }
        // Creased spokes other than this one.
        let start = node.half_edge;
        let mut creased = 0;
        let mut x = start;
        loop {
            if x != h {
                let p = Self::pair_of(x);
                if self.pair_flags(p).is_some_and(|f| f & EDGE_CREASED != 0) {
                    creased += 1;
                }
            }
            x = Self::twin_or_none(self.prev(x));
            if x == start || x == NONE && start == NONE {
                break;
            }
            if x == NONE {
                // The kernel walks on from an absent half-edge; nothing
                // more is creased there.
                break;
            }
        }
        if creased >= 2 {
            return self.pair_length(pair);
        }
        let count = list.len() as i32;
        let at = |j: i32| list[j as usize].1;
        if count == 4 {
            let creased_pair = |p: i32| self.pair_flags(p).is_some_and(|f| f & EDGE_CREASED != 0);
            let own = (self.face_of(t) == NONE || creased_pair(Self::pair_of(self.next(t))))
                && (self.face_of(h) == NONE || creased_pair(Self::pair_of(self.prev(h))));
            if own {
                return self.pair_length(pair);
            }
            return at((i + 2) % 4);
        }
        if star_rule == POLAR {
            let mut product = 1.0f64;
            let mut total = 0.0;
            for k in 0..count {
                let j = (k + i) % count;
                let w = cw_math::libm::cos(
                    ((j - i) as f64 / count as f64 + 0.5) * std::f64::consts::TAU,
                );
                if 1e-9 < w {
                    product *= cw_math::libm::pow(at(j), w);
                    total += w;
                }
            }
            if 0.0 < total {
                cw_math::libm::pow(product, 1.0 / total)
            } else {
                product
            }
        } else {
            (at((i + 2).rem_euclid(count)) + at((i - 2).rem_euclid(count))) * 0.5
        }
    }
}

/// The interval across half-edge `h` from an [`PatchMesh::across_intervals`]
/// table, or the unset value for none.
fn across_at(across: &[f64], h: i32) -> f64 {
    usize::try_from(h)
        .ok()
        .and_then(|i| across.get(i))
        .copied()
        .unwrap_or(UNSET)
}

impl PatchMesh {
    fn node_value(&self, n: i32) -> f64 {
        usize::try_from(n)
            .ok()
            .and_then(|n| self.nodes.get(n))
            .map_or(0.0, |n| n.value)
    }

    fn edge_length(&self, pair: i32) -> f64 {
        usize::try_from(pair)
            .ok()
            .and_then(|p| self.edges.get(p))
            .map_or(0.0, |e| e.length)
    }

    /// The new value at face `f`: the mean of its corner values, each
    /// weighted by `(2·I(t) + |t|)·(2·I(h) + |h|)` with `h` the corner's
    /// half-edge, `t` the twin of the one before it and `I` the interval
    /// across; the plain mean when every weight is zero.
    pub(crate) fn face_point(&self, f: i32, across: &[f64]) -> f64 {
        let mut weighted = 0.0;
        let mut values = 0.0;
        let mut weights = 0.0;
        let mut count = 0.0;
        if f != NONE {
            let h0 = usize::try_from(f)
                .ok()
                .and_then(|f| self.faces.get(f))
                .copied()
                .unwrap_or(NONE);
            let mut h = h0;
            loop {
                let len_h = self.edge_length(Self::pair_of(h));
                let across_h = across_at(across, h);
                let t = Self::twin_or_none(self.prev(h));
                let len_t = self.edge_length(Self::pair_of(t));
                let across_t = across_at(across, t);
                count += 1.0;
                let w = (across_t + across_t + len_t) * (across_h + across_h + len_h);
                let v = self.node_value(self.node_of(h));
                weights += w;
                values += v;
                weighted += w * v;
                h = self.next(h);
                if h == h0 || h == NONE {
                    break;
                }
            }
            if weights != 0.0 {
                return weighted / weights;
            }
        }
        values / count
    }

    /// The new value at the middle of edge `e`: its end values weighted by
    /// `2·I + |e|` with `I` the interval across each end's half-edge, or
    /// their plain mean when both weights are zero.
    pub(crate) fn edge_mid(&self, e: i32, across: &[f64]) -> f64 {
        let Some(edge) = usize::try_from(e).ok().and_then(|e| self.edges.get(e)) else {
            return 0.0;
        };
        let len = edge.length;
        let va = self.node_value(edge.node[0]);
        let vb = self.node_value(edge.node[1]);
        let ia = across_at(across, 2 * e);
        let ib = across_at(across, 2 * e + 1);
        let wa = ia + ia + len;
        let wb = ib + ib + len;
        let total = wa + 0.0 + wb;
        if total == 0.0 {
            (va + 0.0 + vb) * 0.5
        } else {
            (vb * wb + va * wa + 0.0) / total
        }
    }

    /// The new value at edge `e`: on a creased edge its middle value;
    /// otherwise the middle value blended with the two face points, by the
    /// lengths of the edges after each of its half-edges. `None` for an
    /// edge without a face on each side.
    pub(crate) fn edge_point(&self, e: i32, across: &[f64]) -> Option<f64> {
        let edge = usize::try_from(e).ok().and_then(|e| self.edges.get(e))?;
        if edge.flags & EDGE_CREASED != 0 {
            return Some(self.edge_mid(e, across));
        }
        let [f0, f1] = edge.face;
        if f0 == NONE || f1 == NONE {
            return None;
        }
        let face0 = self.face_point(f0, across);
        let face1 = self.face_point(f1, across);
        let d1 = self.edge_length(Self::pair_of(self.next(2 * e)));
        let d2 = self.edge_length(Self::pair_of(self.next(2 * e + 1)));
        let (a, b) = if d1 == 0.0 && d2 == 0.0 {
            (0.0, 0.0)
        } else {
            let s = d2 + d1 + d2 + d1;
            (d1 / s, d2 / s)
        };
        let mid = self.edge_mid(e, across);
        Some(mid * (1.0 - (b + a)) + face1 * a + face0 * b)
    }

    /// The two polar spans at the node `h` leaves, as weighted geometric
    /// means of the spokes' spans walked from `h`: the spokes on the side
    /// where `cos` of their angle is negative, and those where it is
    /// positive.
    fn polar_spans(&self, h: i32) -> (f64, f64) {
        if h == NONE {
            return (0.0, 0.0);
        }
        let list = self.spoke_list_from(h);
        let count = list.len() as i32;
        let (mut neg, mut pos) = (1.0, 1.0);
        let (mut neg_w, mut pos_w) = (0.0, 0.0);
        for (i, &(_, span)) in list.iter().enumerate() {
            let y =
                cw_math::libm::cos((i as f64 / f64::from(count) + 0.25) * std::f64::consts::TAU);
            if y != 0.0 && (1e-9 < y || y < -1e-9) {
                if y <= 0.0 {
                    neg *= cw_math::libm::pow(span, -y);
                    neg_w -= y;
                } else {
                    pos *= cw_math::libm::pow(span, y);
                    pos_w += y;
                }
            }
        }
        if 0.0 < neg_w {
            neg = cw_math::libm::pow(neg, 1.0 / neg_w);
        }
        if 0.0 < pos_w {
            pos = cw_math::libm::pow(pos, 1.0 / pos_w);
        }
        (neg, pos)
    }

    /// For a node on two creased edges `(c0, c1)`: the interval across and
    /// length of each (`[I0, |c0|, |c1|, I1]`) and the values at their far
    /// ends.
    fn crease_spans(&self, node: i32, c0: i32, c1: i32, across: &[f64]) -> ([f64; 4], f64, f64) {
        let leaving = |pair: i32| {
            let edge = &self.edges[pair as usize];
            if edge.node[0] == node {
                2 * pair
            } else {
                2 * pair + 1
            }
        };
        let far = |pair: i32| {
            let edge = &self.edges[pair as usize];
            if edge.node[0] == node {
                edge.node[1]
            } else {
                edge.node[0]
            }
        };
        let spans = [
            across_at(across, leaving(c0)),
            self.edge_length(c0),
            self.edge_length(c1),
            across_at(across, leaving(c1)),
        ];
        (spans, self.node_value(far(c0)), self.node_value(far(c1)))
    }

    /// The new value at node `n`, or `None` where the vertex rule does not
    /// apply (a node with only one crease, or a border node with too few
    /// faces round it).
    pub(crate) fn vertex_point(&self, n: i32, across: &[f64], rules: Rules) -> Option<f64> {
        let node = usize::try_from(n).ok().and_then(|i| self.nodes.get(i));
        if let Some(node) = node
            && node.flags & NODE_SHARP != 0
        {
            return Some(node.value);
        }
        let value = self.node_value(n);
        if let Some(&(c0, c1)) = self.creases.get(&n) {
            if c0 < 0 || c1 < 0 {
                return None;
            }
            let ([ia, la, lb, ib], va, vb) = self.crease_spans(n, c0, c1, across);
            if la == 0.0 && lb == 0.0 {
                return Some(value);
            }
            let s1 = lb + la;
            let k1 = if 0.0 < s1 { 0.5 / s1 } else { 1.0 };
            let s2 = ia + la + lb;
            let k2 = if 0.0 < s2 { 0.5 / s2 } else { 1.0 };
            let s3 = s1 + ib;
            let k3 = if 0.0 < s3 { 0.5 / s3 } else { 1.0 };
            let wa = (la + la + lb) * k1;
            let wb = lb + lb + la;
            return Some(
                ((ib + ib + wb) * wa * k3 + (ia + ia + la) * lb * k1 * k2) * value
                    + wb * lb * k1 * k2 * va
                    + wa * la * k3 * vb,
            );
        }
        let start = node.map_or(NONE, |node| node.half_edge);
        // The faces (or, from behaviour version 5, the spokes) round the
        // node, and whether it is on the border.
        let newer = rules.behavior_version >= 5_000_000;
        let mut counted = 0;
        let mut border = false;
        let mut h = start;
        loop {
            if self.face_of(h) == NONE {
                border = true;
                if newer {
                    counted += 1;
                }
            } else {
                counted += 1;
            }
            h = self.next(Self::twin_or_none(h));
            if h == start || h == NONE {
                break;
            }
        }
        if border && counted <= if newer { 3 } else { 2 } {
            return None;
        }
        let list = self.spoke_list_from(start);
        let count = list.len() as i32;
        let span = |j: i32| list[j.rem_euclid(count.max(1)) as usize].1;
        let (mut s_fe, mut s_w, mut s_e, mut s_ww) = (0.0, 0.0, 0.0, 0.0);
        for cur in 0..count {
            let prev = cur - 1;
            let h = list[cur as usize].0;
            let f = if h == NONE { NONE } else { self.face_of(h) };
            let face = if f == NONE {
                0.0
            } else {
                self.face_point(f, across)
            };
            let mid = if h == NONE {
                0.0
            } else {
                self.edge_mid(h >> 1, across)
            };
            let (a, b) = match rules.star_rule {
                0 => (span(prev - 1), span(prev + 2)),
                POLAR => {
                    let t = list[prev.rem_euclid(count) as usize].0;
                    (
                        across_at(across, Self::twin_or_none(t)),
                        across_at(across, Self::twin_or_none(h)),
                    )
                }
                _ => (0.0, 0.0),
            };
            let top = if b <= a { a } else { b };
            let side = if h == NONE {
                span((prev + 3) % 4)
            } else {
                across_at(across, Self::twin_or_none(h))
            };
            let (c, d) = match rules.star_rule {
                0 => (span(prev + 2), span(prev)),
                POLAR => {
                    let (neg, pos) = self.polar_spans(h);
                    (neg, pos)
                }
                _ => (0.0, 0.0),
            };
            let pair_span = c + d;
            let far = if pair_span <= side + side {
                side + side
            } else {
                pair_span
            };
            s_fe = s_fe + b * a * face + pair_span * side * mid;
            s_w = s_w + top * face + far * mid;
            s_e = s_e + b * a + pair_span * side;
            s_ww = s_ww + top + far;
        }
        let nf = f64::from(count);
        let rest = value * ((nf - 3.0) / nf);
        if s_e == 0.0 {
            if s_ww != 0.0 {
                return Some((3.0 / nf) * s_w / s_ww + rest);
            }
            return Some(value);
        }
        Some((3.0 / nf) * s_fe / s_e + rest)
    }
}

impl PatchMesh {
    /// The half-edge whose successor is `h`, found by walking the loop `h`
    /// is on.
    fn before(&self, h: i32) -> i32 {
        let mut cur = h;
        let mut steps = 2 * self.edges.len() + 1;
        loop {
            let after = self.next(cur);
            if after == h || after == NONE || steps == 0 {
                return cur;
            }
            cur = after;
            steps -= 1;
        }
    }

    fn new_node(&mut self) -> i32 {
        let index = self.nodes.len() as i32;
        self.nodes.push(super::PatchNode {
            half_edge: NONE,
            value: 0.0,
            flags: 0,
        });
        index
    }

    fn new_pair(&mut self, length: f64) -> i32 {
        let index = self.edges.len() as i32;
        self.edges.push(super::PatchEdge {
            length,
            face: [NONE; 2],
            next: [NONE; 2],
            node: [NONE; 2],
            prev: [NONE; 2],
            flags: 0x7fff_7fff,
        });
        index
    }

    fn set_face(&mut self, h: i32, face: i32) {
        if let Some(edge) = usize::try_from(h >> 1)
            .ok()
            .and_then(|p| self.edges.get_mut(p))
        {
            edge.face[(h & 1) as usize] = face;
        }
    }

    fn face_start(&self, f: i32) -> i32 {
        usize::try_from(f)
            .ok()
            .and_then(|f| self.faces.get(f))
            .copied()
            .unwrap_or(NONE)
    }

    fn set_face_start(&mut self, f: i32, h: i32) {
        if let Some(slot) = usize::try_from(f).ok().and_then(|f| self.faces.get_mut(f)) {
            *slot = h;
        }
    }

    /// Splits edge `e` at a new node, halving its length; the new edge
    /// carries the far half. Returns the new node.
    pub(crate) fn split_edge(&mut self, e: i32) -> i32 {
        let h0 = 2 * e;
        let h1 = 2 * e + 1;
        let far = self.node_of(h1);
        let before_h1 = self.before(h1);
        let n = self.new_node();
        let f = self.new_pair(-1.0);
        let flags = self.edges[e as usize].flags;
        self.edges[f as usize].flags = flags;
        let g0 = 2 * f;
        let g1 = 2 * f + 1;
        let after_h0 = self.next(h0);
        self.set_next(g0, after_h0);
        self.set_next(g1, h1);
        self.set_next(h0, g0);
        self.set_next(before_h1, g1);
        self.set_node(g0, n);
        self.set_node(h1, n);
        self.set_node(g1, far);
        let face0 = self.face_of(h0);
        self.set_face(g0, face0);
        let face1 = self.face_of(h1);
        self.set_face(g1, face1);
        self.edges[e as usize].length *= 0.5;
        let half = self.edges[e as usize].length;
        self.edges[f as usize].length = half;
        self.nodes[n as usize].half_edge = g0;
        if face1 != NONE && self.face_start(face1) == h1 {
            self.set_face_start(face1, g1);
        }
        if let Some(node) = usize::try_from(far)
            .ok()
            .and_then(|i| self.nodes.get_mut(i))
            && node.half_edge == h1
        {
            node.half_edge = g1;
        }
        if flags & EDGE_CREASED != 0 {
            self.creases.insert(n, (e, f));
            if let Some(&(a, b)) = self.creases.get(&far) {
                let pair = if a == e { (f, b) } else { (a, f) };
                let held = if a == e { a } else { b };
                if held >= 0 {
                    self.creases.insert(far, pair);
                }
            }
        }
        n
    }

    /// Joins the origins of half-edges `a` and `b` of one face with a new
    /// edge of length `length`, splitting the face; the part holding the
    /// face's first half-edge keeps the face. Returns the joining edge, or
    /// the existing one where the two already follow each other.
    pub(crate) fn connect(&mut self, a: i32, b: i32, length: f64) -> i32 {
        if self.next(a) == b {
            return Self::pair_of(a);
        }
        if self.next(b) == a {
            return Self::pair_of(b);
        }
        let face = self.face_of(a);
        let first = self.face_start(face);
        let (mut pa, mut pb) = (NONE, NONE);
        let mut seen_b = false;
        let mut flag = false;
        let mut h = a;
        let mut steps = 2 * self.edges.len();
        loop {
            let after = self.next(h);
            if after == a {
                pa = h;
            }
            if after == b {
                pb = h;
            }
            if h == b {
                seen_b = true;
            }
            if h == first {
                flag = seen_b;
            }
            if after == a || steps == 0 {
                break;
            }
            steps -= 1;
            h = after;
        }
        let (a, b, pa, pb) = if flag { (b, a, pb, pa) } else { (a, b, pa, pb) };
        let e = self.new_pair(length);
        let new_face = self.faces.len() as i32;
        self.faces.push(NONE);
        let g0 = 2 * e;
        let g1 = 2 * e + 1;
        self.set_face(g0, face);
        let node_b = self.node_of(b);
        self.set_node(g0, node_b);
        let node_a = self.node_of(a);
        self.set_node(g1, node_a);
        self.set_next(g0, a);
        self.set_next(g1, b);
        self.set_next(pa, g1);
        self.set_next(pb, g0);
        let mut h = g1;
        let mut steps = 2 * self.edges.len();
        loop {
            self.set_face(h, new_face);
            h = self.next(h);
            if h == g1 || h == NONE || steps == 0 {
                break;
            }
            steps -= 1;
        }
        self.set_face_start(new_face, g1);
        e
    }

    /// The first half-edge after walking face `f`'s loop on from its first
    /// one to `node`'s, or back to the start.
    fn walk_to_node(&self, f: i32, node: i32) -> i32 {
        let start = self.face_start(f);
        let mut h = start;
        loop {
            h = self.next(h);
            if h == NONE || h == start || self.node_of(h) == node {
                return h;
            }
        }
    }

    /// Splits each of the first `face_count` faces through the new nodes
    /// on its sides (from `node_count` on): a face with two is cut in two,
    /// one with four into four round a new middle node, any other into one
    /// part per new node round a new irregular middle node. Returns each
    /// face's middle node, `-1` where none was made.
    fn split_faces(&mut self, face_count: usize, node_count: i32) -> Vec<i32> {
        let mut middles = vec![NONE; face_count];
        for f in 0..face_count as i32 {
            let start = self.face_start(f);
            let mut list = Vec::new();
            if start != NONE {
                let mut h = start;
                loop {
                    if node_count <= self.node_of(h) {
                        list.push(h);
                    }
                    h = self.next(h);
                    if h == start || h == NONE {
                        break;
                    }
                }
            }
            match list.len() {
                0 | 1 => {}
                2 => {
                    let len = self.edge_length(Self::pair_of(self.next(list[0])));
                    self.connect(list[0], list[1], len);
                }
                4 => {
                    let d = self.edge_length(Self::pair_of(list[1]));
                    let joined = self.connect(list[0], list[2], d + d);
                    let other = self.edges[joined as usize].face[1];
                    let c = self.split_edge(joined);
                    middles[f as usize] = c;
                    let h = self.walk_to_node(f, c);
                    let d2 = self.edge_length(Self::pair_of(self.next(h)));
                    self.connect(list[3], h, d2);
                    let h = self.walk_to_node(other, c);
                    self.connect(list[1], h, d2);
                }
                _ => {
                    let d = self.edge_length(Self::pair_of(list[0]));
                    let joined = self.connect(list[0], list[1], d + d);
                    let c = self.split_edge(joined);
                    middles[f as usize] = c;
                    self.nodes[c as usize].flags |= super::NODE_IRREGULAR;
                    for &h in &list[2..] {
                        let q = self.walk_to_node(self.face_of(h), c);
                        self.connect(q, h, d);
                    }
                }
            }
        }
        middles
    }

    /// Makes each part of the first `face_count` faces start at the
    /// half-edge leaving its corner of the old face.
    fn reseat_faces(&mut self, face_count: usize) {
        for f in 0..face_count as i32 {
            let h = self.face_start(f);
            let p = self.prev(h);
            let len_h = self.edge_length(Self::pair_of(h));
            let len_p = self.edge_length(Self::pair_of(p));
            if len_h != 0.0 && len_p != 0.0 {
                let q = self.prev(p);
                let c = self.node_of(q);
                if self.valence(c) == 4 {
                    let t = Self::twin_or_none(q);
                    let u = self.next(Self::twin_or_none(self.next(h)));
                    let w = self.next(Self::twin_or_none(self.next(t)));
                    let (ft, fu, fw) = (self.face_of(t), self.face_of(u), self.face_of(w));
                    self.set_face_start(ft, t);
                    self.set_face_start(fu, u);
                    self.set_face_start(fw, w);
                } else if c != NONE {
                    let start = self.nodes[c as usize].half_edge;
                    let mut k = start;
                    loop {
                        let to = self.next(self.next(k));
                        let fk = self.face_of(k);
                        self.set_face_start(fk, to);
                        k = Self::twin_or_none(self.prev(k));
                        if k == start || k == NONE {
                            break;
                        }
                    }
                }
                continue;
            }
            if len_h != 0.0 {
                let b = self.next(Self::twin_or_none(self.next(h)));
                let fb = self.face_of(b);
                self.set_face_start(fb, b);
            }
            if len_p != 0.0 {
                let x = Self::twin_or_none(self.prev(p));
                let fx = self.face_of(x);
                self.set_face_start(fx, x);
            }
        }
    }

    /// The topology of one refinement step: every edge with a length is
    /// split at a new node and the old faces are cut through those nodes.
    /// Returns the new node of each old face and of each old edge.
    pub(crate) fn split_topology(&mut self) -> (Vec<i32>, Vec<i32>) {
        for node in &mut self.nodes {
            node.flags &= !super::NODE_NEAR_POLYGON;
        }
        let face_count = self.faces.len();
        let node_count = self.nodes.len() as i32;
        let edge_count = self.edges.len();
        let mut on_edges = vec![NONE; edge_count];
        for (e, slot) in on_edges.iter_mut().enumerate() {
            if self.edges[e].length != 0.0 {
                *slot = self.split_edge(e as i32);
            }
        }
        let middles = self.split_faces(face_count, node_count);
        self.reseat_faces(face_count);
        (middles, on_edges)
    }

    /// One refinement step of the patch's blend: the new values of every
    /// face, edge and node worked out on the old mesh, then written onto
    /// the split one.
    pub(crate) fn refine_step(&mut self, rules: Rules, tol: f64) {
        let across = self.across_intervals(rules.star_rule);
        let face_values: Vec<f64> = (0..self.faces.len() as i32)
            .map(|f| self.face_point(f, &across))
            .collect();
        let mut edge_values: Vec<f64> = (0..self.edges.len() as i32)
            .map(|e| self.edge_point(e, &across).unwrap_or(0.0))
            .collect();
        let mut node_values: Vec<f64> = (0..self.nodes.len() as i32)
            .map(|n| self.vertex_point(n, &across, rules).unwrap_or(0.0))
            .collect();
        // A partial ring has no two-sided subdivision stencil. Split its
        // four-spoke basis by knot insertion along each real patch edge.
        let (spans, marks) = self.home_spans(self.nodes[self.home as usize].half_edge, self.slot);
        if let Some(knots) = crate::knots::KnotVectors::from_spokes(
            &spans.iter().map(|s| s.1).collect::<Vec<_>>(),
            &marks,
        ) {
            let kv = crate::refine::RecordVectors::from_knots(&knots);
            let mut center = [1.0, 1.0];
            let mut split = [false; 2];
            let mut moves = vec![];
            for j in 0..4 {
                let (h, x) = spans[2 * j];
                if h < 0 || x <= 0. {
                    continue;
                }
                let d = [0, 3, 2, 1][j];
                let (kept, moved, mut other) = kv.clone().insert_knot(d, 0, x * 0.5, tol);
                if split[d % 2] {
                    // Inserting the opposite knot also sends part of the
                    // first split's outer function back to the centre.
                    let mut first = kv.clone();
                    let step = first.span(d ^ 2, 0) * 0.5;
                    let (a, b, mut outer) = first.insert_knot(d ^ 2, 0, step, tol);
                    let (inner, _, _) = first.insert_knot(d, 0, x * 0.5, tol);
                    let (_, back, _) = outer.insert_knot(d, 1, x * 0.5, tol);
                    center[d % 2] = a * inner + b * back;
                } else {
                    center[d % 2] = kept;
                    split[d % 2] = true;
                }
                let adjacent = if spans[2 * j + 1].0 >= 0 {
                    let (_, extra, _) = other.insert_knot(d, 1, spans[2 * j + 1].1 * 0.5, tol);
                    moved * extra
                } else {
                    0.
                };
                moves.push((h, d, moved, adjacent));
            }
            if self.vertex_point(self.home, &across, rules).is_none() {
                node_values[self.home as usize] = center[0] * center[1];
            }
            for (h, d, m, a) in moves {
                let e = h >> 1;
                if self.edge_point(e, &across).is_none() {
                    edge_values[e as usize] = m * center[1 - d % 2];
                }
                let n = self.node_of(h ^ 1);
                if self.vertex_point(n, &across, rules).is_none() {
                    node_values[n as usize] = a * center[1 - d % 2];
                }
            }
        }
        let (middles, on_edges) = self.split_topology();
        for (f, &n) in middles.iter().enumerate() {
            if n != NONE {
                self.nodes[n as usize].value = face_values[f];
            }
        }
        for (e, &n) in on_edges.iter().enumerate() {
            if n != NONE {
                self.nodes[n as usize].value = edge_values[e];
            }
        }
        for (n, &v) in node_values.iter().enumerate() {
            self.nodes[n].value = v;
        }
    }
}
