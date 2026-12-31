//! Airwires: a board signal's unrouted connections, worked out again as they are when
//! the signal's polygons are poured on opening a board.
//!
//! Each copper object of the signal stands at a vertex per layer: a wire end on its
//! layer, a via or a through pad on every used layer it spans (those vertices linked to
//! each other), a surface pad on its layer. A wire links the vertices at its two ends.
//! The connected pieces of that graph are the signal's parts. The vertices that stand
//! for a via or pad, and wire ends that no other wire meets, are the nodes, one per
//! point in a part.
//!
//! Parts are then joined where a node lies inside the box of a surface pad on the pad's
//! layer (a wire end on that layer, a via or through pad, or a surface pad on that
//! layer), where contacts of one element share a route tag, and where nodes are reached
//! by one poured island or by islands that touch.
//!
//! The airwires are the shortest tree joining the parts, measured by the sum of the x
//! and y distances between nodes; of equal pairs the one whose nodes come first, nodes
//! ordered by x then y, is taken. An airwire between two nodes at one point is not
//! kept. A signal that already has airwires keeps those the tree still has, loses the
//! rest, and gets the missing ones after its other objects.

use std::collections::{HashMap, HashSet};

use super::cam::board_dxf::{
    Contacts, PourIslands, contact_flags, contacts_off, msvc_order_by, path_of, rot_flags,
    signal_copper,
};
use super::number::{mm_text_to_units, units_to_mm_text};
use super::xml::{Element, Node, XmlDocument};
use crate::clipper::{ClipType, Clipper, IntPoint, Path, Paths, PolyFillType, PolyType};
use crate::outline::{self, Piece, Transform};

type Xy = (i32, i32);
type Key = (i32, i32, u16);

/// The layer airwires are drawn on.
const AIRWIRE: u16 = 19;

/// Up to this many nodes every pair of nodes in different parts is a candidate.
const ALL_PAIRS: usize = 500;

fn unit(e: &Element, k: &str) -> Option<i32> {
    e.attr(k).and_then(mm_text_to_units)
}

fn layer_of(e: &Element) -> Option<u16> {
    e.attr("layer")?.parse().ok()
}

/// A via's layer span, `1-16` when it has none.
fn extent(e: &Element) -> (u16, u16) {
    e.attr("extent")
        .and_then(|x| {
            let (a, b) = x.split_once('-')?;
            Some((a.trim().parse().ok()?, b.trim().parse().ok()?))
        })
        .unwrap_or((1, 16))
}

/// What stands at a vertex.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Item {
    /// A via spanning the layers from the first to the second.
    Via(u16, u16),
    /// A through-hole pad.
    Pad,
    /// A surface pad on its layer, with its box (x and y low, x and y high).
    Smd(u16, [i32; 4]),
}

/// The signal's objects as a graph of vertices joined by edges, each edge counting
/// the wires along it (none for the links between a via's or pad's layers).
#[derive(Default)]
struct Graph {
    index: HashMap<Key, usize>,
    keys: Vec<Key>,
    items: Vec<Vec<Item>>,
    edges: HashMap<(usize, usize), u32>,
    incident: Vec<Vec<(usize, usize)>>,
}

impl Graph {
    fn vertex(&mut self, k: Key) -> usize {
        if let Some(&i) = self.index.get(&k) {
            return i;
        }
        let i = self.keys.len();
        self.index.insert(k, i);
        self.keys.push(k);
        self.items.push(Vec::new());
        self.incident.push(Vec::new());
        i
    }

    fn edge(&mut self, a: usize, b: usize, wires: u32) {
        let e = (a.min(b), a.max(b));
        if let Some(n) = self.edges.get_mut(&e) {
            *n += wires;
            return;
        }
        self.edges.insert(e, wires);
        self.incident[a].push(e);
        if b != a {
            self.incident[b].push(e);
        }
    }

    /// The wires meeting at vertex `v`.
    fn wires(&self, v: usize) -> u32 {
        self.incident[v].iter().map(|e| self.edges[e]).sum()
    }

    /// An object at `at` on every used layer from `first` to `last`, each layer's
    /// vertex linked to the one before.
    fn span(&mut self, at: Xy, stack: &[u16], first: u16, last: u16, item: Item) {
        let mut prev = None;
        for &l in stack.iter().filter(|&&l| first <= l && l <= last) {
            let v = self.vertex((at.0, at.1, l));
            self.items[v].push(item);
            if let Some(p) = prev {
                self.edge(p, v, 0);
            }
            prev = Some(v);
        }
    }
}

/// A contact as placed on the board: its centre and, for a surface pad, its layer
/// and box.
struct Placed {
    at: Xy,
    smd: Option<(u16, [i32; 4])>,
}

fn place(board: &Element, element: &str, pad: &str) -> Option<Placed> {
    let el = board
        .child("elements")?
        .children_named("element")
        .find(|e| e.attr("name") == Some(element))?;
    let pkg = board
        .child("libraries")?
        .children_named("library")
        .find(|l| l.attr("name") == el.attr("library"))?
        .child("packages")?
        .children_named("package")
        .find(|k| k.attr("name") == el.attr("package"))?;
    let ef = rot_flags(el.attr("rot"));
    let t = Transform::new(ef, (unit(el, "x")?, unit(el, "y")?), None);
    if let Some(s) = pkg
        .children_named("smd")
        .find(|s| s.attr("name") == Some(pad))
    {
        let own = layer_of(s)?;
        let layer = if ef & 0x1000 == 0 {
            own
        } else if own == 1 {
            16
        } else {
            1
        };
        let at = t.apply((unit(s, "x")?, unit(s, "y")?));
        let (hx, hy) = (unit(s, "dx")? / 2, unit(s, "dy")? / 2);
        let r = Transform::new(contact_flags(s.attr("rot"), el.attr("rot")), at, None);
        let mut corners = vec![r.apply((-hx, -hy)), r.apply((hx, hy))];
        if r.flags & 0x3ff != 0 {
            corners.extend([r.apply((-hx, hy)), r.apply((hx, -hy))]);
        }
        let b = corners
            .iter()
            .fold([i32::MAX, i32::MAX, i32::MIN, i32::MIN], |b, &(x, y)| {
                [b[0].min(x), b[1].min(y), b[2].max(x), b[3].max(y)]
            });
        return Some(Placed {
            at,
            smd: Some((layer, b)),
        });
    }
    let p = pkg
        .children_named("pad")
        .find(|p| p.attr("name") == Some(pad))?;
    Some(Placed {
        at: t.apply((unit(p, "x")?, unit(p, "y")?)),
        smd: None,
    })
}

/// A union of parts, a joined part pointing at the lower one.
struct Union(Vec<usize>);

impl Union {
    fn find(&mut self, mut a: usize) -> usize {
        while self.0[a] != a {
            self.0[a] = self.0[self.0[a]];
            a = self.0[a];
        }
        a
    }
    fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b)] = a.min(b);
        }
    }
}

/// One poured island: its outer contour and its holes.
struct Island {
    outer: Path,
    holes: Paths,
}

impl Island {
    /// Whether `p` lies in the island's copper, its edge included.
    fn holds(&self, p: Xy) -> bool {
        let q = IntPoint::new(i64::from(p.0), i64::from(p.1));
        crate::clipper::point_in_polygon(q, &self.outer) != 0
            && self
                .holes
                .iter()
                .all(|h| crate::clipper::point_in_polygon(q, h) != 1)
    }

    fn paths(&self) -> Paths {
        let mut all = vec![self.outer.clone()];
        all.extend(self.holes.iter().cloned());
        all
    }

    /// Whether the island's copper and `shape` overlap.
    fn meets(&self, shape: &Paths) -> bool {
        let mut c = Clipper::new(0);
        if c.add_paths(&self.paths(), PolyType::Subject, true).is_err()
            || c.add_paths(shape, PolyType::Clip, true).is_err()
        {
            return false;
        }
        c.execute(
            ClipType::Intersection,
            PolyFillType::NonZero,
            PolyFillType::NonZero,
        )
        .ok()
        .flatten()
        .is_some_and(|r| !r.is_empty())
    }
}

/// A pour's contours split into islands, each hole given to the smallest island
/// around it.
fn islands(copper: &Paths) -> Vec<Island> {
    let mut out: Vec<Island> = copper
        .iter()
        .filter(|p| crate::clipper::orientation(p))
        .map(|p| Island {
            outer: p.clone(),
            holes: Vec::new(),
        })
        .collect();
    for h in copper.iter().filter(|p| !crate::clipper::orientation(p)) {
        let Some(&first) = h.first() else { continue };
        let home = out
            .iter()
            .enumerate()
            .filter(|(_, i)| crate::clipper::point_in_polygon(first, &i.outer) != 0)
            .min_by(|a, b| {
                crate::clipper::area(&a.1.outer)
                    .abs()
                    .total_cmp(&crate::clipper::area(&b.1.outer).abs())
            })
            .map(|(k, _)| k);
        if let Some(k) = home {
            out[k].holes.push(h.clone());
        }
    }
    out
}

/// A wire's copper as a closed outline.
fn wire_copper(w: &Element) -> Option<Paths> {
    let curve = w
        .attr("curve")
        .and_then(|v| v.parse::<f64>().ok())
        .unwrap_or(0.0);
    let cap = if w.attr("cap") == Some("flat") { 0 } else { 1 };
    let shape = outline::WireShape {
        start: (unit(w, "x1")?, unit(w, "y1")?),
        end: (unit(w, "x2")?, unit(w, "y2")?),
        width: unit(w, "width")?,
        curve: (curve * 1e6).round() as i32,
        styles: outline::CapStyles {
            end_cap: cap,
            join: 1,
            setting: 16,
        },
    };
    let caps = outline::wire_caps(cap, 1, 16, None, curve);
    let flags = if curve == 0.0 {
        0
    } else {
        outline::ARC_BY_COUNT
    };
    Some(
        outline::wire_outline(&shape, 0, flags, caps)
            .into_iter()
            .filter_map(|p| match p {
                Piece::Contour(c) => Some(path_of(&c)),
                _ => None,
            })
            .collect(),
    )
}

/// The points each island group of `signal` reaches: per group, the via centres in
/// its copper, the ends of wires on its layer that overlap it, and the centres of
/// contacts in or overlapping it. Islands of one layer that overlap are one group.
fn island_points(doc: &XmlDocument, signal: &Element, pours: &[(i32, Paths)]) -> Vec<HashSet<Xy>> {
    let name = signal.attr("name");
    let mut groups: Vec<(i32, Vec<Island>, HashSet<Xy>)> = Vec::new();
    for (layer, copper) in pours {
        let layer = *layer;
        let mut contacts = Contacts::default();
        let mut sink = Clipper::new(0);
        contacts_off(doc, layer, &mut sink, name, 0, 0, &mut contacts);
        for island in islands(copper) {
            let mut points = HashSet::new();
            for w in signal.children_named("wire") {
                if layer_of(w).map(i32::from) != Some(layer) {
                    continue;
                }
                if let Some(c) = wire_copper(w)
                    && island.meets(&c)
                    && let (Some(x1), Some(y1), Some(x2), Some(y2)) =
                        (unit(w, "x1"), unit(w, "y1"), unit(w, "x2"), unit(w, "y2"))
                {
                    points.insert((x1, y1));
                    points.insert((x2, y2));
                }
            }
            for v in signal.children_named("via") {
                let (a, b) = extent(v);
                if !(i32::from(a)..=i32::from(b)).contains(&layer) {
                    continue;
                }
                if let (Some(x), Some(y)) = (unit(v, "x"), unit(v, "y"))
                    && island.holds((x, y))
                {
                    points.insert((x, y));
                }
            }
            for (k, &(at, _, _)) in contacts.centres.iter().enumerate() {
                if island.holds(at) || contacts.outlines.get(k).is_some_and(|o| island.meets(o)) {
                    points.insert(at);
                }
            }
            // An island overlapping islands already met on this layer joins their group.
            let mut joined: Option<usize> = None;
            let mut g = 0;
            while g < groups.len() {
                let touches =
                    groups[g].0 == layer && groups[g].1.iter().any(|o| island.meets(&o.paths()));
                if !touches {
                    g += 1;
                    continue;
                }
                match joined {
                    None => {
                        joined = Some(g);
                        g += 1;
                    }
                    Some(j) => {
                        let (_, isl, pts) = groups.remove(g);
                        groups[j].1.extend(isl);
                        groups[j].2.extend(pts);
                    }
                }
            }
            match joined {
                Some(j) => {
                    groups[j].1.push(island);
                    groups[j].2.extend(points);
                }
                None => groups.push((layer, vec![island], points)),
            }
        }
    }
    groups.into_iter().map(|(_, _, p)| p).collect()
}

/// The airwires `signal` has once worked out again, each from the node first in x
/// then y order to the other.
fn airwires(
    board: &Element,
    stack: &[u16],
    signal: &Element,
    reached: &[HashSet<Xy>],
) -> Vec<(Xy, Xy)> {
    let mut g = Graph::default();
    let mut tags: Vec<(Xy, (String, String))> = Vec::new();
    for e in signal.elements() {
        match e.name.as_str() {
            "wire" => {
                let Some(l) = layer_of(e) else { continue };
                if l == AIRWIRE {
                    continue;
                }
                let (Some(x1), Some(y1), Some(x2), Some(y2)) =
                    (unit(e, "x1"), unit(e, "y1"), unit(e, "x2"), unit(e, "y2"))
                else {
                    continue;
                };
                let a = g.vertex((x1, y1, l));
                let b = g.vertex((x2, y2, l));
                g.edge(a, b, 1);
            }
            "via" => {
                let (Some(x), Some(y)) = (unit(e, "x"), unit(e, "y")) else {
                    continue;
                };
                let (a, b) = extent(e);
                g.span((x, y), stack, a, b, Item::Via(a, b));
            }
            "contactref" => {
                let (Some(el), Some(pad)) = (e.attr("element"), e.attr("pad")) else {
                    continue;
                };
                let Some(p) = place(board, el, pad) else {
                    continue;
                };
                match p.smd {
                    Some((l, b)) => {
                        let v = g.vertex((p.at.0, p.at.1, l));
                        g.items[v].push(Item::Smd(l, b));
                    }
                    None => g.span(p.at, stack, 0, u16::MAX, Item::Pad),
                }
                let tag = match e.attr("routetag").filter(|t| !t.is_empty()) {
                    Some(t) => Some(t.to_owned()),
                    None => (e.attr("route") == Some("any")).then(|| "?".to_owned()),
                };
                if let Some(t) = tag {
                    tags.push((p.at, (el.to_owned(), t)));
                }
            }
            _ => {}
        }
    }

    // The parts, and their nodes one per point.
    let n = g.keys.len();
    let mut part = vec![usize::MAX; n];
    let mut nodes: Vec<(i32, i32, usize)> = Vec::new();
    let mut parts = 0;
    for start in 0..n {
        if part[start] != usize::MAX {
            continue;
        }
        let mut queue = vec![start];
        part[start] = parts;
        let mut k = 0;
        while k < queue.len() {
            let v = queue[k];
            k += 1;
            for &(a, b) in &g.incident[v] {
                let w = if a == v { b } else { a };
                if part[w] == usize::MAX {
                    part[w] = parts;
                    queue.push(w);
                }
            }
        }
        let mut seen = HashSet::new();
        for &v in &queue {
            let (x, y, _) = g.keys[v];
            if (!g.items[v].is_empty() || g.wires(v) == 1) && seen.insert((x, y)) {
                nodes.push((x, y, parts));
            }
        }
        parts += 1;
    }
    nodes.sort_unstable();

    // Parts joined by surface pads, route tags and poured islands.
    let mut at: HashMap<Xy, usize> = HashMap::new();
    for &(x, y, c) in &nodes {
        at.insert((x, y), c);
    }
    let mut u = Union((0..parts).collect());
    for points in reached {
        let mut first = None;
        for &(x, y, c) in &nodes {
            if points.contains(&(x, y)) {
                match first {
                    None => first = Some(c),
                    Some(f) => u.join(f, c),
                }
            }
        }
    }
    for (v, items) in g.items.iter().enumerate() {
        for &item in items {
            let Item::Smd(layer, b) = item else { continue };
            let (sx, sy, _) = g.keys[v];
            let Some(&own) = at.get(&(sx, sy)) else {
                continue;
            };
            for (w, &(x, y, l)) in g.keys.iter().enumerate() {
                if (x, y, l) == (sx, sy, layer) || x < b[0] || x > b[2] || y < b[1] || y > b[3] {
                    continue;
                }
                let joins = if g.items[w].is_empty() {
                    l == layer && g.wires(w) > 0
                } else {
                    g.items[w].iter().any(|i| match *i {
                        Item::Via(a, z) => a <= layer && layer <= z,
                        Item::Pad => true,
                        Item::Smd(o, _) => o == layer,
                    })
                };
                if joins && let Some(&c) = at.get(&(x, y)) {
                    u.join(own, c);
                }
            }
        }
    }
    let mut group: HashMap<(String, String), usize> = HashMap::new();
    for (p, key) in tags {
        let Some(&c) = at.get(&p) else { continue };
        match group.get(&key) {
            Some(&f) => u.join(f, c),
            None => {
                group.insert(key, c);
            }
        }
    }
    for node in &mut nodes {
        node.2 = u.find(node.2);
    }
    let count = nodes.iter().map(|n| n.2).collect::<HashSet<_>>().len();
    if count < 2 {
        return Vec::new();
    }

    // The shortest tree over the candidate pairs.
    let mut pairs = candidates(&g.keys, &nodes, count);
    pairs.sort_unstable();
    let mut tree = Union((0..parts).collect());
    let mut out = Vec::new();
    let mut taken = 0;
    for (_, i, j) in pairs {
        if taken + 1 >= count {
            break;
        }
        let (a, b) = (tree.find(nodes[i].2), tree.find(nodes[j].2));
        if a != b {
            tree.0[b] = a;
            taken += 1;
            let (p, q) = ((nodes[i].0, nodes[i].1), (nodes[j].0, nodes[j].1));
            if p != q {
                out.push((p, q));
            }
        }
    }
    out
}

/// The sum of the x and y distances between two nodes.
fn distance(a: (i32, i32, usize), b: (i32, i32, usize)) -> i64 {
    (i64::from(a.1) - i64::from(b.1)).abs() + (i64::from(a.0) - i64::from(b.0)).abs()
}

/// The pairs of nodes (by index) the tree is chosen from, with their distances.
///
/// With few nodes, or many nodes per part and other than two parts, every pair in
/// different parts. Otherwise each node looks for nodes of other parts within 5, then
/// 20, 100 and 500 mm (straight-line), among the signal's vertices as a spatial index
/// lists them, and stops at the first distance that finds any: with two parts each node
/// of the smaller part takes every such node; with more, each node takes the nearest
/// such node after it, the first listed of equally near ones.
fn candidates(
    vertices: &[Key],
    nodes: &[(i32, i32, usize)],
    parts: usize,
) -> Vec<(i64, usize, usize)> {
    let n = nodes.len();
    let mut pairs = Vec::new();
    if n <= ALL_PAIRS || (parts != 2 && n as f64 / parts as f64 >= 20.0) {
        for i in 0..n {
            for j in i + 1..n {
                if nodes[i].2 != nodes[j].2 {
                    pairs.push((distance(nodes[i], nodes[j]), i, j));
                }
            }
        }
        return pairs;
    }
    let mut index = RTree::default();
    for &k in vertices {
        index.insert(k);
    }
    let mut at: HashMap<Xy, usize> = HashMap::new();
    for (i, &(x, y, _)) in nodes.iter().enumerate() {
        at.insert((x, y), i);
    }
    // 5, 20, 100 and 500 mm.
    let radii = [1_600_000, 6_400_000, 32_000_000, 160_000_000];
    let near = |i: usize, r: i32| -> Vec<usize> {
        let (x, y, _) = nodes[i];
        index
            .within((x, y), r)
            .into_iter()
            .filter_map(|(vx, vy, _)| at.get(&(vx, vy)).copied())
            .collect()
    };
    if parts == 2 {
        let first = nodes[0].2;
        let size = nodes.iter().filter(|q| q.2 == first).count();
        let other = nodes.iter().find(|q| q.2 != first).map_or(first, |q| q.2);
        let small = if n - size < size { other } else { first };
        for i in (0..n).filter(|&i| nodes[i].2 == small) {
            for &r in &radii {
                let found: Vec<usize> = near(i, r)
                    .into_iter()
                    .filter(|&j| j != i && nodes[j].2 != small)
                    .collect();
                for &j in &found {
                    pairs.push((distance(nodes[i], nodes[j]), i, j));
                }
                if !found.is_empty() {
                    break;
                }
            }
        }
    } else {
        for i in 0..n {
            for &r in &radii {
                let mut best: Option<(i64, usize)> = None;
                for j in near(i, r) {
                    if j > i && nodes[j].2 != nodes[i].2 {
                        let d = distance(nodes[i], nodes[j]);
                        if best.is_none_or(|(b, _)| d < b) {
                            best = Some((d, j));
                        }
                    }
                }
                if let Some((d, j)) = best {
                    pairs.push((d, i, j));
                    break;
                }
            }
        }
    }
    pairs
}

/// A box: x and y low, then x and y high.
type Rect = [i32; 4];

/// One half of a split node: its box and its entries.
type Group<T> = (Rect, Vec<(Rect, T)>);

fn content(b: &Rect) -> f64 {
    f64::from(b[2] - b[0]) * f64::from(b[3] - b[1])
}

fn grow(b: &mut Rect, o: &Rect) {
    b[0] = b[0].min(o[0]);
    b[1] = b[1].min(o[1]);
    b[2] = b[2].max(o[2]);
    b[3] = b[3].max(o[3]);
}

fn grown(b: &Rect, o: &Rect) -> Rect {
    let mut g = *b;
    grow(&mut g, o);
    g
}

fn meets(a: &Rect, b: &Rect) -> bool {
    a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3]
}

/// Most entries a node of the spatial index holds.
const NODE_MAX: usize = 16;
/// Fewest entries a split leaves in a node.
const NODE_MIN: usize = 4;

enum RNode {
    Leaf(Vec<(Rect, Key)>),
    Inner(Vec<(Rect, RNode)>),
}

/// The spatial index of a signal's vertices: an R-tree of at most sixteen entries a
/// node, an entry added under the child whose box grows least (then the smaller box,
/// then the first), an overfull node split quadratically.
struct RTree {
    root: RNode,
}

impl Default for RTree {
    fn default() -> Self {
        Self {
            root: RNode::Leaf(Vec::new()),
        }
    }
}

/// Splits `all` (one more than a node holds) in two: the pair that would waste the
/// most area apart, then the remaining entries from the last, each time the one whose
/// growth of the two boxes differs most, to the box it grows less (then the smaller
/// box, then the group with fewer), a group taking all that are left when it needs them
/// to reach the minimum.
fn split<T>(mut all: Vec<(Rect, T)>) -> (Group<T>, Group<T>) {
    let count = all.len();
    let (mut s1, mut s2) = (0, 1);
    let mut greatest = 0.0;
    for i in 0..count - 1 {
        for j in i + 1..count {
            let free =
                content(&grown(&all[i].0, &all[j].0)) - content(&all[i].0) - content(&all[j].0);
            if greatest < free {
                greatest = free;
                (s1, s2) = (i, j);
            }
        }
    }
    let (a, b) = if s1 < s2 {
        let b = all.swap_remove(s2);
        let a = all.swap_remove(s1);
        (a, b)
    } else {
        let a = all.swap_remove(s1);
        let b = all.swap_remove(s2);
        (a, b)
    };
    let (mut box1, mut box2) = (a.0, b.0);
    let (mut c1, mut c2) = (content(&box1), content(&box2));
    let mut g1 = vec![a];
    let mut g2 = vec![b];
    let mut remaining = all.len();
    while !all.is_empty() {
        let mut pick = all.len() - 1;
        let into_first = if g1.len() + remaining <= NODE_MIN {
            true
        } else if g2.len() + remaining <= NODE_MIN {
            false
        } else {
            let mut greatest = 0.0;
            let (mut inc1, mut inc2) = (0.0, 0.0);
            for k in (0..all.len()).rev() {
                let i1 = content(&grown(&box1, &all[k].0)) - c1;
                let i2 = content(&grown(&box2, &all[k].0)) - c2;
                let diff = if i1 < i2 { i2 - i1 } else { i1 - i2 };
                if greatest < diff {
                    greatest = diff;
                    pick = k;
                    (inc1, inc2) = (i1, i2);
                }
            }
            inc1 < inc2 || (inc1 == inc2 && (c1 < c2 || (c1 == c2 && g1.len() <= g2.len())))
        };
        let e = all.swap_remove(pick);
        if into_first {
            grow(&mut box1, &e.0);
            c1 = content(&box1);
            g1.push(e);
        } else {
            grow(&mut box2, &e.0);
            c2 = content(&box2);
            g2.push(e);
        }
        remaining -= 1;
    }
    ((box1, g1), (box2, g2))
}

impl RTree {
    fn insert(&mut self, k: Key) {
        let r = [k.0, k.1, k.0, k.1];
        if let Some((box1, box2, second)) = Self::add(&mut self.root, r, k) {
            let old = std::mem::replace(&mut self.root, RNode::Inner(Vec::new()));
            self.root = RNode::Inner(vec![(box1, old), (box2, second)]);
        }
    }

    /// Adds `k` under `node`; when the node overflows it keeps one half and the other
    /// is returned with both boxes.
    fn add(node: &mut RNode, r: Rect, k: Key) -> Option<(Rect, Rect, RNode)> {
        match node {
            RNode::Leaf(items) => {
                items.push((r, k));
                if items.len() <= NODE_MAX {
                    return None;
                }
                let ((b1, g1), (b2, g2)) = split(std::mem::take(items));
                *items = g1;
                Some((b1, b2, RNode::Leaf(g2)))
            }
            RNode::Inner(children) => {
                let mut chosen = 0;
                let (mut least_diff, mut least) = (f64::MAX, f64::MAX);
                for (i, (b, _)) in children.iter().enumerate() {
                    let c = content(&grown(b, &r));
                    let diff = c - content(b);
                    if diff < least_diff || (diff == least_diff && c < least) {
                        (least_diff, least, chosen) = (diff, c, i);
                    }
                }
                grow(&mut children[chosen].0, &r);
                if let Some((b1, b2, second)) = Self::add(&mut children[chosen].1, r, k) {
                    children[chosen].0 = b1;
                    children.push((b2, second));
                }
                if children.len() <= NODE_MAX {
                    return None;
                }
                let ((b1, g1), (b2, g2)) = split(std::mem::take(children));
                *children = g1;
                Some((b1, b2, RNode::Inner(g2)))
            }
        }
    }

    /// The vertices within `r` of `c` (edge included), in the order the index lists
    /// those in the square around the circle.
    fn within(&self, c: Xy, r: i32) -> Vec<Key> {
        let q = [c.0 - r, c.1 - r, c.0 + r, c.1 + r];
        let mut out = Vec::new();
        Self::query(&self.root, &q, &mut out);
        let rr = i64::from(r) * i64::from(r);
        out.retain(|&(x, y, _)| {
            let (dx, dy) = (i64::from(x - c.0), i64::from(y - c.1));
            dx * dx + dy * dy <= rr
        });
        out
    }

    fn query(node: &RNode, q: &Rect, out: &mut Vec<Key>) {
        match node {
            RNode::Leaf(items) => {
                out.extend(items.iter().filter(|(b, _)| meets(b, q)).map(|e| e.1))
            }
            RNode::Inner(children) => {
                for (b, c) in children {
                    if meets(b, q) {
                        Self::query(c, q, out);
                    }
                }
            }
        }
    }
}

/// The key a set of airwires is looked up by: the end first in x then y order, then
/// the other.
fn ordered((p, q): (Xy, Xy)) -> (Xy, Xy) {
    if q < p { (q, p) } else { (p, q) }
}

fn airwire_hash(((x1, y1), (x2, y2)): (Xy, Xy)) -> u64 {
    let first = ((i64::from(y1) * 2) ^ i64::from(x1)) as u64;
    let second = ((i64::from(y2) * 2) ^ i64::from(x2)) as u64;
    (second.wrapping_mul(0x9e37_79b9))
        .wrapping_add(first << 6)
        .wrapping_add(first >> 2)
        ^ first
}

/// Works the airwires of each of `board`'s signals that has a polygon out again, from
/// the opened board `source` (polygons poured as it pours them), into `board`.
pub(super) fn update(source: &XmlDocument, board: &mut Element) {
    let Some(src) = source.root.path(&["drawing", "board"]) else {
        return;
    };
    let setup = src
        .child("designrules")
        .and_then(|r| {
            r.children_named("param")
                .filter(|p| p.attr("name") == Some("layerSetup"))
                .last()
        })
        .and_then(|p| p.attr("value"))
        .unwrap_or("(1*16)");
    let stack: Vec<u16> = crate::stackup::layer_setup_layers(setup)
        .into_iter()
        .filter_map(|l| u16::try_from(l).ok())
        .collect();
    let (Some(&lo), Some(&hi)) = (stack.first(), stack.last()) else {
        return;
    };
    let Some(signals) = src.child("signals") else {
        return;
    };
    let poured: Vec<&Element> = signals
        .children_named("signal")
        .filter(|s| s.child("polygon").is_some())
        .collect();
    if poured.is_empty() {
        return;
    }
    // Every polygon's islands, layer by layer.
    let mut copper: HashMap<String, Vec<(i32, Paths)>> = HashMap::new();
    let mut entries = Vec::new();
    for &l in &stack {
        let mut sink: Vec<PourIslands> = Vec::new();
        signal_copper(source, i32::from(l), &mut entries, Some(&mut sink));
        for (name, _, paths) in sink {
            copper.entry(name).or_default().push((i32::from(l), paths));
        }
    }
    let span = format!("{lo}-{hi}");
    let Some(out) = board.child_mut("signals") else {
        return;
    };
    for s in poured {
        let name = s.attr("name").unwrap_or_default();
        let reached = island_points(source, s, copper.get(name).map_or(&[][..], Vec::as_slice));
        let wanted = airwires(src, &stack, s, &reached);
        let Some(target) = out.children.iter_mut().find_map(|n| match n {
            Node::Element(e) if e.name == "signal" && e.attr("name") == Some(name) => Some(e),
            _ => None,
        }) else {
            continue;
        };
        reconcile(target, &wanted, &span);
    }
}

fn is_airwire(e: &Element) -> bool {
    e.name == "wire" && layer_of(e) == Some(AIRWIRE)
}

fn ends(e: &Element) -> Option<(Xy, Xy)> {
    Some((
        (unit(e, "x1")?, unit(e, "y1")?),
        (unit(e, "x2")?, unit(e, "y2")?),
    ))
}

/// Puts `wanted` in place of `signal`'s airwires: with none there yet they are added in
/// tree order; otherwise those already there are kept, the others dropped, and the
/// missing ones added in the order a hash set of them lists them.
fn reconcile(signal: &mut Element, wanted: &[(Xy, Xy)], span: &str) {
    let had = signal
        .children
        .iter()
        .any(|n| matches!(n, Node::Element(e) if is_airwire(e)));
    let add: Vec<(Xy, Xy)> = if had {
        let keys: Vec<(Xy, Xy)> = wanted.iter().map(|&w| ordered(w)).collect();
        let mut missing: HashSet<(Xy, Xy)> = keys.iter().copied().collect();
        signal.children.retain(|n| match n {
            Node::Element(e) if is_airwire(e) => {
                ends(e).is_some_and(|w| missing.remove(&ordered(w)))
            }
            _ => true,
        });
        msvc_order_by(&keys, airwire_hash, keys.len())
            .into_iter()
            .filter(|k| missing.contains(k))
            .collect()
    } else {
        wanted.to_vec()
    };
    for ((x1, y1), (x2, y2)) in add {
        signal.children.push(Node::Element(
            Element::new("wire")
                .with_attr("x1", units_to_mm_text(x1))
                .with_attr("y1", units_to_mm_text(y1))
                .with_attr("x2", units_to_mm_text(x2))
                .with_attr("y2", units_to_mm_text(y2))
                .with_attr("width", "0")
                .with_attr("layer", AIRWIRE.to_string())
                .with_attr("extent", span),
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A board with two-pad surface and through-hole parts and `signals`.
    fn board(elements: &str, signals: &str) -> XmlDocument {
        let text = format!(
            r#"<eagle version="9.7.0"><drawing><settings/><layers/><board><plain/><libraries><library name="t"><packages><package name="SMD2"><smd name="1" x="-2" y="0" dx="1" dy="1" layer="1"/><smd name="2" x="2" y="0" dx="1" dy="1" layer="1"/></package><package name="THT2"><pad name="1" x="-2.54" y="0" drill="0.8" diameter="1.6"/><pad name="2" x="2.54" y="0" drill="0.8" diameter="1.6"/></package></packages></library></libraries><designrules name="R"><param name="layerSetup" value="(1*16)"/></designrules><elements>{elements}</elements><signals>{signals}</signals></board></drawing></eagle>"#
        );
        super::super::EagleFile::parse(&text).unwrap().doc
    }

    /// A small pour far from everything, so the signal is poured.
    const POUR: &str = r#"<polygon width="0.2" layer="16"><vertex x="95" y="98"/><vertex x="96" y="98"/><vertex x="96" y="99"/></polygon>"#;

    /// The signal's wires after the update, as written.
    fn after(doc: &XmlDocument, signal: &str) -> Vec<String> {
        let mut b = doc.root.path(&["drawing", "board"]).unwrap().clone();
        update(doc, &mut b);
        b.child("signals")
            .unwrap()
            .children_named("signal")
            .find(|s| s.attr("name") == Some(signal))
            .unwrap()
            .elements()
            .filter(|e| e.name == "wire" || e.name == "polygon")
            .map(|e| match e.name.as_str() {
                "polygon" => "polygon".to_owned(),
                _ => format!(
                    "{},{}-{},{} {}",
                    e.attr("x1").unwrap(),
                    e.attr("y1").unwrap(),
                    e.attr("x2").unwrap(),
                    e.attr("y2").unwrap(),
                    e.attr("layer").unwrap()
                ),
            })
            .collect()
    }

    #[test]
    fn a_poured_signal_gets_the_shortest_tree_first_pairs_first() {
        let doc = board(
            "",
            &format!(
                r#"<signal name="S"><via x="40" y="70" extent="1-16" drill="0.4"/><via x="50" y="70" extent="1-16" drill="0.4"/><via x="40" y="80" extent="1-16" drill="0.4"/><via x="50" y="80" extent="1-16" drill="0.4"/>{POUR}</signal><signal name="U"><via x="1" y="1" extent="1-16" drill="0.4"/><via x="2" y="1" extent="1-16" drill="0.4"/></signal>"#
            ),
        );
        assert_eq!(
            after(&doc, "S"),
            [
                "polygon",
                "40,70-40,80 19",
                "40,70-50,70 19",
                "40,80-50,80 19"
            ]
        );
        // A signal without a polygon is left as it is.
        assert!(after(&doc, "U").is_empty());
    }

    #[test]
    fn airwires_already_there_stay_when_the_tree_keeps_them() {
        let doc = board(
            "",
            &format!(
                r#"<signal name="S"><via x="40" y="90" extent="1-16" drill="0.4"/><via x="45" y="90" extent="1-16" drill="0.4"/><via x="60" y="90" extent="1-16" drill="0.4"/><wire x1="60" y1="90" x2="45" y2="90" width="0" layer="19" extent="1-16"/><wire x1="40" y1="90" x2="60" y2="90" width="0" layer="19" extent="1-16"/>{POUR}</signal>"#
            ),
        );
        assert_eq!(
            after(&doc, "S"),
            ["60,90-45,90 19", "polygon", "40,90-45,90 19"]
        );
    }

    #[test]
    fn surface_pads_take_what_lies_in_their_box_on_their_layer_only() {
        let doc = board(
            r#"<element name="C" library="t" package="SMD2" value="" x="10" y="30"/><element name="D" library="t" package="SMD2" value="" x="30" y="30"/><element name="E" library="t" package="THT2" value="" x="10" y="50"/><element name="F" library="t" package="THT2" value="" x="30" y="50"/><element name="H" library="t" package="SMD2" value="" x="10" y="90"/><element name="I" library="t" package="SMD2" value="" x="25" y="90"/>"#,
            &format!(
                r#"<signal name="SMD"><contactref element="C" pad="1"/><contactref element="D" pad="1"/><wire x1="8.3" y1="30.2" x2="28" y2="30" width="0.2" layer="1"/>{POUR}</signal><signal name="THT"><contactref element="E" pad="1"/><contactref element="F" pad="1"/><wire x1="7.6" y1="50.1" x2="27.46" y2="50" width="0.2" layer="1"/>{POUR}</signal><signal name="BOTTOM"><contactref element="H" pad="1"/><contactref element="I" pad="1"/><wire x1="8.3" y1="90.2" x2="23" y2="90" width="0.2" layer="16"/>{POUR}</signal>"#
            ),
        );
        assert_eq!(after(&doc, "SMD"), ["8.3,30.2-28,30 1", "polygon"]);
        assert_eq!(
            after(&doc, "THT"),
            ["7.6,50.1-27.46,50 1", "polygon", "7.46,50-7.6,50.1 19"]
        );
        // The wire end under I on the other layer meets I at one point: no airwire.
        assert_eq!(
            after(&doc, "BOTTOM"),
            ["8.3,90.2-23,90 16", "polygon", "8,90-8.3,90.2 19"]
        );
    }

    #[test]
    fn route_tags_and_pour_islands_join_parts() {
        let doc = board(
            r#"<element name="A" library="t" package="SMD2" value="" x="10" y="10"/><element name="B" library="t" package="SMD2" value="" x="30" y="10"/><element name="G" library="t" package="SMD2" value="" x="80" y="50"/>"#,
            r#"<signal name="POUR"><contactref element="A" pad="1"/><contactref element="B" pad="1"/><polygon width="0.2" layer="1"><vertex x="5" y="7"/><vertex x="33" y="7"/><vertex x="33" y="13"/><vertex x="5" y="13"/></polygon></signal><signal name="ANY"><contactref element="G" pad="1" route="any"/><contactref element="G" pad="2" route="any"/><via x="90" y="50" extent="1-16" drill="0.4"/><polygon width="0.2" layer="16"><vertex x="70" y="98"/><vertex x="71" y="98"/><vertex x="71" y="99"/></polygon></signal><signal name="SPLIT"><via x="70" y="20" extent="1-16" drill="0.4"/><via x="72" y="22" extent="1-16" drill="0.4"/><via x="88" y="20" extent="1-16" drill="0.4"/><wire x1="80" y1="30" x2="85" y2="32" width="0.2" layer="1"/><wire x1="85" y1="32" x2="92" y2="34" width="0.2" layer="1"/><polygon width="0.2" layer="1"><vertex x="68" y="18"/><vertex x="75" y="18"/><vertex x="75" y="25"/><vertex x="68" y="25"/></polygon><polygon width="0.2" layer="1"><vertex x="84" y="17"/><vertex x="95" y="17"/><vertex x="95" y="31"/><vertex x="84" y="31"/></polygon></signal>"#,
        );
        assert_eq!(after(&doc, "POUR"), ["polygon"]);
        assert_eq!(after(&doc, "ANY"), ["polygon", "82,50-90,50 19"]);
        assert_eq!(
            after(&doc, "SPLIT"),
            [
                "80,30-85,32 1",
                "85,32-92,34 1",
                "polygon",
                "polygon",
                "72,22-80,30 19",
                "70,20-88,20 19"
            ]
        );
    }

    #[test]
    fn a_large_signal_looks_for_its_nearest_parts_in_growing_circles() {
        let mut vias = String::new();
        for i in 0..25 {
            for j in 0..24 {
                vias += &format!(
                    r#"<via x="{}.{}" y="{}" extent="1-16" drill="0.4"/>"#,
                    2 + 3 * i,
                    j % 3,
                    2 + 3 * j + i % 2
                );
            }
        }
        let doc = board("", &format!(r#"<signal name="GRID">{POUR}{vias}</signal>"#));
        let wires = after(&doc, "GRID");
        assert_eq!(wires.len(), 600);
        assert_eq!(wires[1], "2,2-2.1,5 19");
        assert_eq!(wires[2], "2,11-2.1,14 19");
        assert_eq!(wires[300], "56.1,32-56.2,35 19");
        assert_eq!(wires[599], "74.2,62-74.2,71 19");
    }

    #[test]
    fn the_index_lists_every_vertex_once_after_its_nodes_split() {
        let mut t = RTree::default();
        for k in 0..40 {
            t.insert((k * 10, (k * 7) % 13, 1));
        }
        let mut all = t.within((0, 0), i32::MAX / 4);
        all.sort_unstable();
        assert_eq!(all.len(), 40);
        let RNode::Inner(children) = &t.root else {
            panic!("the root has split")
        };
        assert!(children.len() >= 2);
    }
}
