//! The spatial index the DRC queries for candidate pairs.
//!
//! It is a quadratic-split R-tree with at most 16 and at least 4 entries a node, over
//! integer boxes. The order its queries return values in decides the order of the DRC's
//! findings, so insertion, node choice, splitting and traversal follow one fixed rule set:
//!
//! - **Insert:** descend from the root, at each inner node picking the child whose box grows
//!   least in area (ties: the smaller grown area, then the earlier child), growing that child's
//!   box before descending. The value is appended to the leaf.
//! - **Overflow:** a node holding 17 entries splits. Its two seeds are the pair whose joint box
//!   wastes the most area (first such pair in index order). The seeds are removed from a copy by
//!   moving the last entry into the later seed's slot, then into the earlier one. The rest are
//!   placed from the back: a group that needs every remaining entry to reach 4 takes it;
//!   otherwise the entry whose area growth differs most between the groups goes to the group it
//!   grows less (ties: the smaller group area, then the group with fewer entries, then the
//!   second group). The placed entry is replaced by the last one.
//! - **After a split:** the node keeps the first group; the second becomes a new node appended
//!   to the parent. A root that splits gets a new root holding the old one and the new node.
//! - **Remove:** the first matching value goes, its leaf's last value taking its slot. A node
//!   left with fewer than 4 entries is taken out on the way up; once back at the root the
//!   taken nodes are reinserted, last taken first, each entry at its own level. A root left
//!   with one child is replaced by it.
//! - **Query:** depth first, children and values in node order, boxes meeting when they touch.
//!
//! Areas are `f64` products of the integer side lengths.

/// An axis-aligned box: `[min_x, min_y, max_x, max_y]`.
pub type RBox = [i32; 4];

const MAX_ENTRIES: usize = 16;
const MIN_ENTRIES: usize = 4;

fn area(b: &RBox) -> f64 {
    f64::from(b[2].wrapping_sub(b[0])) * f64::from(b[3].wrapping_sub(b[1]))
}

fn expand(b: &mut RBox, o: &RBox) {
    // Both corners of `o` are folded in, minimum corner first, as points.
    for p in [[o[0], o[1]], [o[2], o[3]]] {
        if p[0] < b[0] {
            b[0] = p[0];
        }
        if b[2] < p[0] {
            b[2] = p[0];
        }
        if p[1] < b[1] {
            b[1] = p[1];
        }
        if b[3] < p[1] {
            b[3] = p[1];
        }
    }
}

fn expanded(b: &RBox, o: &RBox) -> RBox {
    let mut r = *b;
    expand(&mut r, o);
    r
}

fn intersects(a: &RBox, b: &RBox) -> bool {
    a[0] <= b[2] && b[0] <= a[2] && a[1] <= b[3] && b[1] <= a[3]
}

#[derive(Debug, Clone)]
enum Node<T> {
    Leaf(Vec<(RBox, T)>),
    Inner(Vec<(RBox, Box<Node<T>>)>),
}

/// A quadratic R-tree (16/4) of values keyed by integer boxes.
#[derive(Debug, Clone)]
pub struct RTree<T> {
    root: Node<T>,
    len: usize,
    /// Level of the leaves, the root being level 0.
    leaf_level: usize,
}

/// An entry to place: a value at the leaf level or a subtree one level above its own.
enum Entry<T> {
    Value(T),
    Child(Box<Node<T>>),
}

impl<T: Clone> Default for RTree<T> {
    fn default() -> Self {
        Self::new()
    }
}

/// Splits `entries` (17 of them) into two groups, returning `(group1, box1, group2, box2)`.
type Split<E> = (Vec<(RBox, E)>, RBox, Vec<(RBox, E)>, RBox);

fn redistribute<E: Clone>(entries: &[(RBox, E)]) -> Split<E> {
    let n = entries.len();
    let (mut seed1, mut seed2) = (0usize, 1usize);
    let mut greatest = 0.0f64;
    for i in 0..n - 1 {
        for j in i + 1..n {
            let a = &entries[i].0;
            let b = &entries[j].0;
            let free = (area(&expanded(a, b)) - area(a)) - area(b);
            if greatest < free {
                greatest = free;
                seed1 = i;
                seed2 = j;
            }
        }
    }
    let mut copy: Vec<(RBox, E)> = entries.to_vec();
    let mut g1 = vec![copy[seed1].clone()];
    let mut g2 = vec![copy[seed2].clone()];
    let mut box1 = copy[seed1].0;
    let mut box2 = copy[seed2].0;
    let (first, second) = if seed1 < seed2 {
        (seed2, seed1)
    } else {
        (seed1, seed2)
    };
    for s in [first, second] {
        let last = copy.len() - 1;
        if s != last {
            copy[s] = copy[last].clone();
        }
        copy.pop();
    }
    let mut c1 = area(&box1);
    let mut c2 = area(&box2);
    let mut remaining = copy.len();
    while !copy.is_empty() {
        let mut pick = copy.len() - 1;
        let into1 = if g1.len() + remaining <= MIN_ENTRIES {
            true
        } else if g2.len() + remaining <= MIN_ENTRIES {
            false
        } else {
            let mut greatest_diff = 0.0f64;
            let (mut inc1, mut inc2) = (0.0f64, 0.0f64);
            for k in (0..copy.len()).rev() {
                let b = &copy[k].0;
                let i1 = area(&expanded(&box1, b)) - c1;
                let i2 = area(&expanded(&box2, b)) - c2;
                let diff = if i1 < i2 { i2 - i1 } else { i1 - i2 };
                if greatest_diff < diff {
                    greatest_diff = diff;
                    pick = k;
                    inc1 = i1;
                    inc2 = i2;
                }
            }
            inc1 < inc2 || (inc1 == inc2 && (c1 < c2 || (c1 == c2 && g1.len() <= g2.len())))
        };
        let e = copy[pick].clone();
        if into1 {
            expand(&mut box1, &e.0);
            c1 = area(&box1);
            g1.push(e);
        } else {
            expand(&mut box2, &e.0);
            c2 = area(&box2);
            g2.push(e);
        }
        let last = copy.len() - 1;
        if pick != last {
            copy[pick] = copy[last].clone();
        }
        copy.pop();
        remaining -= 1;
    }
    (g1, box1, g2, box2)
}

fn bounds_of<E>(entries: &[(RBox, E)]) -> RBox {
    match entries.split_first() {
        None => [i32::MAX, i32::MAX, i32::MIN, i32::MIN],
        Some((first, rest)) => {
            let mut b = first.0;
            for (o, _) in rest {
                expand(&mut b, o);
            }
            b
        }
    }
}

fn covered_by(inner: &RBox, outer: &RBox) -> bool {
    outer[0] <= inner[0] && inner[2] <= outer[2] && outer[1] <= inner[1] && inner[3] <= outer[3]
}

/// Removes entry `i` by moving the last entry into its slot.
fn take_from_back<E>(entries: &mut Vec<(RBox, E)>, i: usize) -> (RBox, E) {
    let last = entries.len() - 1;
    entries.swap(i, last);
    entries.pop().expect("entry present")
}

/// Splits an overflowing inner node's children, keeping each subtree with its box.
fn split_children<T>(children: &mut Vec<(RBox, Box<Node<T>>)>) -> (RBox, RBox, Node<T>) {
    let taken: Vec<(RBox, Box<Node<T>>)> = std::mem::take(children);
    let keyed: Vec<(RBox, usize)> = taken
        .iter()
        .enumerate()
        .map(|(i, (b, _))| (*b, i))
        .collect();
    let (g1, b1, g2, b2) = redistribute(&keyed);
    let mut slots: Vec<Option<(RBox, Box<Node<T>>)>> = taken.into_iter().map(Some).collect();
    let mut take = |g: Vec<(RBox, usize)>| -> Vec<(RBox, Box<Node<T>>)> {
        g.into_iter()
            .map(|(_, i)| slots[i].take().expect("each entry placed once"))
            .collect()
    };
    *children = take(g1);
    let second = take(g2);
    (b1, b2, Node::Inner(second))
}

type Overflow<T> = Option<(RBox, RBox, Node<T>)>;

impl<T: Clone> RTree<T> {
    /// An empty tree.
    pub fn new() -> Self {
        Self {
            root: Node::Leaf(Vec::new()),
            len: 0,
            leaf_level: 0,
        }
    }

    /// Number of values.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the tree holds no values.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Inserts `value` under `bounds`.
    pub fn insert(&mut self, bounds: RBox, value: T) {
        self.insert_entry(bounds, Entry::Value(value), 0);
        self.len += 1;
    }

    /// Places `entry` in a node `relative_level` levels above the leaves.
    fn insert_entry(&mut self, bounds: RBox, entry: Entry<T>, relative_level: usize) {
        let target = self.leaf_level - relative_level;
        if let Some((b1, b2, second)) = Self::insert_rec(&mut self.root, 0, target, bounds, entry) {
            let old = std::mem::replace(&mut self.root, Node::Inner(Vec::new()));
            self.root = Node::Inner(vec![(b1, Box::new(old)), (b2, Box::new(second))]);
            self.leaf_level += 1;
        }
    }

    fn insert_rec(
        node: &mut Node<T>,
        level: usize,
        target: usize,
        bounds: RBox,
        entry: Entry<T>,
    ) -> Overflow<T> {
        if level == target {
            return match (node, entry) {
                (Node::Leaf(values), Entry::Value(v)) => {
                    values.push((bounds, v));
                    if values.len() > MAX_ENTRIES {
                        let (g1, b1, g2, b2) = redistribute(values);
                        *values = g1;
                        return Some((b1, b2, Node::Leaf(g2)));
                    }
                    None
                }
                (Node::Inner(children), Entry::Child(c)) => {
                    children.push((bounds, c));
                    if children.len() > MAX_ENTRIES {
                        return Some(split_children(children));
                    }
                    None
                }
                _ => unreachable!("entries are placed at their own level"),
            };
        }
        let Node::Inner(children) = node else {
            unreachable!("levels above the target are inner nodes")
        };
        let mut chosen = 0usize;
        let mut smallest_diff = f64::MAX;
        let mut smallest = f64::MAX;
        for (i, (b, _)) in children.iter().enumerate() {
            let grown = area(&expanded(b, &bounds));
            let diff = grown - area(b);
            if diff < smallest_diff || (diff == smallest_diff && grown < smallest) {
                smallest_diff = diff;
                smallest = grown;
                chosen = i;
            }
        }
        expand(&mut children[chosen].0, &bounds);
        if let Some((b1, b2, second)) =
            Self::insert_rec(&mut children[chosen].1, level + 1, target, bounds, entry)
        {
            children[chosen].0 = b1;
            children.push((b2, Box::new(second)));
            if children.len() > MAX_ENTRIES {
                return Some(split_children(children));
            }
        }
        None
    }

    /// Values whose box meets `area`, in traversal order.
    pub fn query(&self, area: &RBox) -> Vec<T> {
        let mut out = Vec::new();
        Self::query_into(&self.root, area, &mut out);
        out
    }

    fn query_into(node: &Node<T>, q: &RBox, out: &mut Vec<T>) {
        match node {
            Node::Leaf(values) => {
                for (b, v) in values {
                    if intersects(b, q) {
                        out.push(v.clone());
                    }
                }
            }
            Node::Inner(children) => {
                for (b, c) in children {
                    if intersects(b, q) {
                        Self::query_into(c, q, out);
                    }
                }
            }
        }
    }

    /// Depth of the tree (a single leaf is 1).
    pub fn depth(&self) -> usize {
        self.leaf_level + 1
    }
}

impl<T: Clone + PartialEq> RTree<T> {
    /// Removes `value` stored under `bounds`; returns whether it was found.
    ///
    /// The first matching value is removed by moving its leaf's last value into its slot.
    /// Nodes left with fewer than 4 entries are taken out on the way up and their entries
    /// inserted again, the last taken node first, each at its own level. A root left with one
    /// child is replaced by that child.
    pub fn remove(&mut self, bounds: &RBox, value: &T) -> bool {
        let mut underflowed: Vec<(usize, Node<T>)> = Vec::new();
        let leaf_level = self.leaf_level;
        let (removed, _) = Self::remove_rec(
            &mut self.root,
            0,
            leaf_level,
            bounds,
            value,
            &mut underflowed,
        );
        if !removed {
            return false;
        }
        self.len -= 1;
        if matches!(self.root, Node::Inner(_)) {
            for (relative, node) in underflowed.into_iter().rev() {
                match node {
                    Node::Leaf(values) => {
                        for (b, v) in values {
                            self.insert_entry(b, Entry::Value(v), relative - 1);
                        }
                    }
                    Node::Inner(children) => {
                        for (b, c) in children {
                            self.insert_entry(b, Entry::Child(c), relative - 1);
                        }
                    }
                }
            }
            if let Node::Inner(children) = &mut self.root
                && children.len() <= 1
            {
                self.root = match children.pop() {
                    Some((_, c)) => *c,
                    None => Node::Leaf(Vec::new()),
                };
                self.leaf_level = self.leaf_level.saturating_sub(1);
            }
        }
        true
    }

    /// Returns `(removed, underflow)` for `node` at `level`.
    fn remove_rec(
        node: &mut Node<T>,
        level: usize,
        leaf_level: usize,
        bounds: &RBox,
        value: &T,
        underflowed: &mut Vec<(usize, Node<T>)>,
    ) -> (bool, bool) {
        match node {
            Node::Leaf(values) => {
                match values.iter().position(|(b, v)| b == bounds && v == value) {
                    Some(i) => {
                        take_from_back(values, i);
                        (true, values.len() < MIN_ENTRIES)
                    }
                    None => (false, false),
                }
            }
            Node::Inner(children) => {
                let mut found = None;
                for (i, child) in children.iter_mut().enumerate() {
                    if covered_by(bounds, &child.0) {
                        let (r, u) = Self::remove_rec(
                            &mut child.1,
                            level + 1,
                            leaf_level,
                            bounds,
                            value,
                            underflowed,
                        );
                        if r {
                            found = Some((i, u));
                            break;
                        }
                    }
                }
                let Some((i, child_underflow)) = found else {
                    return (false, false);
                };
                children[i].0 = match children[i].1.as_ref() {
                    Node::Leaf(v) => bounds_of(v),
                    Node::Inner(c) => bounds_of(c),
                };
                let mut underflow = false;
                if child_underflow {
                    let (_, n) = take_from_back(children, i);
                    underflowed.push((leaf_level - level, *n));
                    underflow = children.len() < MIN_ENTRIES;
                }
                (true, underflow)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pt(x: i32, y: i32) -> RBox {
        [x, y, x, y]
    }

    #[test]
    fn small_trees_return_values_in_insert_order() {
        let mut t = RTree::new();
        for i in 0..16 {
            t.insert(pt(i * 10, 0), i);
        }
        assert_eq!(t.depth(), 1);
        assert_eq!(t.query(&[-1, -1, 1000, 1]), (0..16).collect::<Vec<_>>());
        assert_eq!(t.query(&[10, 0, 20, 0]), vec![1, 2], "touching boxes meet");
    }

    #[test]
    fn the_seventeenth_value_splits_at_the_two_ends() {
        // 17 points on a diagonal: the most wasteful pair is the two ends, so values 0 and
        // 16 seed the two groups and the root becomes an inner node over two leaves.
        let mut t = RTree::new();
        for i in 0..17 {
            t.insert(pt(i * 10, i * 10), i);
        }
        assert_eq!(t.depth(), 2);
        let Node::Inner(ch) = &t.root else {
            panic!("split")
        };
        assert_eq!(ch.len(), 2);
        let Node::Leaf(l1) = ch[0].1.as_ref() else {
            panic!("leaf")
        };
        let Node::Leaf(l2) = ch[1].1.as_ref() else {
            panic!("leaf")
        };
        assert_eq!(l1[0].1, 0);
        assert_eq!(l2[0].1, 16);
        assert_eq!(l1.len() + l2.len(), 17);
        assert!(l1.len() >= MIN_ENTRIES && l2.len() >= MIN_ENTRIES);
        // The ordered query visits the first leaf, then the second.
        let all = t.query(&[-1, -1, 1000, 1000]);
        assert_eq!(all[0], 0);
        assert_eq!(all[l1.len()], 16);
    }

    #[test]
    fn removing_moves_the_last_value_into_the_gap() {
        let mut t = RTree::new();
        for i in 0..5 {
            t.insert(pt(i, 0), i);
        }
        assert!(t.remove(&pt(1, 0), &1));
        assert!(!t.remove(&pt(1, 0), &1), "a removed value is gone");
        assert!(!t.remove(&pt(2, 1), &2), "the box must match too");
        assert_eq!(t.query(&[-10, -10, 10, 10]), vec![0, 4, 2, 3]);
        assert_eq!(t.len(), 4);
    }

    #[test]
    fn an_underflowing_leaf_is_reinserted_and_the_root_shortened() {
        // One far box and 16 near ones: the far box seeds a group that only reaches the
        // minimum of 4 by taking the last three entries placed.
        let mut boxes: Vec<RBox> = vec![[0, 0, 1, 1]];
        boxes.extend((1..16).map(|_| [5, 5, 6, 6]));
        boxes.push([100, 100, 101, 101]);
        let mut t = RTree::new();
        for (i, b) in boxes.iter().enumerate() {
            t.insert(*b, i);
        }
        let Node::Inner(ch) = &t.root else {
            panic!("split")
        };
        let leaf = |k: usize| -> Vec<usize> {
            let Node::Leaf(l) = ch[k].1.as_ref() else {
                panic!("leaf")
            };
            l.iter().map(|(_, v)| *v).collect()
        };
        let (big, small) = (leaf(0), leaf(1));
        assert_eq!(small.len(), MIN_ENTRIES);
        assert_eq!(small[0], 16, "the far box seeds the second group");
        // Removing it: its leaf's last value fills the gap, the leaf underflows and is taken
        // out, its three values go back into the root's one remaining child in order, and
        // the root is replaced by that child.
        assert!(t.remove(&boxes[16], &16));
        assert_eq!(t.depth(), 1);
        let mut want = big.clone();
        want.extend([small[3], small[1], small[2]]);
        assert_eq!(t.query(&[-1, -1, 1000, 1000]), want);
        assert_eq!(t.len(), 16);
    }

    #[test]
    fn queries_stay_complete_through_mixed_inserts_and_removes() {
        let mut t = RTree::new();
        let mut live: Vec<(RBox, usize)> = Vec::new();
        let mut s: u32 = 777;
        let mut next = || {
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
            (s >> 8) as i32
        };
        for i in 0..600 {
            if i % 3 == 2 && !live.is_empty() {
                let k = next() as usize % live.len();
                let (b, v) = live.swap_remove(k);
                assert!(t.remove(&b, &v));
            } else {
                let x = next() % 5000;
                let y = next() % 5000;
                let b = [x, y, x + next() % 80, y + next() % 80];
                t.insert(b, i);
                live.push((b, i));
            }
        }
        assert_eq!(t.len(), live.len());
        for q in [
            [0, 0, 5000, 5000],
            [1000, 1000, 1500, 2500],
            [4000, 0, 4100, 5000],
        ] {
            let mut got = t.query(&q);
            got.sort();
            let mut want: Vec<usize> = live
                .iter()
                .filter(|(b, _)| intersects(b, &q))
                .map(|(_, v)| *v)
                .collect();
            want.sort();
            assert_eq!(got, want);
        }
    }

    #[test]
    fn query_finds_every_value_after_many_splits() {
        let mut t = RTree::new();
        let mut boxes = Vec::new();
        let mut s: u32 = 12345;
        for i in 0..500 {
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let x = (s >> 8) as i32 % 10_000;
            s = s.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let y = (s >> 8) as i32 % 10_000;
            let b = [x, y, x + 50, y + 30];
            boxes.push(b);
            t.insert(b, i);
        }
        assert!(t.depth() >= 3);
        let q = [2000, 2000, 4000, 3500];
        let mut got = t.query(&q);
        got.sort();
        let want: Vec<usize> = (0..500).filter(|&i| intersects(&boxes[i], &q)).collect();
        assert_eq!(got, want);
    }

    #[test]
    fn redistribute_picks_the_most_wasteful_pair() {
        // Three clusters; the pair (0, 2) spans the most empty area.
        let mut e: Vec<(RBox, usize)> = Vec::new();
        e.push(([0, 0, 1, 1], 0));
        e.push(([5, 5, 6, 6], 1));
        e.push(([100, 100, 101, 101], 2));
        for i in 3..17 {
            e.push(([5, 5, 6, 6], i));
        }
        let (g1, b1, g2, b2) = redistribute(&e);
        assert_eq!(g1[0].1, 0);
        assert_eq!(g2[0].1, 2);
        // Group 2 grows from (100,100) by far more than group 1 for every middle box, so all
        // go to group 1 until group 2 needs 3 more to reach the minimum of 4.
        assert_eq!(g2.len(), MIN_ENTRIES);
        assert_eq!(g1.len(), 13);
        assert_eq!(b1, [0, 0, 6, 6]);
        assert_eq!(b2, [5, 5, 101, 101]);
    }
}
