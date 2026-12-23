//! The recogniser's attributed graphs and the subgraph matcher (§11.3).
//!
//! A graph holds nodes and arcs keyed by id; every node and arc takes the next id of
//! one process-wide counter, so iteration in id order is creation order. A clone keeps
//! the id of what it was cloned from: a match result graph is keyed by data ids.
//!
//! Each node and arc carries a `matched` id (0 when free) and a `flag`. On a template,
//! `matched` is the id of the result element it was matched to; on a data graph a
//! non-zero `matched` marks an element an earlier match already used.
//!
//! The matcher grows a result graph from one seeded node pair. Each step takes the
//! first free template arc (in id order) of a matched template node and tries every
//! free data arc of the matched data node that the result does not hold yet, that
//! touches at least as many nodes as the template arc and that passes the template
//! arc's test. An arc touching one template node recurses at once. An arc to a second
//! template node that is already matched needs the data arc to join the matching data
//! node; one to a free template node clones the data arc's other node when it is new
//! to the result and passes that template node's test. When every candidate of that
//! first free arc fails, the match fails. It succeeds when the result holds as many
//! nodes and arcs as the template.

use std::collections::{BTreeMap, BTreeSet};
use std::sync::atomic::{AtomicI32, Ordering};

/// A node or arc id.
pub type Id = i32;

static NEXT_ID: AtomicI32 = AtomicI32::new(0);

/// The next id of the process-wide counter (the first is 1).
#[must_use]
pub fn next_id() -> Id {
    NEXT_ID.fetch_add(1, Ordering::Relaxed) + 1
}

/// A graph node.
#[derive(Clone, Debug)]
pub struct Node<N> {
    /// The id.
    pub id: Id,
    /// The matched id, 0 when free.
    pub matched: Id,
    /// The visit or used flag.
    pub flag: bool,
    /// The ids of the arcs at this node.
    pub arcs: BTreeSet<Id>,
    /// The payload.
    pub data: N,
}

/// A graph arc.
#[derive(Clone, Debug)]
pub struct Arc<A> {
    /// The id.
    pub id: Id,
    /// The matched id, 0 when free.
    pub matched: Id,
    /// The visit or used flag.
    pub flag: bool,
    /// The ids of the nodes this arc touches.
    pub nodes: BTreeSet<Id>,
    /// The payload.
    pub data: A,
}

impl<N> Node<N> {
    /// A free node with a new id.
    pub fn new(data: N) -> Self {
        Self {
            id: next_id(),
            matched: 0,
            flag: false,
            arcs: BTreeSet::new(),
            data,
        }
    }
}

impl<A> Arc<A> {
    /// A free arc with a new id.
    pub fn new(data: A) -> Self {
        Self {
            id: next_id(),
            matched: 0,
            flag: false,
            nodes: BTreeSet::new(),
            data,
        }
    }
}

/// A graph of nodes and arcs.
#[derive(Clone, Debug)]
pub struct Graph<N, A> {
    /// The nodes by id.
    pub nodes: BTreeMap<Id, Node<N>>,
    /// The arcs by id.
    pub arcs: BTreeMap<Id, Arc<A>>,
}

impl<N, A> Default for Graph<N, A> {
    fn default() -> Self {
        Self {
            nodes: BTreeMap::new(),
            arcs: BTreeMap::new(),
        }
    }
}

impl<N, A> Graph<N, A> {
    /// Adds a node; an existing node of the same id is replaced and its arcs move to
    /// the new node.
    pub fn add_node(&mut self, mut node: Node<N>) -> Id {
        let id = node.id;
        if let Some(old) = self.nodes.remove(&id) {
            for arc in &old.arcs {
                if let Some(a) = self.arcs.get_mut(arc) {
                    a.nodes.insert(id);
                }
                node.arcs.insert(*arc);
            }
        }
        self.nodes.insert(id, node);
        id
    }

    /// Adds an arc; an existing arc of the same id is replaced and its nodes move to
    /// the new arc.
    pub fn add_arc(&mut self, mut arc: Arc<A>) -> Id {
        let id = arc.id;
        if let Some(old) = self.arcs.remove(&id) {
            for node in &old.nodes {
                if let Some(n) = self.nodes.get_mut(node) {
                    n.arcs.insert(id);
                }
                arc.nodes.insert(*node);
            }
        }
        self.arcs.insert(id, arc);
        id
    }

    /// Joins a node and an arc both ways when the graph holds both.
    pub fn connect(&mut self, node: Id, arc: Id) -> bool {
        if !self.nodes.contains_key(&node) || !self.arcs.contains_key(&arc) {
            return false;
        }
        self.nodes.get_mut(&node).map(|n| n.arcs.insert(arc));
        self.arcs.get_mut(&arc).map(|a| a.nodes.insert(node));
        true
    }

    /// Removes a node and detaches it from its arcs.
    pub fn remove_node(&mut self, id: Id) {
        if let Some(node) = self.nodes.remove(&id) {
            for arc in node.arcs {
                if let Some(a) = self.arcs.get_mut(&arc) {
                    a.nodes.remove(&id);
                }
            }
        }
    }

    /// Removes an arc and detaches it from its nodes.
    pub fn remove_arc(&mut self, id: Id) {
        if let Some(arc) = self.arcs.remove(&id) {
            for node in arc.nodes {
                if let Some(n) = self.nodes.get_mut(&node) {
                    n.arcs.remove(&id);
                }
            }
        }
    }

    /// Removes every node and arc.
    pub fn clear(&mut self) {
        self.nodes.clear();
        self.arcs.clear();
    }

    /// Frees every node and arc: matched id 0, flag cleared.
    pub fn reset(&mut self) {
        for arc in self.arcs.values_mut() {
            arc.matched = 0;
            arc.flag = false;
        }
        for node in self.nodes.values_mut() {
            node.matched = 0;
            node.flag = false;
        }
    }

    /// Whether every arc of every node lists that node back.
    #[must_use]
    pub fn is_consistent(&self) -> bool {
        self.nodes.values().all(|node| {
            node.arcs.iter().all(|arc| {
                self.arcs
                    .get(arc)
                    .is_some_and(|a| a.nodes.contains(&node.id))
            })
        })
    }

    /// The id of the first node, in id order.
    #[must_use]
    pub fn first_node(&self) -> Option<Id> {
        self.nodes.keys().next().copied()
    }
}

/// The tests and copies the matcher asks of template and data elements.
///
/// A test may change both graphs: template tests take values from the data they
/// accept, and some mark data arcs with role codes for later tests.
pub trait Elements<N, A> {
    /// Whether template node `t` accepts data node `d`.
    fn node_test(
        &mut self,
        template: &mut Graph<N, A>,
        t: Id,
        data: &mut Graph<N, A>,
        d: Id,
    ) -> bool;
    /// Whether template arc `t` accepts data arc `d`.
    fn arc_test(
        &mut self,
        template: &mut Graph<N, A>,
        t: Id,
        data: &mut Graph<N, A>,
        d: Id,
    ) -> bool;
    /// What a result clone takes from the template node it matched.
    fn copy_node(&mut self, clone: &mut N, template: &N);
    /// What a result clone takes from the template arc it matched.
    fn copy_arc(&mut self, clone: &mut A, template: &A);
}

/// A result clone of a data node: same id and flag, free, no arcs.
pub fn clone_node<N: Clone>(data: &Node<N>) -> Node<N> {
    Node {
        id: data.id,
        matched: 0,
        flag: data.flag,
        arcs: BTreeSet::new(),
        data: data.data.clone(),
    }
}

/// A result clone of a data arc: same id and flag, free, no nodes.
pub fn clone_arc<A: Clone>(data: &Arc<A>) -> Arc<A> {
    Arc {
        id: data.id,
        matched: 0,
        flag: data.flag,
        nodes: BTreeSet::new(),
        data: data.data.clone(),
    }
}

/// Seeds the result with a clone of data node `d` matched to template node `t`.
fn seed<N: Clone, A: Clone>(
    data: &Graph<N, A>,
    template: &mut Graph<N, A>,
    result: &mut Graph<N, A>,
    elements: &mut impl Elements<N, A>,
    t: Id,
    d: Id,
) {
    let mut clone = clone_node(&data.nodes[&d]);
    let tn = template.nodes.get_mut(&t).expect("template seed");
    clone.matched = tn.id;
    tn.matched = clone.id;
    elements.copy_node(&mut clone.data, &tn.data);
    result.add_node(clone);
}

/// Detaches a template arc from its result clone.
fn free_arc<N, A>(template: &mut Graph<N, A>, ta: Id) {
    if let Some(arc) = template.arcs.get_mut(&ta) {
        arc.matched = 0;
    }
}

/// Grows `result` until it covers `template`; see the module text.
pub fn extend<N: Clone, A: Clone>(
    data: &mut Graph<N, A>,
    template: &mut Graph<N, A>,
    result: &mut Graph<N, A>,
    elements: &mut impl Elements<N, A>,
) -> bool {
    if template.arcs.len() == result.arcs.len() && template.nodes.len() == result.nodes.len() {
        return true;
    }
    let template_nodes: Vec<Id> = template.nodes.keys().copied().collect();
    for tn_id in template_nodes {
        let d_id = template.nodes[&tn_id].matched;
        if d_id == 0 {
            continue;
        }
        let r_node = result.nodes.contains_key(&d_id).then_some(d_id);
        let t_arcs: Vec<Id> = template.nodes[&tn_id].arcs.iter().copied().collect();
        for ta_id in t_arcs {
            if template.arcs[&ta_id].matched != 0 {
                continue;
            }
            let Some(dn) = data.nodes.get(&d_id) else {
                return false;
            };
            let d_arcs: Vec<Id> = dn.arcs.iter().copied().collect();
            if d_arcs.is_empty() {
                return false;
            }
            for da_id in d_arcs {
                if data.arcs[&da_id].matched != 0 || result.arcs.contains_key(&da_id) {
                    continue;
                }
                if template.arcs[&ta_id].nodes.len() > data.arcs[&da_id].nodes.len()
                    || !elements.arc_test(template, ta_id, data, da_id)
                {
                    continue;
                }
                let mut ra = clone_arc(&data.arcs[&da_id]);
                ra.matched = ta_id;
                elements.copy_arc(&mut ra.data, &template.arcs[&ta_id].data);
                template.arcs.get_mut(&ta_id).expect("template arc").matched = ra.id;
                let ra_id = result.add_arc(ra);
                if let Some(rn) = r_node {
                    result.connect(rn, ra_id);
                }
                let ta_nodes = template.arcs[&ta_id].nodes.clone();
                if ta_nodes.len() == 1 {
                    if extend(data, template, result, elements) {
                        return true;
                    }
                    result.remove_arc(ra_id);
                    free_arc(template, ta_id);
                    continue;
                }
                let other_t = ta_nodes
                    .iter()
                    .copied()
                    .find(|n| *n != tn_id)
                    .unwrap_or(tn_id);
                let other_matched = template.nodes[&other_t].matched;
                if other_matched != 0 {
                    let joined = data.nodes.get(&other_matched).is_some_and(|n| {
                        data.arcs[&da_id].nodes.contains(&n.id) && n.arcs.contains(&da_id)
                    });
                    if joined {
                        if result.nodes.contains_key(&other_matched) {
                            result.connect(other_matched, ra_id);
                        }
                        if extend(data, template, result, elements) {
                            return true;
                        }
                    }
                    result.remove_arc(ra_id);
                    free_arc(template, ta_id);
                    continue;
                }
                let other_d = data.arcs[&da_id]
                    .nodes
                    .iter()
                    .copied()
                    .find(|n| *n != d_id)
                    .unwrap_or(d_id);
                if data.nodes[&other_d].matched == 0
                    && !result.nodes.contains_key(&other_d)
                    && elements.node_test(template, other_t, data, other_d)
                {
                    let mut rn2 = clone_node(&data.nodes[&other_d]);
                    rn2.matched = other_t;
                    let t2 = template.nodes.get_mut(&other_t).expect("template node");
                    t2.matched = rn2.id;
                    elements.copy_node(&mut rn2.data, &t2.data);
                    let rn2_id = result.add_node(rn2);
                    result.connect(rn2_id, ra_id);
                    if extend(data, template, result, elements) {
                        return true;
                    }
                    result.remove_node(rn2_id);
                    result.remove_arc(ra_id);
                    if let Some(t2) = template.nodes.get_mut(&other_t) {
                        t2.matched = 0;
                    }
                } else {
                    result.remove_arc(ra_id);
                }
                free_arc(template, ta_id);
            }
            return false;
        }
    }
    false
}

/// Writes a successful result back onto the data graph: every data element of the
/// result takes the result element's matched id and its flag is set.
fn mark_used<N, A>(data: &mut Graph<N, A>, result: &Graph<N, A>) {
    for ra in result.arcs.values() {
        if let Some(a) = data.arcs.get_mut(&ra.id) {
            a.flag = true;
            a.matched = ra.matched;
        }
    }
    for rn in result.nodes.values() {
        if let Some(n) = data.nodes.get_mut(&rn.id) {
            n.flag = true;
            n.matched = rn.matched;
        }
    }
}

/// Finds the first match of `template` in `data`, seeding the first template node
/// with each free data node in turn, and marks the data it used.
pub fn find_match<N: Clone, A: Clone>(
    data: &mut Graph<N, A>,
    template: &mut Graph<N, A>,
    elements: &mut impl Elements<N, A>,
) -> Option<Graph<N, A>> {
    template.reset();
    let t0 = template.first_node()?;
    let mut result = Graph::default();
    let data_nodes: Vec<Id> = data.nodes.keys().copied().collect();
    for d in data_nodes {
        if data.nodes[&d].matched != 0 || !elements.node_test(template, t0, data, d) {
            continue;
        }
        seed(data, template, &mut result, elements, t0, d);
        if extend(data, template, &mut result, elements) {
            mark_used(data, &result);
            return Some(result);
        }
        result.clear();
        template.reset();
    }
    None
}

/// Finds the next match of `template` in `data`, seeding with data nodes not yet
/// visited (each visit sets the data node's flag). The data graph is first checked
/// for consistency; `restart` frees the data graph before the search.
pub fn find_next_match<N: Clone, A: Clone>(
    data: &mut Graph<N, A>,
    template: &mut Graph<N, A>,
    elements: &mut impl Elements<N, A>,
    restart: bool,
) -> Option<Graph<N, A>> {
    if !data.is_consistent() {
        return None;
    }
    template.reset();
    if restart {
        data.reset();
    }
    let t0 = template.first_node()?;
    let mut result = Graph::default();
    let data_nodes: Vec<Id> = data.nodes.keys().copied().collect();
    for d in data_nodes {
        let dn = data.nodes.get_mut(&d).expect("data node");
        if dn.flag {
            continue;
        }
        dn.flag = true;
        if !elements.node_test(template, t0, data, d) {
            continue;
        }
        seed(data, template, &mut result, elements, t0, d);
        if extend(data, template, &mut result, elements) {
            return Some(result);
        }
        result.clear();
        template.reset();
    }
    None
}

/// Finds a match that maps the first data node to some template node, trying the
/// template nodes in id order.
pub fn find_match_from_first_data_node<N: Clone, A: Clone>(
    data: &mut Graph<N, A>,
    template: &mut Graph<N, A>,
    elements: &mut impl Elements<N, A>,
) -> Option<Graph<N, A>> {
    let d0 = data.first_node();
    template.reset();
    data.reset();
    let d0 = d0?;
    let mut result = Graph::default();
    let template_nodes: Vec<Id> = template.nodes.keys().copied().collect();
    for t in template_nodes {
        if !elements.node_test(template, t, data, d0) {
            continue;
        }
        seed(data, template, &mut result, elements, t, d0);
        if extend(data, template, &mut result, elements) {
            return Some(result);
        }
        result.clear();
        template.reset();
        data.reset();
    }
    None
}

/// The payload of a face node.
#[derive(Clone, Debug, PartialEq)]
pub struct FaceNode {
    /// The face, as an index into the caller's face list.
    pub face: Option<usize>,
    /// The role code a match gives the face (§11.3).
    pub role: i32,
    /// The surface type: 0 plane, 1 cylinder, 2 elliptical cylinder, 3 cone,
    /// 4 elliptical cone, 5 torus, 6 sphere, 7 spline, 8 other or none.
    pub surface_type: i32,
    /// The number of loops.
    pub loop_count: i32,
    /// The number of concave edges.
    pub concave_count: i32,
    /// The number of convex edges.
    pub convex_count: i32,
    /// The extra flag; 0 when built from a face.
    pub flag: bool,
    /// The template test a template node runs; data nodes are `Face`.
    pub kind: NodeKind,
}

/// The template node kinds, each with its own node test (§11.3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum NodeKind {
    /// The default test.
    #[default]
    Face,
    /// The chamfer face test.
    ChamferBase,
    /// The extrude cut floor test.
    ExtrudeCutClue,
    /// The extrude cut floor test with side interaction.
    ExtrudeCutClueSideInteraction,
    /// The extrude cut-through test.
    ExtrudeCutThroughClue,
    /// The extrude join floor test.
    ExtrudeJoinClue,
    /// The extrude join floor test with side interaction.
    ExtrudeJoinClueSideInteraction,
    /// The extrude side test.
    ExtrudeSide,
    /// The fillet face test.
    Fillet,
    /// The hole face test.
    Hole,
    /// The revolve face test.
    Revolve,
}

/// The template arc kinds, each with its own arc test (§11.3).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ArcKind {
    /// The default test.
    #[default]
    Edge,
    /// The chamfer rail test.
    Chamfer,
    /// The extrude convexity test.
    Extrude,
    /// The fillet rail test.
    Fillet,
    /// The hole edge test.
    Hole,
}

impl Default for FaceNode {
    fn default() -> Self {
        Self {
            face: None,
            role: 0,
            surface_type: 8,
            loop_count: 0,
            concave_count: 0,
            convex_count: 0,
            flag: false,
            kind: NodeKind::Face,
        }
    }
}

impl FaceNode {
    /// The default node test: template role 3 or 6 accepts any face; otherwise the
    /// surface type, loop count, both edge counts and the flag must be equal.
    #[must_use]
    pub fn default_test(&self, data: &Self) -> bool {
        self.role == 3
            || self.role == 6
            || (self.surface_type == data.surface_type
                && self.loop_count == data.loop_count
                && self.convex_count == data.convex_count
                && self.concave_count == data.concave_count
                && self.flag == data.flag)
    }
}

/// The payload of an edge arc.
#[derive(Clone, Debug, PartialEq)]
pub struct EdgeArc {
    /// The edge, as an index into the caller's edge list.
    pub edge: Option<usize>,
    /// The role code a match gives the edge (§11.3).
    pub role: i32,
    /// The curve type: 0 closed line, 1 open line, 2 full circle, 3 circular arc,
    /// 4 full ellipse, 5 elliptical arc, 6 intersection curve, 7 other.
    pub curve_type: i32,
    /// Whether the edge is convex.
    pub convex: bool,
    /// Whether the edge is concave.
    pub concave: bool,
    /// The signed dihedral value of the edge.
    pub angle: f64,
    /// The template test a template arc runs; data arcs are `Edge`.
    pub kind: ArcKind,
}

impl Default for EdgeArc {
    fn default() -> Self {
        Self {
            edge: None,
            role: 0,
            curve_type: 7,
            convex: true,
            concave: true,
            angle: 0.0,
            kind: ArcKind::Edge,
        }
    }
}

impl EdgeArc {
    /// The default arc test: values within 1e-6 and equal curve types.
    #[must_use]
    pub fn default_test(&self, data: &Self) -> bool {
        (self.angle - data.angle).abs() <= 1e-6 && self.curve_type == data.curve_type
    }
}

/// A face and edge graph.
pub type FaceGraph = Graph<FaceNode, EdgeArc>;

/// The default element behaviour: the default tests, and clones take the template's
/// role.
#[derive(Debug, Default)]
pub struct DefaultElements;

impl Elements<FaceNode, EdgeArc> for DefaultElements {
    fn node_test(
        &mut self,
        template: &mut Graph<FaceNode, EdgeArc>,
        t: Id,
        data: &mut Graph<FaceNode, EdgeArc>,
        d: Id,
    ) -> bool {
        template.nodes[&t].data.default_test(&data.nodes[&d].data)
    }
    fn arc_test(
        &mut self,
        template: &mut Graph<FaceNode, EdgeArc>,
        t: Id,
        data: &mut Graph<FaceNode, EdgeArc>,
        d: Id,
    ) -> bool {
        template.arcs[&t].data.default_test(&data.arcs[&d].data)
    }
    fn copy_node(&mut self, clone: &mut FaceNode, template: &FaceNode) {
        clone.role = template.role;
    }
    fn copy_arc(&mut self, clone: &mut EdgeArc, template: &EdgeArc) {
        clone.role = template.role;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn face(surface_type: i32, role: i32) -> Node<FaceNode> {
        Node::new(FaceNode {
            surface_type,
            role,
            ..FaceNode::default()
        })
    }

    fn edge(curve_type: i32, angle: f64, role: i32) -> Arc<EdgeArc> {
        Arc::new(EdgeArc {
            curve_type,
            angle,
            role,
            ..EdgeArc::default()
        })
    }

    /// Adds an arc joining the given nodes.
    fn join(g: &mut FaceGraph, arc: Arc<EdgeArc>, nodes: &[Id]) -> Id {
        let id = g.add_arc(arc);
        for n in nodes {
            g.connect(*n, id);
        }
        id
    }

    /// A data graph: plane P1 - cylinder C - plane P2, with a dangling edge on C.
    fn data() -> (FaceGraph, [Id; 3]) {
        let mut g = FaceGraph::default();
        let p1 = g.add_node(face(0, 0));
        let c = g.add_node(face(1, 0));
        let p2 = g.add_node(face(0, 0));
        join(&mut g, edge(2, 1.0, 0), &[p1, c]);
        join(&mut g, edge(2, -1.0, 0), &[c, p2]);
        join(&mut g, edge(3, 0.5, 0), &[c]);
        (g, [p1, c, p2])
    }

    #[test]
    fn a_template_matches_and_marks_the_data_it_used() {
        let (mut d, [p1, c, p2]) = data();
        let mut t = FaceGraph::default();
        let tc = t.add_node(face(1, 101));
        let tp = t.add_node(face(0, 102));
        join(&mut t, edge(2, -1.0, 108), &[tc, tp]);
        let r = find_match(&mut d, &mut t, &mut DefaultElements).expect("match");
        // The result is keyed by data ids and carries the template roles.
        assert_eq!(r.nodes.keys().copied().collect::<Vec<_>>(), {
            let mut v = vec![c, p2];
            v.sort();
            v
        });
        assert_eq!(r.nodes[&c].data.role, 101);
        assert_eq!(r.nodes[&p2].data.role, 102);
        assert!(d.nodes[&c].flag && d.nodes[&p2].flag && !d.nodes[&p1].flag);
        // The used data is skipped by the next search.
        assert!(find_match(&mut d, &mut t, &mut DefaultElements).is_none());
    }

    #[test]
    fn an_arc_on_one_template_node_matches_a_data_arc_on_one_or_two() {
        let (mut d, [_, c, _]) = data();
        let mut t = FaceGraph::default();
        let tc = t.add_node(face(1, 0));
        join(&mut t, edge(3, 0.5, 0), &[tc]);
        let r = find_match(&mut d, &mut t, &mut DefaultElements).expect("match");
        assert_eq!(r.nodes.len(), 1);
        assert!(r.nodes.contains_key(&c));
        // A template arc on two nodes never matches a data arc on one.
        let (mut d, _) = data();
        let mut t = FaceGraph::default();
        let tc = t.add_node(face(1, 0));
        let tx = t.add_node(face(8, 3));
        join(&mut t, edge(3, 0.5, 0), &[tc, tx]);
        assert!(find_match(&mut d, &mut t, &mut DefaultElements).is_none());
    }

    #[test]
    fn a_cycle_closes_on_already_matched_nodes() {
        let mut d = FaceGraph::default();
        let a = d.add_node(face(0, 0));
        let b = d.add_node(face(0, 0));
        let c = d.add_node(face(0, 0));
        join(&mut d, edge(1, 1.0, 0), &[a, b]);
        join(&mut d, edge(1, 1.0, 0), &[b, c]);
        join(&mut d, edge(1, 1.0, 0), &[c, a]);
        let mut t = FaceGraph::default();
        let x = t.add_node(face(0, 0));
        let y = t.add_node(face(0, 0));
        let z = t.add_node(face(0, 0));
        join(&mut t, edge(1, 1.0, 0), &[x, y]);
        join(&mut t, edge(1, 1.0, 0), &[y, z]);
        join(&mut t, edge(1, 1.0, 0), &[z, x]);
        let r = find_match(&mut d, &mut t, &mut DefaultElements).expect("triangle");
        assert_eq!((r.nodes.len(), r.arcs.len()), (3, 3));
        assert!(r.is_consistent());
    }

    #[test]
    fn next_match_walks_the_seeds_and_first_node_match_fixes_the_data_seed() {
        let (mut d, [p1, _, p2]) = data();
        let mut t = FaceGraph::default();
        t.add_node(face(0, 0));
        let first = find_next_match(&mut d, &mut t, &mut DefaultElements, true).unwrap();
        assert!(first.nodes.contains_key(&p1));
        let second = find_next_match(&mut d, &mut t, &mut DefaultElements, false).unwrap();
        assert!(second.nodes.contains_key(&p2));
        assert!(find_next_match(&mut d, &mut t, &mut DefaultElements, false).is_none());

        // The first data node is the plane P1: the cylinder template node is tried
        // first and refused, then the plane node seeds and the arc reaches C.
        let (mut d, [p1, c, _]) = data();
        let mut t = FaceGraph::default();
        let tc = t.add_node(face(1, 0));
        let tp = t.add_node(face(0, 0));
        join(&mut t, edge(2, 1.0, 0), &[tc, tp]);
        let r = find_match_from_first_data_node(&mut d, &mut t, &mut DefaultElements).unwrap();
        assert!(r.nodes.contains_key(&p1) && r.nodes.contains_key(&c));
    }

    #[test]
    fn default_tests_follow_the_wildcard_roles_and_tolerance() {
        let t = FaceNode {
            role: 3,
            surface_type: 0,
            ..FaceNode::default()
        };
        assert!(t.default_test(&FaceNode {
            surface_type: 5,
            ..FaceNode::default()
        }));
        let t = FaceNode {
            surface_type: 0,
            ..FaceNode::default()
        };
        assert!(!t.default_test(&FaceNode {
            surface_type: 0,
            loop_count: 1,
            ..FaceNode::default()
        }));
        let e = EdgeArc {
            angle: 1.0,
            curve_type: 2,
            ..EdgeArc::default()
        };
        assert!(e.default_test(&EdgeArc {
            angle: 1.0 + 5e-7,
            curve_type: 2,
            ..EdgeArc::default()
        }));
        assert!(!e.default_test(&EdgeArc {
            angle: 1.0 + 2e-6,
            curve_type: 2,
            ..EdgeArc::default()
        }));
    }
}
