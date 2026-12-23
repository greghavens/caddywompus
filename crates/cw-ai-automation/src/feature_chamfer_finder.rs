//! The chamfer finder of the recogniser (§11.3): grows chains of chamfer faces with
//! the chamfer template, measures each chain as one chamfer, and keeps the chains
//! whose faces share their distances.

use std::f64::consts::PI;

use crate::feature_chamfer::{FeatureChamfer, chamfer_types};
use crate::fr_feature_manager::is_selective_fr;
use crate::recognition_geometry::{
    Kernel, V3, add, angle_to, curve_type, dot, edge_middle_position, entity_area,
    equivalent_double_values, scale, sub, surface_type,
};
use crate::recognition_graph::{FaceGraph, Id, clone_arc, clone_node, find_match};
use crate::recognition_patterns::Template;
use crate::recognition_templates::{TemplateElements, roles};

/// The smallest angle a chamfer face may make with either neighbour, and the
/// neighbours with each other, in radians.
const MIN_ANGLE: f64 = 0.174_532_925_199_432_95;

/// The other face across a two-sided edge; none when the edge is not two-sided.
fn other_face(k: &dyn Kernel, edge: usize, face: usize) -> Option<usize> {
    let faces = k.edge_faces(edge);
    (faces.len() == 2).then(|| if faces[0] == face { faces[1] } else { faces[0] })
}

/// The vertices of `face` without those of `edge`, each removed once.
fn vertices_off_edge(k: &dyn Kernel, face: usize, edge: usize) -> Vec<usize> {
    let mut verts = k.face_vertices(face);
    for v in k.edge_vertices(edge) {
        if let Some(i) = verts.iter().position(|x| *x == v) {
            verts.remove(i);
        }
    }
    verts
}

/// One search with the chamfer template.
#[allow(missing_debug_implementations)]
pub struct PatternChamfer {
    /// The template graph.
    template: FaceGraph,
    /// The data nodes visited by the chain search, in visit order.
    pub visited: Vec<Id>,
}

impl Default for PatternChamfer {
    fn default() -> Self {
        Self::new()
    }
}

impl PatternChamfer {
    /// A search with a fresh chamfer template.
    #[must_use]
    pub fn new() -> Self {
        Self {
            template: Template::Chamfer.graph(),
            visited: Vec::new(),
        }
    }

    /// The chain search: grows a chain from each data node in turn and returns the
    /// first chain that holds a node.
    pub fn find_chain(&mut self, k: &dyn Kernel, data: &mut FaceGraph) -> Option<FaceGraph> {
        if data.nodes.is_empty() {
            return None;
        }
        let mut out = FaceGraph::default();
        let ids: Vec<Id> = data.nodes.keys().copied().collect();
        for d in ids {
            self.collect(k, data, d, &mut out);
            if !out.nodes.is_empty() {
                return Some(out);
            }
        }
        None
    }

    /// The match search: matches the template once per data node and gathers each
    /// matched chamfer face with its chamfer edges.
    pub fn find_all(&mut self, k: &dyn Kernel, data: &mut FaceGraph) -> Option<FaceGraph> {
        let count = data.nodes.len();
        if count == 0 {
            return None;
        }
        let mut out = FaceGraph::default();
        let mut elements = TemplateElements::new(k);
        for _ in 0..count {
            let Some(m) = find_match(data, &mut self.template, &mut elements) else {
                break;
            };
            let Some(first) = m.first_node() else {
                continue;
            };
            let Some(dn) = data.nodes.get(&first) else {
                continue;
            };
            if out.nodes.contains_key(&first) {
                continue;
            }
            out.add_node(clone_node(dn));
            for a in dn.arcs.clone() {
                let arc = &data.arcs[&a];
                if arc.data.role == roles::CHAMFER_EDGE {
                    if !out.arcs.contains_key(&a) {
                        out.add_arc(clone_arc(arc));
                    }
                    out.connect(first, a);
                }
            }
        }
        (!out.nodes.is_empty()).then_some(out)
    }

    /// Grows the chain from data node `d`: a chamfer face whose two chamfer edges
    /// pass is added with them, then the search crosses its straight edges.
    fn collect(&mut self, k: &dyn Kernel, data: &mut FaceGraph, d: Id, out: &mut FaceGraph) {
        let Some(node) = data.nodes.get_mut(&d) else {
            return;
        };
        if node.flag {
            return;
        }
        node.flag = true;
        self.visited.push(d);
        let Some(t0) = self.template.first_node() else {
            return;
        };
        let tarcs: Vec<Id> = self.template.arcs.keys().copied().collect();
        let mut elements = TemplateElements::new(k);
        use crate::recognition_graph::Elements;
        if !elements.node_test(&mut self.template, t0, data, d) {
            return;
        }
        let mut pick = |data: &mut FaceGraph, ta: Option<&Id>| -> Option<Id> {
            let ta = *ta?;
            let arcs: Vec<Id> = data.nodes[&d].arcs.iter().copied().collect();
            for a in arcs {
                if !data.arcs[&a].flag && elements.arc_test(&mut self.template, ta, data, a) {
                    data.arcs.get_mut(&a).expect("data arc").flag = true;
                    return Some(a);
                }
            }
            None
        };
        let arc1 = pick(data, tarcs.first());
        let arc2 = pick(data, tarcs.get(1));
        let Some(arc1) = arc1 else {
            return;
        };
        if !self.accept(k, data, d, arc1, arc2) {
            return;
        }
        out.add_node(clone_node(&data.nodes[&d]));
        out.add_arc(clone_arc(&data.arcs[&arc1]));
        out.connect(d, arc1);
        if let Some(arc2) = arc2 {
            out.add_arc(clone_arc(&data.arcs[&arc2]));
            out.connect(d, arc2);
        }
        let arcs: Vec<Id> = data.nodes[&d].arcs.iter().copied().collect();
        for a in arcs {
            let Some(edge) = data.arcs[&a].data.edge else {
                continue;
            };
            if curve_type(k, edge) >= 2 {
                continue;
            }
            let nodes: Vec<Id> = data.arcs[&a].nodes.iter().copied().collect();
            for n in nodes {
                self.collect(k, data, n, out);
            }
        }
    }

    /// Whether a chamfer face and its chamfer edges join the chain. A conical face
    /// always does. A planar face needs a neighbour across its first chamfer edge
    /// whose area differs from its own; that neighbour is tested again for the
    /// second edge, which must be two-sided. The faces on the chamfer edges are then
    /// marked visited so the chain does not take them as chamfer faces.
    fn accept(
        &mut self,
        k: &dyn Kernel,
        data: &mut FaceGraph,
        d: Id,
        arc1: Id,
        arc2: Option<Id>,
    ) -> bool {
        let dn = &data.nodes[&d].data;
        if dn.surface_type != 0 {
            return true;
        }
        let Some(face) = dn.face else {
            return false;
        };
        let own = entity_area(k, face);
        let Some(e1) = data.arcs[&arc1].data.edge else {
            return false;
        };
        let Some(neighbour) = other_face(k, e1, face) else {
            return false;
        };
        let theirs = entity_area(k, neighbour);
        if (theirs - own).abs() < 1e-6 {
            return false;
        }
        if let Some(arc2) = arc2 {
            let Some(e2) = data.arcs[&arc2].data.edge else {
                return false;
            };
            if k.edge_faces(e2).len() != 2 {
                return false;
            }
            if (entity_area(k, neighbour) - own).abs() < 1e-6 {
                return false;
            }
        }
        for arc in std::iter::once(arc1).chain(arc2) {
            let nodes: Vec<Id> = data.arcs[&arc].nodes.iter().copied().collect();
            if nodes.len() < 2 {
                continue;
            }
            for n in nodes {
                let node = data.nodes.get_mut(&n).expect("data node");
                if !node.flag {
                    node.flag = true;
                    self.visited.push(n);
                }
            }
        }
        true
    }

    /// Builds one chamfer from a chain: every chamfer face must measure the same
    /// distances; each adds itself with role 401 and a chamfer edge.
    #[must_use]
    pub fn build_feature(k: &dyn Kernel, chain: &FaceGraph) -> Option<FeatureChamfer> {
        if chain.nodes.is_empty() {
            return None;
        }
        let mut feature = FeatureChamfer::new();
        for node in chain.nodes.values() {
            let face = node.data.face?;
            let mut arcs = node.arcs.iter();
            let e1 = chain.arcs.get(arcs.next()?)?.data.edge?;
            let f1 = other_face(k, e1, face)?;
            let (f2, e2) = if node.arcs.len() < 2 {
                let verts = vertices_off_edge(k, face, e1);
                if verts.len() != 1 {
                    return None;
                }
                let own_edges = k.face_edges(face);
                let f2 = k
                    .vertex_faces(verts[0])
                    .into_iter()
                    .find(|f| !k.face_edges(*f).into_iter().any(|e| own_edges.contains(&e)))?;
                (f2, None)
            } else {
                let e2 = chain.arcs.get(arcs.next()?)?.data.edge?;
                (other_face(k, e2, face)?, Some(e2))
            };
            if !chamfer_parameters(k, face, f1, f2, e1, e2, &mut feature) {
                return None;
            }
            feature.base.add_face(face, roles::CHAMFER_FACE);
            feature.insert_chamfer_edge(Some(f1), Some(f2), Some(face));
        }
        Some(feature)
    }
}

/// The distances and angles of one chamfer face between `f1` and `f2`, along its
/// chamfer edges `e1` and `e2` (none for a conical face that ends in a point). The
/// first face of a chamfer sets its parameters; a later face must measure the same
/// distances, in either order.
fn chamfer_parameters(
    k: &dyn Kernel,
    face: usize,
    f1: usize,
    f2: usize,
    e1: usize,
    e2: Option<usize>,
    feature: &mut FeatureChamfer,
) -> bool {
    let (a1, a2, major, minor);
    match surface_type(k, face) {
        0 => {
            let Some(e2) = e2 else {
                return false;
            };
            let m1 = edge_middle_position(k, e1);
            let nc = k.face_normal_at(face, m1);
            if surface_type(k, f1) != 0 {
                return false;
            }
            let n1 = k.face_normal_at(f1, m1);
            let m2 = edge_middle_position(k, e2);
            if surface_type(k, f2) != 0 {
                return false;
            }
            let n2 = k.face_normal_at(f2, m2);
            a1 = angle_to(nc, n1);
            a2 = angle_to(nc, n2);
            let dist = FeatureChamfer::two_side_edges_dist(k, e1, e2);
            if equivalent_double_values(dist, 0.0) {
                return false;
            }
            let (c1, c2, c12) = (dot(n1, nc), dot(n2, nc), dot(n2, n1));
            let den = 1.0 - c12 * c12;
            major = ((1.0 - c2 * c2) / den).sqrt() * dist;
            minor = ((1.0 - c1 * c1) / den).sqrt() * dist;
            if !is_selective_fr() && !equivalent_double_values(c12, 0.0) {
                return false;
            }
        }
        3 => {
            let m1 = edge_middle_position(k, e1);
            let nc1 = k.face_normal_at(face, m1);
            let n1 = k.face_normal_at(f1, m1);
            let mut p: V3 = [0.0; 3];
            let mut nc2: V3 = [0.0; 3];
            match e2 {
                None => {
                    if let Some(v) = vertices_off_edge(k, face, e1).first() {
                        p = k.vertex_position(*v);
                        let q = add(m1, scale(sub(p, m1), 0.99));
                        nc2 = k.face_normal_at(face, q);
                    }
                }
                Some(e2) => {
                    p = edge_middle_position(k, e2);
                    nc2 = k.face_normal_at(face, p);
                }
            }
            let n2 = k.face_normal_at(f2, p);
            a1 = angle_to(nc1, n1);
            a2 = angle_to(nc2, n2);
            let dist = match e2 {
                None => k.edge_point_distance(e1, p),
                Some(e2) => FeatureChamfer::two_side_edges_dist(k, e1, e2),
            };
            if equivalent_double_values(dist, 0.0) {
                return false;
            }
            let (c1, c2, c12) = (dot(n1, nc1), dot(n2, nc2), dot(n2, n1));
            let den = 1.0 - c12 * c12;
            major = ((1.0 - c2 * c2) / den).sqrt() * dist;
            minor = ((1.0 - c1 * c1) / den).sqrt() * dist;
            if !is_selective_fr() && !equivalent_double_values(c12, 0.0) {
                return false;
            }
        }
        _ => return false,
    }
    let wide = |x: f64| x - MIN_ANGLE >= 1e-6;
    if !(wide(a1) && wide(a2) && wide(PI - a1 - a2)) {
        return false;
    }
    if feature.chamfer_edges.is_empty() {
        let t = if equivalent_double_values(major, minor) {
            chamfer_types::EQUAL_DISTANCE
        } else {
            chamfer_types::TWO_DISTANCES
        };
        feature.set_chamfer_type(t);
        feature.major_dist = major;
        feature.minor_dist = minor;
        feature.set_chamfer_faces(Some(f1), Some(f2));
        feature.major_angle = a1;
        feature.minor_angle = a2;
        return true;
    }
    let equal = feature.chamfer_type == chamfer_types::EQUAL_DISTANCE;
    if equivalent_double_values(feature.major_dist, major)
        && equivalent_double_values(feature.minor_dist, minor)
        && (equal || feature.major_face == Some(f1) || feature.minor_face == Some(f2))
    {
        return true;
    }
    equivalent_double_values(feature.major_dist, minor)
        && equivalent_double_values(feature.minor_dist, major)
        && (equal || feature.minor_face == Some(f1) || feature.major_face == Some(f2))
}

/// The chamfer finder.
#[derive(Clone, Copy, Debug, Default)]
pub struct FeatureChamferFinder;

impl FeatureChamferFinder {
    /// Whether a face can be a chamfer face: a plane or a cone.
    #[must_use]
    pub fn is_candidate_face(k: &dyn Kernel, face: usize) -> bool {
        matches!(surface_type(k, face), 0 | 3)
    }

    /// Finds one chamfer chain and builds it. A chain that does not build is set
    /// aside: its faces are held visited while the search runs again, and freed
    /// after.
    fn find_feature(k: &dyn Kernel, data: &mut FaceGraph) -> Option<FeatureChamfer> {
        let mut search = PatternChamfer::new();
        let chain = search.find_chain(k, data)?;
        if let Some(f) = PatternChamfer::build_feature(k, &chain) {
            return Some(f);
        }
        for id in &search.visited {
            if let Some(n) = data.nodes.get_mut(id) {
                n.flag = false;
            }
        }
        let held: Vec<Id> = chain.nodes.keys().copied().collect();
        let set = |data: &mut FaceGraph, on: bool| {
            for id in &held {
                if let Some(n) = data.nodes.get_mut(id) {
                    n.flag = on;
                }
            }
        };
        set(data, true);
        let found = Self::find_feature(k, data);
        set(data, false);
        found
    }

    /// Finds chamfers in `data`. Mode 0 runs the chain search, adding one chamfer
    /// per call; when none is left, the chamfers found so far are sorted by major
    /// distance. Mode 1 runs the match search and gathers every matched chamfer face
    /// into one chamfer. Other modes find nothing.
    pub fn find(
        k: &dyn Kernel,
        data: &mut FaceGraph,
        mode: i32,
        out: &mut Vec<FeatureChamfer>,
    ) -> bool {
        if mode == 0 {
            if let Some(f) = Self::find_feature(k, data) {
                out.push(f);
                return true;
            }
            if out.is_empty() {
                return false;
            }
            out.sort_by(|a, b| {
                a.major_dist
                    .partial_cmp(&b.major_dist)
                    .unwrap_or(std::cmp::Ordering::Equal)
            });
            return true;
        }
        if mode != 1 {
            return false;
        }
        let mut search = PatternChamfer::new();
        let Some(all) = search.find_all(k, data) else {
            return false;
        };
        match PatternChamfer::build_feature(k, &all) {
            Some(f) => {
                out.push(f);
                true
            }
            None => false,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_loader::load;
    use crate::recognition_testkit::TableKernel;

    /// A 45 degree chamfer of size 0.2 between the top plane z = 1 and the side
    /// plane x = 1 of a unit block, with its two end faces.
    fn chamfered_block() -> (TableKernel, [usize; 5]) {
        let mut k = TableKernel::default();
        let e1 = k.line([0.8, 0.0, 1.0], [0.8, 1.0, 1.0]);
        let e2 = k.line([1.0, 1.0, 0.8], [1.0, 0.0, 0.8]);
        let e3 = k.line([1.0, 0.0, 0.8], [0.8, 0.0, 1.0]);
        let e4 = k.line([0.8, 1.0, 1.0], [1.0, 1.0, 0.8]);
        for e in [e1, e2] {
            k.edges[e].convex = true;
        }
        let s = 0.5_f64.sqrt();
        let chamfer = k.face(0, &[e1, e4, e2, e3]);
        let top = k.face(0, &[e1]);
        let side = k.face(0, &[e2]);
        let front = k.face(0, &[e3]);
        let back = k.face(0, &[e4]);
        let set = |k: &mut TableKernel, f: usize, n: [f64; 3], p: [f64; 3], area: f64| {
            k.faces[f].normal = n;
            k.faces[f].point = p;
            k.faces[f].area = area;
        };
        set(&mut k, chamfer, [s, 0.0, s], [0.8, 0.0, 1.0], 0.2 / s);
        set(&mut k, top, [0.0, 0.0, 1.0], [0.0, 0.0, 1.0], 0.8);
        set(&mut k, side, [1.0, 0.0, 0.0], [1.0, 0.0, 0.0], 0.8);
        set(&mut k, front, [0.0, -1.0, 0.0], [0.0, 0.0, 0.0], 0.98);
        set(&mut k, back, [0.0, 1.0, 0.0], [0.0, 1.0, 0.0], 0.98);
        (k, [chamfer, top, side, front, back])
    }

    #[test]
    fn the_chain_search_measures_an_equal_distance_chamfer_once() {
        let (k, faces) = chamfered_block();
        let mut data = load(&k, &faces).expect("graph");
        let mut found = Vec::new();
        assert!(FeatureChamferFinder::find(&k, &mut data, 0, &mut found));
        assert_eq!(found.len(), 1);
        let c = &found[0];
        assert_eq!(c.base.faces, vec![faces[0]]);
        assert_eq!(c.base.face_roles[&faces[0]], roles::CHAMFER_FACE);
        assert_eq!(c.chamfer_type, chamfer_types::EQUAL_DISTANCE);
        assert!((c.major_dist - 0.2).abs() < 1e-9 && (c.minor_dist - 0.2).abs() < 1e-9);
        assert!((c.major_angle - PI / 4.0).abs() < 1e-9);
        assert_eq!(c.major_face, Some(faces[1]));
        assert_eq!(c.minor_face, Some(faces[2]));
        assert_eq!(c.chamfer_edges.len(), 1);
        assert!(FeatureChamferFinder::find(&k, &mut data, 0, &mut found));
        assert_eq!(found.len(), 1);
    }

    #[test]
    fn a_face_as_large_as_its_neighbour_is_not_a_chamfer() {
        let (mut k, faces) = chamfered_block();
        k.faces[faces[1]].area = k.faces[faces[0]].area;
        let mut data = load(&k, &faces).expect("graph");
        let mut found = Vec::new();
        assert!(!FeatureChamferFinder::find(&k, &mut data, 0, &mut found));
        assert!(found.is_empty());
    }

    #[test]
    fn candidate_faces_are_planes_and_cones() {
        let mut k = TableKernel::default();
        let plane = k.face(0, &[]);
        let cone = k.face(3, &[]);
        let cylinder = k.face(1, &[]);
        assert!(FeatureChamferFinder::is_candidate_face(&k, plane));
        assert!(FeatureChamferFinder::is_candidate_face(&k, cone));
        assert!(!FeatureChamferFinder::is_candidate_face(&k, cylinder));
    }
}
