//! The fillet finder of the recogniser (§11.3): grows chains of fillet faces that
//! share a radius across their rail edges, matches the fillet template, and builds
//! a fillet feature from each match.

use crate::feature_fillet::{
    FeatureFillet, get_face_radius, get_face_single_radius, get_set_back_face_radius,
    is_setback_face, is_valid_face,
};
use crate::fr_feature_manager::FrFeatureManager;
use crate::recognition_geometry::{Kernel, equivalent_double_values, length, surface_type};
use crate::recognition_graph::{Elements, FaceGraph, Id, clone_arc, clone_node, find_match};
use crate::recognition_patterns::Template;
use crate::recognition_templates::{TemplateElements, roles};

/// Whether `edge` runs along a fillet of radius `r`: a circle or ellipse of that
/// radius, or a convex or concave intersection curve.
#[must_use]
pub fn is_rail_edge(k: &dyn Kernel, edge: usize, r: f64) -> bool {
    if k.is_edge_circular(edge) {
        let e = k.ellipse_parameters(edge);
        if equivalent_double_values(length(e.major_axis), r.abs()) {
            return true;
        }
    }
    let tangent = !k.is_edge_concave(edge) && !k.is_edge_convex(edge);
    if k.is_edge_elliptical(edge) {
        let e = k.ellipse_parameters(edge);
        if equivalent_double_values((length(e.major_axis) * e.ratio).abs(), r.abs()) {
            return true;
        }
    }
    k.is_edge_intcurve(edge) && !tangent
}

/// The other face across a two-sided edge.
fn other_face(k: &dyn Kernel, edge: usize, face: usize) -> Option<usize> {
    let faces = k.edge_faces(edge);
    (faces.len() == 2).then(|| if faces[0] == face { faces[1] } else { faces[0] })
}

/// The fillet finder.
#[derive(Clone, Debug, Default)]
pub struct FeatureFilletFinder {
    /// The faces the chain searches have visited, in visit order.
    pub visited: Vec<usize>,
}

impl FeatureFilletFinder {
    /// A finder with no visited faces.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Follows the rail edges of `face` into neighbours of radius `r`.
    fn follow_rails(
        &mut self,
        k: &dyn Kernel,
        face: usize,
        r: f64,
        chain: &mut Vec<usize>,
    ) -> bool {
        for edge in k.face_edges(face) {
            if !is_rail_edge(k, edge, r) || k.edge_faces(edge).len() != 2 {
                continue;
            }
            let Some(other) = other_face(k, edge, face) else {
                return false;
            };
            if !equivalent_double_values(get_face_single_radius(k, other), r) {
                continue;
            }
            if !self.grow(k, other, r, chain) {
                return false;
            }
        }
        true
    }

    /// Grows `chain` from `face` through neighbours that share radius `r`.
    pub fn grow(&mut self, k: &dyn Kernel, face: usize, r: f64, chain: &mut Vec<usize>) -> bool {
        if self.visited.contains(&face) {
            return true;
        }
        self.visited.push(face);
        if !is_valid_face(k, face) {
            return false;
        }
        chain.push(face);
        self.follow_rails(k, face, r, chain)
    }

    /// Seeds a chain at `face` with its own radius; a face of no radius fails.
    pub fn seed(&mut self, k: &dyn Kernel, face: usize, chain: &mut Vec<usize>) -> bool {
        let r = get_face_single_radius(k, face);
        if r == 0.0 {
            return false;
        }
        if self.visited.contains(&face) {
            return true;
        }
        self.visited.push(face);
        if !is_valid_face(k, face) {
            return false;
        }
        chain.push(face);
        self.follow_rails(k, face, r, chain)
    }

    /// Gathers one combined chain from `faces`, each grown with its own radius.
    pub fn gather(&mut self, k: &dyn Kernel, faces: &[usize], out: &mut Vec<usize>) -> bool {
        self.visited.clear();
        let mut chain = Vec::new();
        for &face in faces {
            let r = get_face_single_radius(k, face);
            if !is_valid_face(k, face) || r == 0.0 || self.visited.contains(&face) {
                continue;
            }
            self.visited.push(face);
            chain.push(face);
            if !self.follow_rails(k, face, r, &mut chain) {
                return false;
            }
        }
        *out = chain;
        true
    }

    /// Keeps the removable faces that are valid fillet faces in both the working
    /// copy and the source body, ordered by ascending radius magnitude; faces of no
    /// radius come last.
    #[must_use]
    pub fn prepare(k: &dyn Kernel, m: &FrFeatureManager, faces: &[usize]) -> Option<Vec<usize>> {
        let mut kept = Vec::new();
        m.remove_non_removed_faces(faces, &mut kept);
        if kept.is_empty() {
            return None;
        }
        let mut chosen = Vec::new();
        let mut radii = Vec::new();
        for f in kept {
            let Some(src) = m.find_source_face(f) else {
                continue;
            };
            if is_valid_face(k, f) && is_valid_face(k, src) {
                radii.push(get_face_single_radius(k, f));
                chosen.push(f);
            }
        }
        let mut out = Vec::with_capacity(chosen.len());
        for _ in 0..chosen.len() {
            let mut idx = 0;
            let mut best = radii[0];
            for (i, &d) in radii.iter().enumerate() {
                if !equivalent_double_values(d, 0.0)
                    && (equivalent_double_values(best, 0.0) || best.abs() - d.abs() > 1e-6)
                {
                    idx = i;
                    best = d;
                }
            }
            radii[idx] = 0.0;
            out.push(chosen[idx]);
        }
        Some(out)
    }

    /// Finds corners where three or more cylinder faces meet at a vertex. With
    /// `remove`, those faces' nodes leave the graph and the result says whether any
    /// did; without, the result says whether a corner exists.
    pub fn remove_corners(k: &dyn Kernel, graph: &mut FaceGraph, remove: bool) -> bool {
        if graph.nodes.len() < 3 {
            return false;
        }
        let mut cylinders = Vec::new();
        let mut vertices = Vec::new();
        for node in graph.nodes.values() {
            let Some(face) = node.data.face else {
                return false;
            };
            if surface_type(k, face) == 1 {
                cylinders.push(face);
                vertices.extend(k.face_vertices(face));
            }
        }
        let mut corner_faces = Vec::new();
        for v in vertices {
            let faces = k.vertex_faces(v);
            if faces.len() <= 2 {
                continue;
            }
            let meeting: Vec<usize> = faces
                .into_iter()
                .filter(|f| cylinders.contains(f))
                .collect();
            if meeting.len() < 3 {
                continue;
            }
            if !remove {
                return true;
            }
            corner_faces.extend(meeting);
        }
        if corner_faces.is_empty() {
            return false;
        }
        let ids: Vec<Id> = graph
            .nodes
            .values()
            .filter(|n| n.data.face.is_some_and(|f| corner_faces.contains(&f)))
            .map(|n| n.id)
            .collect();
        for id in ids {
            graph.remove_node(id);
        }
        true
    }

    /// Runs the fillet template on `data` in `mode` (0 search, 1 first-node) and adds
    /// the fillets it builds to `out`.
    pub fn find(
        &mut self,
        k: &dyn Kernel,
        data: &mut FaceGraph,
        mode: i32,
        out: &mut Vec<FeatureFillet>,
    ) -> bool {
        let mut pattern = PatternFillet::new(k);
        match mode {
            1 => {
                if Self::remove_corners(k, data, false) {
                    return false;
                }
                match pattern
                    .find_first_node(data)
                    .and_then(|r| pattern.build(&r))
                {
                    Some(f) => {
                        out.push(f);
                        true
                    }
                    None => false,
                }
            }
            0 => {
                Self::remove_corners(k, data, true);
                if let Some(f) = pattern.find(data).and_then(|r| pattern.build(&r)) {
                    out.push(f);
                }
                !out.is_empty()
            }
            _ => false,
        }
    }
}

/// One search with the fillet template.
#[allow(missing_debug_implementations)]
pub struct PatternFillet<'k> {
    kernel: &'k dyn Kernel,
    elements: TemplateElements<'k>,
    /// The fillet template: one fillet face with two rail arcs.
    pub template: FaceGraph,
}

impl<'k> PatternFillet<'k> {
    /// A search over `kernel`.
    #[must_use]
    pub fn new(kernel: &'k dyn Kernel) -> Self {
        Self {
            kernel,
            elements: TemplateElements::new(kernel),
            template: Template::Fillet.graph(),
        }
    }

    fn radius_at(&self, face: usize, edge: Option<usize>) -> f64 {
        match edge {
            Some(e) if is_setback_face(self.kernel, face) => {
                get_set_back_face_radius(self.kernel, face, e)
            }
            _ => get_face_single_radius(self.kernel, face),
        }
    }

    /// Drops round fillet faces whose rails lead out of `result`; `None` when a rail
    /// is not two-sided.
    fn prune_round_faces(&self, result: &mut FaceGraph) -> Option<()> {
        let round: Vec<Id> = result
            .nodes
            .values()
            .filter(|n| n.data.role == roles::FILLET_FACE_ROUND)
            .map(|n| n.id)
            .collect();
        for id in round {
            let Some(face) = result.nodes[&id].data.face else {
                continue;
            };
            let edges: Vec<usize> = result.nodes[&id]
                .arcs
                .iter()
                .filter_map(|a| result.arcs.get(a).and_then(|a| a.data.edge))
                .collect();
            for edge in edges {
                let other = other_face(self.kernel, edge, face)?;
                if !result.nodes.values().any(|n| n.data.face == Some(other)) {
                    result.remove_node(id);
                    break;
                }
            }
        }
        Some(())
    }

    /// The search: grows a fillet chain from each free data node that is not a
    /// setback face, until one gives a non-empty result.
    pub fn find(&mut self, data: &mut FaceGraph) -> Option<FaceGraph> {
        if data.nodes.is_empty() || self.template.nodes.len() != 1 {
            return None;
        }
        loop {
            let d = data
                .nodes
                .values()
                .find(|n| !n.flag && !n.data.face.is_some_and(|f| is_setback_face(self.kernel, f)))
                .map(|n| n.id)?;
            let face = data.nodes[&d].data.face?;
            let (mut r1, mut r2) = (0.0, 0.0);
            get_face_radius(self.kernel, face, &mut r1, &mut r2);
            if r1 == 0.0 {
                data.nodes.get_mut(&d).expect("data node").flag = true;
                continue;
            }
            let mut result = FaceGraph::default();
            if self.collect(data, d, r1, &mut result) && !result.nodes.is_empty() {
                if self.prune_round_faces(&mut result).is_none() {
                    continue;
                }
                if !result.nodes.is_empty() {
                    return Some(result);
                }
            }
        }
    }

    /// Collects data node `d` and its same-radius neighbours into `result`.
    pub fn collect(&mut self, data: &mut FaceGraph, d: Id, r: f64, result: &mut FaceGraph) -> bool {
        let Some(node) = data.nodes.get(&d) else {
            return false;
        };
        if node.flag {
            return false;
        }
        data.nodes.get_mut(&d).expect("data node").flag = true;
        let Some(t0) = self.template.first_node() else {
            return false;
        };
        if !self.elements.node_test(&mut self.template, t0, data, d) {
            return false;
        }
        let tarcs: Vec<Id> = self.template.arcs.keys().copied().collect();
        let mut rails = [None, None];
        for (slot, ta) in tarcs.iter().take(2).enumerate() {
            let arcs: Vec<Id> = data.nodes[&d].arcs.iter().copied().collect();
            for a in arcs {
                if !data.arcs[&a].flag && self.elements.arc_test(&mut self.template, *ta, data, a) {
                    rails[slot] = Some(a);
                }
            }
            match rails[slot] {
                Some(a) => data.arcs.get_mut(&a).expect("data arc").flag = true,
                None => return false,
            }
        }
        let face = data.nodes[&d].data.face;
        let mut r = r;
        let arcs: Vec<Id> = data.nodes[&d].arcs.iter().copied().collect();
        for a in arcs {
            if data.arcs[&a].data.role == roles::FILLET_RAIL {
                continue;
            }
            let edge = data.arcs[&a].data.edge;
            if let (Some(f), Some(e)) = (face, edge)
                && is_setback_face(self.kernel, f)
            {
                r = get_set_back_face_radius(self.kernel, f, e);
            }
            let Some(e) = edge else { continue };
            if !is_rail_edge(self.kernel, e, r) || data.arcs[&a].nodes.is_empty() {
                continue;
            }
            let neighbours: Vec<Id> = data.arcs[&a].nodes.iter().copied().collect();
            for n in neighbours {
                let Some(nf) = data.nodes[&n].data.face else {
                    continue;
                };
                let r2 = if data.nodes[&n].data.surface_type == 7 {
                    r
                } else {
                    self.radius_at(nf, Some(e))
                };
                let eq = equivalent_double_values(r, r2);
                let spline_three = data.nodes[&d].arcs.len() == 3
                    && face.is_some_and(|f| self.kernel.is_face_spline(f));
                if spline_three && !eq {
                    continue;
                }
                let tangent = self.kernel.is_edge_tangent(e);
                if (!tangent || eq)
                    && !data.nodes[&n].flag
                    && (!eq || !self.collect(data, n, r, result))
                {
                    return false;
                }
            }
        }
        if !result.nodes.contains_key(&d) {
            result.add_node(clone_node(&data.nodes[&d]));
        }
        for a in rails.into_iter().flatten() {
            if !result.arcs.contains_key(&a) {
                result.add_arc(clone_arc(&data.arcs[&a]));
            }
            result.connect(d, a);
        }
        true
    }

    /// The first-node search: matches the template once per data node and keeps
    /// each match's fillet face with its rail arcs.
    pub fn find_first_node(&mut self, data: &mut FaceGraph) -> Option<FaceGraph> {
        let mut result = FaceGraph::default();
        for _ in 0..data.nodes.len() {
            let Some(m) = find_match(data, &mut self.template, &mut self.elements) else {
                break;
            };
            let Some(d) = m.first_node() else { break };
            if !result.nodes.contains_key(&d) {
                result.add_node(clone_node(&data.nodes[&d]));
            }
            let arcs: Vec<Id> = data.nodes[&d].arcs.iter().copied().collect();
            for a in arcs {
                let role = data.arcs[&a].data.role;
                if role != roles::FILLET_RAIL && role != roles::FILLET_RAIL_ROUND {
                    continue;
                }
                if !result.arcs.contains_key(&a) {
                    result.add_arc(clone_arc(&data.arcs[&a]));
                }
                result.connect(d, a);
            }
        }
        self.prune_round_faces(&mut result)?;
        (!result.nodes.is_empty()).then_some(result)
    }

    /// Builds a fillet from the faces of `result`, with their roles; `None` when the
    /// fillet cannot be parameterised.
    pub fn build(&self, result: &FaceGraph) -> Option<FeatureFillet> {
        let mut f = FeatureFillet::new();
        for n in result.nodes.values() {
            if let Some(face) = n.data.face {
                f.base.add_face(face, n.data.role);
            }
        }
        f.parameterize(self.kernel).then_some(f)
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::recognition_geometry::{ConeInfo, EllipseParameters};
    use crate::recognition_loader::load;
    use crate::recognition_testkit::{TEdge, TableKernel};

    fn rail(k: &mut TableKernel, r: f64) -> usize {
        k.edge(TEdge {
            curve: 1,
            sweep: PI / 2.0,
            ellipse: EllipseParameters {
                major_axis: [r, 0.0, 0.0],
                ratio: 1.0,
                ..EllipseParameters::default()
            },
            ..TEdge::default()
        })
    }

    /// A cylindrical fillet face of radius `r`: two tangent lines and `rails`.
    fn cylinder(k: &mut TableKernel, r: f64, rails: &[usize]) -> usize {
        let mut edges = Vec::new();
        for _ in 0..2 {
            edges.push(k.edge(TEdge {
                curve: 0,
                tangent: true,
                ..TEdge::default()
            }));
        }
        edges.extend_from_slice(rails);
        let f = k.face(1, &edges);
        k.faces[f].cone = Some(ConeInfo {
            major_axis: [r, 0.0, 0.0],
            ..ConeInfo::default()
        });
        f
    }

    #[test]
    fn a_rail_is_a_circle_of_the_radius_or_a_sharp_intersection_curve() {
        let mut k = TableKernel::default();
        let circle = rail(&mut k, 2.0);
        assert!(is_rail_edge(&k, circle, -2.0));
        assert!(!is_rail_edge(&k, circle, 3.0));
        let sharp = k.edge(TEdge {
            curve: 3,
            convex: true,
            ..TEdge::default()
        });
        assert!(is_rail_edge(&k, sharp, 7.0));
        let smooth = k.edge(TEdge {
            curve: 3,
            ..TEdge::default()
        });
        assert!(!is_rail_edge(&k, smooth, 7.0));
    }

    #[test]
    fn a_chain_follows_rails_only_into_faces_of_the_same_radius() {
        let mut k = TableKernel::default();
        let shared = rail(&mut k, 2.0);
        let other = rail(&mut k, 2.0);
        let a = cylinder(&mut k, 2.0, &[shared, other]);
        let b = cylinder(&mut k, 2.0, &[shared]);
        let c = cylinder(&mut k, 5.0, &[other]);
        let mut finder = FeatureFilletFinder::new();
        let mut chain = Vec::new();
        assert!(finder.seed(&k, a, &mut chain));
        assert_eq!(chain, vec![a, b]);
        let mut gathered = Vec::new();
        assert!(finder.gather(&k, &[c, a], &mut gathered));
        assert_eq!(gathered, vec![c, a, b]);
    }

    #[test]
    fn prepare_keeps_removable_source_faces_by_ascending_radius() {
        let mut k = TableKernel::default();
        let a = cylinder(&mut k, 2.0, &[]);
        let b = cylinder(&mut k, 1.0, &[]);
        let c = cylinder(&mut k, 3.0, &[]);
        let d = cylinder(&mut k, 0.5, &[]);
        let mut m = FrFeatureManager::default();
        m.source_faces.extend([a, b, c]);
        m.add_non_removed_face(c);
        assert_eq!(
            FeatureFilletFinder::prepare(&k, &m, &[a, b, c, d]),
            Some(vec![b, a])
        );
        m.add_non_removed_face(a);
        m.add_non_removed_face(b);
        m.add_non_removed_face(d);
        assert_eq!(FeatureFilletFinder::prepare(&k, &m, &[a, b, c, d]), None);
    }

    #[test]
    fn three_cylinders_at_one_vertex_are_a_corner() {
        let mut k = TableKernel::default();
        let faces: Vec<usize> = (0..3).map(|_| cylinder(&mut k, 1.0, &[])).collect();
        let mut g = load(&k, &faces).expect("graph");
        assert!(FeatureFilletFinder::remove_corners(&k, &mut g, false));
        assert_eq!(g.nodes.len(), 3);
        assert!(FeatureFilletFinder::remove_corners(&k, &mut g, true));
        assert!(g.nodes.is_empty());
        let two: Vec<usize> = faces[..2].to_vec();
        let mut g = load(&k, &two).expect("graph");
        assert!(!FeatureFilletFinder::remove_corners(&k, &mut g, true));
    }
}
