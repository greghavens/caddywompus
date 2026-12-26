//! The graph loader of the recogniser (§11.3): builds the face and edge graph of a
//! set of faces.

use crate::recognition_geometry::{Kernel, curve_type, edge_angle, surface_type};
use crate::recognition_graph::{Arc, EdgeArc, FaceGraph, FaceNode, Id, Node};

/// The node of `face`, adding it with its loop count, convex and concave edge counts
/// and surface type when the graph has none.
pub fn add_face(k: &dyn Kernel, g: &mut FaceGraph, face: usize) -> Id {
    if let Some(n) = g.nodes.values().find(|n| n.data.face == Some(face)) {
        return n.id;
    }
    let edges = k.face_edges(face);
    let count = |f: &dyn Fn(usize) -> bool| {
        i32::try_from(edges.iter().filter(|e| f(**e)).count()).unwrap_or(i32::MAX)
    };
    let data = FaceNode {
        face: Some(face),
        loop_count: i32::try_from(k.face_loops(face).len()).unwrap_or(i32::MAX),
        convex_count: count(&|e| k.is_edge_convex(e)),
        concave_count: count(&|e| k.is_edge_concave(e)),
        surface_type: surface_type(k, face),
        flag: false,
        ..FaceNode::default()
    };
    g.add_node(Node::new(data))
}

/// Loads the graph of `faces`: a node per face and an arc per edge of those faces,
/// joined to every listed face that uses it. `None` for no faces.
#[must_use]
pub fn load(k: &dyn Kernel, faces: &[usize]) -> Option<FaceGraph> {
    if faces.is_empty() {
        return None;
    }
    let mut g = FaceGraph::default();
    for &face in faces {
        let node = add_face(k, &mut g, face);
        for edge in k.face_edges(face) {
            let existing = g
                .arcs
                .values()
                .find(|a| a.data.edge == Some(edge))
                .map(|a| a.id);
            let arc = existing.unwrap_or_else(|| {
                g.add_arc(Arc::new(EdgeArc {
                    edge: Some(edge),
                    angle: edge_angle(k, edge),
                    convex: k.is_edge_convex(edge),
                    concave: k.is_edge_concave(edge),
                    curve_type: curve_type(k, edge),
                    ..EdgeArc::default()
                }))
            });
            g.connect(node, arc);
        }
    }
    Some(g)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_testkit::{TEdge, TableKernel};

    #[test]
    fn faces_sharing_an_edge_share_its_arc() {
        let mut k = TableKernel::default();
        let shared = k.edge(TEdge {
            curve: 0,
            concave: true,
            ..TEdge::default()
        });
        let own = k.line([0.0; 3], [1.0, 0.0, 0.0]);
        let a = k.face(0, &[shared, own]);
        let b = k.face(1, &[shared]);
        let g = load(&k, &[a, b]).expect("graph");
        assert_eq!(g.nodes.len(), 2);
        assert_eq!(g.arcs.len(), 2);
        let arc = g
            .arcs
            .values()
            .find(|x| x.data.edge == Some(shared))
            .unwrap();
        assert_eq!(arc.nodes.len(), 2);
        assert!(arc.data.concave);
        let na = g.nodes.values().find(|n| n.data.face == Some(a)).unwrap();
        assert_eq!((na.data.concave_count, na.data.loop_count), (1, 1));
        assert!(load(&k, &[]).is_none());
    }
}
