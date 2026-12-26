//! The template graphs of the recogniser (§11.3).
//!
//! Each template is a small graph of template nodes and arcs, each carrying the test
//! of its kind. Nodes and arcs are added in the order the original adds them, so the
//! first template node, where the matcher starts, is the same.

use crate::feature_hole::{FeatureHole, hole_types};
use crate::recognition::{
    TEMPLATE_CHAMFER, TEMPLATE_EXTRUDE_CUT, TEMPLATE_EXTRUDE_CUT_SIDE,
    TEMPLATE_EXTRUDE_CUT_THROUGH, TEMPLATE_EXTRUDE_JOIN, TEMPLATE_EXTRUDE_JOIN_SIDE,
    TEMPLATE_FILLET, TEMPLATE_REVOLVE_ANGLE, TEMPLATE_REVOLVE_FULL,
};
use crate::recognition_geometry::{Kernel, is_two_cones_co_axis};
use crate::recognition_graph::{Arc, ArcKind, EdgeArc, FaceGraph, FaceNode, Id, Node, NodeKind};
use crate::recognition_templates::roles;

/// The surface type code of a plane.
const PLANE: i32 = 0;
/// The surface type code of a cylinder.
const CYLINDER: i32 = 1;
/// The surface type code of a cone.
const CONE: i32 = 3;

/// A recogniser template.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Template {
    /// Extrude cut.
    ExtrudeCut,
    /// Extrude cut with side interaction.
    ExtrudeCutSideInteraction,
    /// Extrude cut through.
    ExtrudeCutThrough,
    /// Extrude join.
    ExtrudeJoin,
    /// Extrude join with side interaction.
    ExtrudeJoinSideInteraction,
    /// Drilled hole with a flat bottom.
    HoleDrilledFlat,
    /// Drilled hole with a cone tip.
    HoleDrilledAngle,
    /// Drilled hole through.
    HoleDrilledToNext,
    /// Counterbore hole with a flat bottom.
    HoleCBoreFlat,
    /// Counterbore hole with a cone tip.
    HoleCBoreAngle,
    /// Counterbore hole through.
    HoleCBoreToNext,
    /// Countersink hole with a flat bottom.
    HoleCSinkFlat,
    /// Countersink hole with a cone tip.
    HoleCSinkAngle,
    /// Countersink hole through.
    HoleCSinkToNext,
    /// Revolve by angle.
    RevolveAngle,
    /// Full revolve.
    RevolveFull,
    /// Fillet.
    Fillet,
    /// Chamfer.
    Chamfer,
}

/// The head of a hole template.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Head {
    Drilled,
    CBore,
    CSink,
}

/// The end of a hole template.
#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    Flat,
    Angle,
    ToNext,
}

impl Template {
    /// Every template.
    pub const ALL: [Self; 18] = [
        Self::ExtrudeCut,
        Self::ExtrudeCutSideInteraction,
        Self::ExtrudeCutThrough,
        Self::ExtrudeJoin,
        Self::ExtrudeJoinSideInteraction,
        Self::HoleDrilledFlat,
        Self::HoleDrilledAngle,
        Self::HoleDrilledToNext,
        Self::HoleCBoreFlat,
        Self::HoleCBoreAngle,
        Self::HoleCBoreToNext,
        Self::HoleCSinkFlat,
        Self::HoleCSinkAngle,
        Self::HoleCSinkToNext,
        Self::RevolveAngle,
        Self::RevolveFull,
        Self::Fillet,
        Self::Chamfer,
    ];

    /// The template's class name, as the catalog lists it.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::ExtrudeCut => TEMPLATE_EXTRUDE_CUT,
            Self::ExtrudeCutSideInteraction => TEMPLATE_EXTRUDE_CUT_SIDE,
            Self::ExtrudeCutThrough => TEMPLATE_EXTRUDE_CUT_THROUGH,
            Self::ExtrudeJoin => TEMPLATE_EXTRUDE_JOIN,
            Self::ExtrudeJoinSideInteraction => TEMPLATE_EXTRUDE_JOIN_SIDE,
            Self::HoleDrilledFlat => "PatternHoleDrilledFlat",
            Self::HoleDrilledAngle => "PatternHoleDrilledAngle",
            Self::HoleDrilledToNext => "PatternHoleDrilledToNext",
            Self::HoleCBoreFlat => "PatternHoleCBoreFlat",
            Self::HoleCBoreAngle => "PatternHoleCBoreAngle",
            Self::HoleCBoreToNext => "PatternHoleCBoreToNext",
            Self::HoleCSinkFlat => "PatternHoleCSinkFlat",
            Self::HoleCSinkAngle => "PatternHoleCSinkAngle",
            Self::HoleCSinkToNext => "PatternHoleCSinkToNext",
            Self::RevolveAngle => TEMPLATE_REVOLVE_ANGLE,
            Self::RevolveFull => TEMPLATE_REVOLVE_FULL,
            Self::Fillet => TEMPLATE_FILLET,
            Self::Chamfer => TEMPLATE_CHAMFER,
        }
    }

    /// The head and end of a hole template.
    const fn hole(self) -> Option<(Head, End)> {
        Some(match self {
            Self::HoleDrilledFlat => (Head::Drilled, End::Flat),
            Self::HoleDrilledAngle => (Head::Drilled, End::Angle),
            Self::HoleDrilledToNext => (Head::Drilled, End::ToNext),
            Self::HoleCBoreFlat => (Head::CBore, End::Flat),
            Self::HoleCBoreAngle => (Head::CBore, End::Angle),
            Self::HoleCBoreToNext => (Head::CBore, End::ToNext),
            Self::HoleCSinkFlat => (Head::CSink, End::Flat),
            Self::HoleCSinkAngle => (Head::CSink, End::Angle),
            Self::HoleCSinkToNext => (Head::CSink, End::ToNext),
            _ => return None,
        })
    }

    /// Builds the template's graph.
    #[must_use]
    pub fn graph(self) -> FaceGraph {
        let mut g = FaceGraph::default();
        if let Some((head, end)) = self.hole() {
            build_hole(&mut g, head, end);
            return g;
        }
        match self {
            Self::ExtrudeCut => build_extrude(&mut g, NodeKind::ExtrudeCutClue, false),
            Self::ExtrudeCutSideInteraction => {
                build_extrude(&mut g, NodeKind::ExtrudeCutClueSideInteraction, false);
            }
            Self::ExtrudeJoin => build_extrude(&mut g, NodeKind::ExtrudeJoinClue, true),
            Self::ExtrudeJoinSideInteraction => {
                build_extrude(&mut g, NodeKind::ExtrudeJoinClueSideInteraction, true);
            }
            Self::ExtrudeCutThrough => {
                node(
                    &mut g,
                    NodeKind::ExtrudeCutThroughClue,
                    Some(roles::EXTRUDE_SIDE),
                    None,
                );
            }
            Self::RevolveAngle | Self::RevolveFull => {
                node(&mut g, NodeKind::Revolve, None, None);
            }
            Self::Fillet => {
                let n = node(&mut g, NodeKind::Fillet, None, None);
                let a = arc(&mut g, ArcKind::Fillet, None, None);
                let b = arc(&mut g, ArcKind::Fillet, None, None);
                g.connect(n, a);
                g.connect(n, b);
            }
            Self::Chamfer => {
                let a = arc(&mut g, ArcKind::Chamfer, None, None);
                let b = arc(&mut g, ArcKind::Chamfer, None, None);
                let n = node(
                    &mut g,
                    NodeKind::ChamferBase,
                    Some(roles::CHAMFER_FACE),
                    None,
                );
                g.connect(n, a);
                g.connect(n, b);
            }
            _ => {}
        }
        g
    }
}

/// Adds a template node with an optional role and surface type.
fn node(g: &mut FaceGraph, kind: NodeKind, role: Option<i32>, surface: Option<i32>) -> Id {
    let mut data = FaceNode {
        kind,
        ..FaceNode::default()
    };
    if let Some(role) = role {
        data.role = role;
    }
    if let Some(surface) = surface {
        data.surface_type = surface;
    }
    g.add_node(Node::new(data))
}

/// Adds a template arc with an optional role and convex flag.
fn arc(g: &mut FaceGraph, kind: ArcKind, role: Option<i32>, convex: Option<bool>) -> Id {
    let mut data = EdgeArc {
        kind,
        ..EdgeArc::default()
    };
    if let Some(role) = role {
        data.role = role;
    }
    if let Some(convex) = convex {
        data.convex = convex;
    }
    g.add_arc(Arc::new(data))
}

/// The first template arc, in id order, with `role`.
fn arc_with_role(g: &FaceGraph, role: i32) -> Option<Id> {
    g.arcs.values().find(|a| a.data.role == role).map(|a| a.id)
}

/// The first template node, in id order, with `role`.
fn node_with_role(g: &FaceGraph, role: i32) -> Option<Id> {
    g.nodes.values().find(|n| n.data.role == role).map(|n| n.id)
}

/// The extrude templates: a side node, a planar floor node of `floor` kind, and one
/// arc between them, convex for a join and not convex for a cut.
fn build_extrude(g: &mut FaceGraph, floor: NodeKind, convex: bool) {
    let side = node(g, NodeKind::ExtrudeSide, Some(roles::EXTRUDE_SIDE), None);
    let floor = node(g, floor, Some(roles::EXTRUDE_FLOOR), Some(PLANE));
    let a = arc(g, ArcKind::Extrude, None, Some(convex));
    g.connect(floor, a);
    g.connect(side, a);
}

/// The hole templates: the main cylinder with its top and bottom arcs, then the
/// head, then the end.
fn build_hole(g: &mut FaceGraph, head: Head, end: End) {
    let main = node(g, NodeKind::Hole, Some(roles::HOLE_MAIN), Some(CYLINDER));
    let top = arc(g, ArcKind::Hole, Some(roles::HOLE_TOP_EDGE), None);
    let bottom = arc(g, ArcKind::Hole, Some(roles::HOLE_BOTTOM_EDGE), None);
    g.connect(main, top);
    g.connect(main, bottom);
    match head {
        Head::Drilled => {}
        Head::CBore => {
            let bore = node(g, NodeKind::Hole, Some(roles::HOLE_CBORE), Some(CYLINDER));
            let shoulder = node(
                g,
                NodeKind::Hole,
                Some(roles::HOLE_CBORE_SHOULDER),
                Some(PLANE),
            );
            if let Some(top) = arc_with_role(g, roles::HOLE_TOP_EDGE) {
                g.connect(shoulder, top);
            }
            let step = arc(g, ArcKind::Hole, None, Some(false));
            let opening = arc(g, ArcKind::Hole, None, None);
            g.connect(shoulder, step);
            g.connect(bore, step);
            g.connect(bore, opening);
        }
        Head::CSink => {
            let sink = node(g, NodeKind::Hole, Some(roles::HOLE_CSINK), Some(CONE));
            let opening = arc(g, ArcKind::Hole, None, None);
            if let Some(top) = arc_with_role(g, roles::HOLE_TOP_EDGE) {
                g.connect(sink, top);
            }
            g.connect(sink, opening);
        }
    }
    match end {
        End::Flat | End::Angle => {
            let (role, surface) = if end == End::Flat {
                (roles::HOLE_FLAT_BOTTOM, PLANE)
            } else {
                (roles::HOLE_CONE_TIP, CONE)
            };
            let bottom_node = node(g, NodeKind::Hole, Some(role), Some(surface));
            if let Some(b) = arc_with_role(g, roles::HOLE_BOTTOM_EDGE) {
                if let Some(a) = g.arcs.get_mut(&b) {
                    a.data.convex = false;
                }
                g.connect(bottom_node, b);
            }
        }
        End::ToNext => {
            if let Some(m) = node_with_role(g, roles::HOLE_MAIN)
                && let Some(n) = g.nodes.get_mut(&m)
            {
                n.data.concave_count = -1;
            }
        }
    }
}

/// The last matched node, in id order, with each role.
fn matched_by_role(matched: &FaceGraph) -> std::collections::HashMap<i32, FaceNode> {
    let mut out = std::collections::HashMap::new();
    for n in matched.nodes.values() {
        out.insert(n.data.role, n.data.clone());
    }
    out
}

/// Whether a matched face's edges are all convex or concave.
fn edges_all_counted(k: &dyn Kernel, n: &FaceNode) -> bool {
    let edges = n.face.map_or(0, |f| k.face_edges(f).len());
    usize::try_from(n.convex_count + n.concave_count).ok() == Some(edges)
}

impl Template {
    /// Builds the hole a hole template's match describes, or `None` when the match
    /// fails the template's own checks or the template is not a hole template.
    #[must_use]
    pub fn build_hole(self, k: &dyn Kernel, matched: &FaceGraph) -> Option<FeatureHole> {
        let (head, end) = self.hole()?;
        let by = matched_by_role(matched);
        let main = by.get(&roles::HOLE_MAIN)?;
        let (head_nodes, hole_type) = match head {
            Head::Drilled => (vec![], hole_types::SIMPLE),
            Head::CBore => (
                vec![
                    by.get(&roles::HOLE_CBORE)?.clone(),
                    by.get(&roles::HOLE_CBORE_SHOULDER)?.clone(),
                ],
                hole_types::CBORE,
            ),
            Head::CSink => (vec![by.get(&roles::HOLE_CSINK)?.clone()], hole_types::CSINK),
        };
        let end_node = match end {
            End::Flat => Some(by.get(&roles::HOLE_FLAT_BOTTOM)?.clone()),
            End::Angle => Some(by.get(&roles::HOLE_CONE_TIP)?.clone()),
            End::ToNext => None,
        };
        let face = |n: &FaceNode| n.face.unwrap_or(usize::MAX);
        let accepted = match (head, end) {
            (Head::CBore, End::Flat) => {
                let flat = end_node.as_ref()?;
                flat.concave_count == main.concave_count
                    && edges_all_counted(k, flat)
                    && flat.concave_count == 1
                    && head_nodes[1].concave_count == 1
                    && is_two_cones_co_axis(k, face(main), face(&head_nodes[0]))
            }
            (Head::CBore, End::Angle) => {
                head_nodes[1].concave_count == 1
                    && end_node.as_ref()?.concave_count == 1
                    && is_two_cones_co_axis(k, face(main), face(&head_nodes[0]))
            }
            (Head::CBore, End::ToNext) => {
                main.concave_count == 0 && head_nodes[1].concave_count < 2
            }
            (Head::CSink | Head::Drilled, End::Flat) => {
                let flat = end_node.as_ref()?;
                flat.concave_count == main.concave_count
                    && edges_all_counted(k, flat)
                    && flat.concave_count == 1
            }
            (Head::CSink | Head::Drilled, End::Angle) => end_node.as_ref()?.concave_count == 1,
            (Head::CSink, End::ToNext) => main.concave_count == 0,
            (Head::Drilled, End::ToNext) => {
                main.concave_count == 0
                    && usize::try_from(main.convex_count).ok()
                        == Some(main.face.map_or(0, |f| k.face_edges(f).len()))
            }
        };
        if !accepted {
            return None;
        }
        let mut hole = FeatureHole::new();
        hole.hole_type = hole_type;
        let mut add = |n: &FaceNode| hole.base.add_face(face(n), n.role);
        add(main);
        for n in &head_nodes {
            add(n);
        }
        if let Some(n) = &end_node {
            add(n);
        }
        hole.parameterize(k);
        Some(hole)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The (role, surface type, concave count) of each node, in id order.
    fn nodes(g: &FaceGraph) -> Vec<(i32, i32, i32)> {
        g.nodes
            .values()
            .map(|n| (n.data.role, n.data.surface_type, n.data.concave_count))
            .collect()
    }

    /// The (role, convex, roles of the nodes it touches) of each arc, in id order.
    fn arcs(g: &FaceGraph) -> Vec<(i32, bool, Vec<i32>)> {
        g.arcs
            .values()
            .map(|a| {
                let touched = a.nodes.iter().map(|n| g.nodes[n].data.role).collect();
                (a.data.role, a.data.convex, touched)
            })
            .collect()
    }

    #[test]
    fn extrude_templates_start_at_the_side_and_join_it_to_a_planar_floor() {
        let cut = Template::ExtrudeCut.graph();
        assert_eq!(nodes(&cut), vec![(4, 8, 0), (2, 0, 0)]);
        assert_eq!(arcs(&cut), vec![(0, false, vec![4, 2])]);
        assert_eq!(
            cut.nodes[&cut.first_node().unwrap()].data.kind,
            NodeKind::ExtrudeSide
        );
        let join = Template::ExtrudeJoinSideInteraction.graph();
        assert_eq!(arcs(&join), vec![(0, true, vec![4, 2])]);
        let floor = join.nodes.values().nth(1).unwrap();
        assert_eq!(floor.data.kind, NodeKind::ExtrudeJoinClueSideInteraction);
        let through = Template::ExtrudeCutThrough.graph();
        assert_eq!(nodes(&through), vec![(4, 8, 0)]);
        assert!(through.arcs.is_empty());
    }

    #[test]
    fn counterbore_flat_hole_has_its_head_on_the_top_arc_and_its_floor_on_the_bottom() {
        let g = Template::HoleCBoreFlat.graph();
        assert_eq!(
            nodes(&g),
            vec![(101, 1, 0), (104, 1, 0), (105, 0, 0), (102, 0, 0)]
        );
        assert_eq!(
            arcs(&g),
            vec![
                (107, true, vec![101, 105]),
                (108, false, vec![101, 102]),
                (0, false, vec![104, 105]),
                (0, true, vec![104]),
            ]
        );
    }

    #[test]
    fn countersink_and_drilled_holes_build_their_heads_and_ends() {
        let g = Template::HoleCSinkAngle.graph();
        assert_eq!(nodes(&g), vec![(101, 1, 0), (106, 3, 0), (103, 3, 0)]);
        assert_eq!(
            arcs(&g),
            vec![
                (107, true, vec![101, 106]),
                (108, false, vec![101, 103]),
                (0, true, vec![106]),
            ]
        );
        let through = Template::HoleDrilledToNext.graph();
        assert_eq!(nodes(&through), vec![(101, 1, -1)]);
        assert_eq!(
            arcs(&through),
            vec![(107, true, vec![101]), (108, true, vec![101])]
        );
    }

    #[test]
    fn fillet_chamfer_and_revolve_templates() {
        let chamfer = Template::Chamfer.graph();
        assert_eq!(nodes(&chamfer), vec![(401, 8, 0)]);
        assert_eq!(
            arcs(&chamfer),
            vec![(0, true, vec![401]), (0, true, vec![401])]
        );
        let fillet = Template::Fillet.graph();
        assert_eq!(fillet.nodes.len(), 1);
        assert_eq!(fillet.arcs.len(), 2);
        for t in [Template::RevolveAngle, Template::RevolveFull] {
            let g = t.graph();
            assert_eq!(nodes(&g), vec![(0, 8, 0)]);
            assert!(g.arcs.is_empty());
        }
        let names: Vec<_> = Template::ALL.iter().map(|t| t.name()).collect();
        let mut catalog = crate::recognition::all_templates();
        catalog.sort_unstable();
        let mut sorted = names.clone();
        sorted.sort_unstable();
        assert_eq!(sorted, catalog);
    }

    /// A matched node for `face` with `role` and edge counts.
    fn matched(g: &mut FaceGraph, face: usize, role: i32, concave: i32, convex: i32) {
        g.add_node(Node::new(FaceNode {
            face: Some(face),
            role,
            concave_count: concave,
            convex_count: convex,
            ..FaceNode::default()
        }));
    }

    #[test]
    fn a_flat_drilled_hole_needs_its_floor_bounded_by_one_concave_edge() {
        let mut k = crate::recognition_testkit::TableKernel::default();
        let e = k.line([0.0; 3], [1.0, 0.0, 0.0]);
        let wall = k.face(1, &[e]);
        let floor = k.face(0, &[e]);
        let mut g = FaceGraph::default();
        matched(&mut g, wall, roles::HOLE_MAIN, 1, 1);
        matched(&mut g, floor, roles::HOLE_FLAT_BOTTOM, 1, 0);
        let hole = Template::HoleDrilledFlat.build_hole(&k, &g).expect("hole");
        assert_eq!(hole.hole_type, hole_types::SIMPLE);
        assert_eq!(hole.base.faces, vec![wall, floor]);
        assert_eq!(hole.base.face_roles[&floor], roles::HOLE_FLAT_BOTTOM);
        let mut g2 = FaceGraph::default();
        matched(&mut g2, wall, roles::HOLE_MAIN, 2, 1);
        matched(&mut g2, floor, roles::HOLE_FLAT_BOTTOM, 1, 0);
        assert!(Template::HoleDrilledFlat.build_hole(&k, &g2).is_none());
        assert!(Template::HoleCSinkFlat.build_hole(&k, &g).is_none());
        assert!(Template::ExtrudeCut.build_hole(&k, &g).is_none());
    }
}
