//! The extrude finder of the recogniser (§11.3): matches the extrude templates,
//! grows each match over the side and limit faces, checks it is complete, and
//! measures it as an extrude.

use std::collections::BTreeMap;
use std::f64::consts::FRAC_PI_2;

use crate::feature_extrude::{FeatureExtrude, convert_edge_to_data, operations};
use crate::feature_revolve_finder::FeatureRevolveFinder;
use crate::found_feature::FoundFeature;
use crate::fr_feature::types;
use crate::fr_feature_manager::{FrFeatureManager, is_selective_fr};
use crate::recognition_geometry::{
    EQUAL_VECTOR, Kernel, RESABS, RESNOR, V3, biparallel, curve_type, dot, entity_area,
    is_codirectional_to, is_parallel_to, is_perpendicular_to, points_equal, scale, sub,
};
use crate::recognition_graph::{
    Elements, FaceGraph, FaceNode, Id, Node, NodeKind, clone_arc, clone_node, find_match,
    find_match_from_first_data_node, find_next_match,
};
use crate::recognition_patterns::Template;
use crate::recognition_templates::{TemplateElements, roles};

/// `isTwoFacesPlanarAndParallel`: both faces planar with parallel normals.
#[must_use]
pub fn faces_planar_and_parallel(k: &dyn Kernel, a: usize, b: usize) -> bool {
    k.is_face_planar(a)
        && k.is_face_planar(b)
        && is_parallel_to(k.face_normal(a), k.face_normal(b), 1e-12)
}

/// The distance from a point of planar face `b` to the plane of planar face `a`.
#[must_use]
pub fn plane_distance(k: &dyn Kernel, a: usize, b: usize) -> Option<f64> {
    if !k.is_face_planar(a) || !k.is_face_planar(b) {
        return None;
    }
    let pa = k.face_point(a);
    let pb = k.face_point(b);
    Some(dot(sub(pb, pa), k.face_normal(a)).abs())
}

/// The normal of planar face `a`, turned to point toward face `b`.
#[must_use]
pub fn direction_toward(k: &dyn Kernel, a: usize, b: usize) -> Option<V3> {
    if !k.is_face_planar(a) {
        return None;
    }
    let n = k.face_normal(a);
    let toward = dot(sub(k.face_point(b), k.face_point(a)), n);
    Some(if toward <= 0.0 { scale(n, -1.0) } else { n })
}

/// The taper of side face `side` against `direction`; `face` must be planar. A
/// join measures `acos(n·d) − π/2`, a cut `π/2 − acos(n·d)`.
#[must_use]
pub fn taper(k: &dyn Kernel, side: usize, face: usize, direction: V3, cut: bool) -> Option<f64> {
    if !k.is_face_planar(face) {
        return None;
    }
    let a = dot(k.face_normal(side), direction).acos();
    Some(if cut { FRAC_PI_2 - a } else { a - FRAC_PI_2 })
}

/// The first arc node `b` shares with node `a`, scanning `a`'s arcs.
#[must_use]
pub fn common_arc(g: &FaceGraph, a: Id, b: Id) -> Option<Id> {
    let (na, nb) = (g.nodes.get(&a)?, g.nodes.get(&b)?);
    na.arcs.iter().find(|x| nb.arcs.contains(x)).copied()
}

/// The extrude templates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExtrudeKind {
    /// Extrude cut.
    Cut,
    /// Extrude join.
    Join,
    /// Extrude cut through a face.
    CutThrough,
    /// Extrude cut whose floor also meets sides of other features.
    CutSideInteraction,
    /// Extrude join whose floor also meets sides of other features.
    JoinSideInteraction,
}

impl ExtrudeKind {
    const fn template(self) -> Template {
        match self {
            Self::Cut => Template::ExtrudeCut,
            Self::Join => Template::ExtrudeJoin,
            Self::CutThrough => Template::ExtrudeCutThrough,
            Self::CutSideInteraction => Template::ExtrudeCutSideInteraction,
            Self::JoinSideInteraction => Template::ExtrudeJoinSideInteraction,
        }
    }
}

/// One search with an extrude template.
#[allow(missing_debug_implementations)]
pub struct PatternExtrude {
    /// The template.
    pub kind: ExtrudeKind,
    template: FaceGraph,
    /// The last complete match, kept as the template of a repeat search.
    last: Option<FaceGraph>,
}

impl PatternExtrude {
    /// A search with a fresh template of `kind`.
    #[must_use]
    pub fn new(kind: ExtrudeKind) -> Self {
        Self {
            kind,
            template: kind.template().graph(),
            last: None,
        }
    }

    /// Finds a complete extrude match. Mode 0 walks the data nodes not yet visited,
    /// mode 1 matches the first data node, and mode 2 repeats the last complete
    /// match and marks the data it covers.
    pub fn find(&mut self, k: &dyn Kernel, data: &mut FaceGraph, mode: i32) -> Option<FaceGraph> {
        let mut elements = TemplateElements::new(k);
        if mode == 2 {
            let last = self.last.as_mut()?;
            let m = find_match(data, last, &mut elements)?;
            mark_repeat(&m, data);
            return Some(m);
        }
        let mut next = |data: &mut FaceGraph, template: &mut FaceGraph, first: bool| {
            if mode == 0 {
                find_next_match(data, template, &mut elements, first)
            } else {
                find_match_from_first_data_node(data, template, &mut elements)
            }
        };
        let mut m = next(data, &mut self.template, true);
        while let Some(mut found) = m {
            if self.extend(k, data, &mut found) && self.complete(k, &found) {
                self.last = Some(found.clone());
                return Some(found);
            }
            m = next(data, &mut self.template, false);
        }
        None
    }

    /// Grows a match: the floor's other neighbours that pass the side test become
    /// sides, then each side's neighbours become limits or are joined to the faces
    /// already in the match.
    fn extend(&self, k: &dyn Kernel, data: &mut FaceGraph, m: &mut FaceGraph) -> bool {
        match self.kind {
            ExtrudeKind::Cut | ExtrudeKind::Join => extend_base(k, data, m),
            ExtrudeKind::CutThrough => extend_cut_through(k, data, m),
            ExtrudeKind::CutSideInteraction => extend_side_interaction(k, data, m, false),
            ExtrudeKind::JoinSideInteraction => extend_side_interaction(k, data, m, true),
        }
    }

    /// Whether a grown match is complete.
    fn complete(&self, k: &dyn Kernel, m: &FaceGraph) -> bool {
        match self.kind {
            ExtrudeKind::Cut => {
                let floor = m
                    .nodes
                    .values()
                    .find(|n| n.data.role == roles::EXTRUDE_FLOOR);
                let concave = floor.map_or(0, |n| n.data.concave_count);
                concave == count_role(m, roles::EXTRUDE_SIDE)
            }
            ExtrudeKind::Join => join_complete(k, m),
            ExtrudeKind::CutThrough => cut_through_complete(k, m),
            ExtrudeKind::CutSideInteraction => cut_side_complete(k, m),
            ExtrudeKind::JoinSideInteraction => join_side_complete(k, m),
        }
    }

    /// Measures a complete match as an extrude.
    #[must_use]
    pub fn build(&self, k: &dyn Kernel, m: &FaceGraph) -> Option<FeatureExtrude> {
        match self.kind {
            ExtrudeKind::Cut => build_cut(k, m),
            ExtrudeKind::Join => build_join(k, m),
            ExtrudeKind::CutThrough => build_cut_through(k, m),
            ExtrudeKind::CutSideInteraction => build_side_interaction(k, m, false),
            ExtrudeKind::JoinSideInteraction => build_side_interaction(k, m, true),
        }
    }
}

/// Whether data node `n` passes the extrude side test.
fn passes_side(k: &dyn Kernel, data: &mut FaceGraph, n: Id) -> bool {
    let mut side_test = FaceGraph::default();
    let t = side_test.add_node(Node::new(FaceNode {
        kind: NodeKind::ExtrudeSide,
        ..Default::default()
    }));
    TemplateElements::new(k).node_test(&mut side_test, t, data, n)
}

/// The first arc of node `b` that node `a` also has, scanning `a`'s arcs and then
/// `b`'s.
fn shared_arc(g: &FaceGraph, a: Id, b: Id) -> Option<Id> {
    let (na, nb) = (g.nodes.get(&a)?, g.nodes.get(&b)?);
    na.arcs
        .iter()
        .find_map(|x| nb.arcs.iter().find(|y| *y == x))
        .copied()
}

/// Whether a face found next to side `side` across data arc `a` may become a limit
/// of a cut with side interaction: the floor and the side share an edge, the arc's
/// curve is known, and its edge has no end in common with the floor–side edge.
fn may_limit(k: &dyn Kernel, data: &FaceGraph, a: Id, floor: Id, side: Id) -> bool {
    let Some(common) = shared_arc(data, floor, side) else {
        return false;
    };
    let (Some(e), Some(c)) = (data.arcs[&a].data.edge, data.arcs[&common].data.edge) else {
        return false;
    };
    if curve_type(k, e) == 7 {
        return false;
    }
    let ends = [k.edge_start(c), k.edge_end(c)];
    [k.edge_start(e), k.edge_end(e)]
        .iter()
        .all(|p| ends.iter().all(|q| !points_equal(*p, *q, RESABS)))
}

/// Joins each side to the limit faces across its edges, adding new
/// limits as needed; false when a side touches no limit. With a `floor`, a face not
/// yet in the match becomes a limit only when [`may_limit`] allows it; a side also
/// joins the match faces whose role is in `others` across an edge not yet in it.
fn join_sides_to_limits(
    k: &dyn Kernel,
    data: &FaceGraph,
    m: &mut FaceGraph,
    floor: Option<Id>,
    others: &[i32],
) -> bool {
    for s in with_role(m, roles::EXTRUDE_SIDE) {
        let Some(ds) = data.nodes.get(&s) else {
            return false;
        };
        if ds.arcs.is_empty() {
            return false;
        }
        let mut found = false;
        for a in ds.arcs.iter().copied() {
            for n in data.arcs[&a].nodes.iter().copied() {
                let role = m.nodes.get(&n).map(|x| x.data.role);
                if role == Some(roles::EXTRUDE_LIMIT) {
                    join_arc(data, m, a, s, n);
                    found = true;
                    break;
                }
                if m.arcs.contains_key(&a) {
                    continue;
                }
                match role {
                    None => {
                        if let Some(fl) = floor
                            && !may_limit(k, data, a, fl, s)
                        {
                            continue;
                        }
                        let mut node = clone_node(&data.nodes[&n]);
                        node.data.role = roles::EXTRUDE_LIMIT;
                        m.add_node(node);
                        join_arc(data, m, a, s, n);
                        found = true;
                        break;
                    }
                    Some(r) if others.contains(&r) && n != s => {
                        join_arc(data, m, a, s, n);
                        break;
                    }
                    _ => {}
                }
            }
        }
        if !found {
            return false;
        }
    }
    true
}

/// The growth of a side-interaction match. The floor's other edges join the match;
/// across a non-convex (cut) or convex (join) edge, faces that pass the side test
/// become sides, and across the other edges every face becomes an other side. Each
/// side is then joined to its limits, and in a join each other side must touch a
/// limit too.
fn extend_side_interaction(
    k: &dyn Kernel,
    data: &mut FaceGraph,
    m: &mut FaceGraph,
    join: bool,
) -> bool {
    let mut floor = None;
    for id in with_role(m, roles::EXTRUDE_FLOOR) {
        if let Some(d) = data.nodes.get_mut(&id) {
            d.data.role = roles::EXTRUDE_FLOOR;
        }
        floor = Some(id);
    }
    let Some(floor) = floor else {
        return false;
    };
    let Some(seed) = m.arcs.keys().next().copied() else {
        return false;
    };
    let floor_arcs: Vec<Id> = data.nodes[&floor].arcs.iter().copied().collect();
    for a in floor_arcs {
        if a == seed {
            continue;
        }
        m.add_arc(clone_arc(&data.arcs[&a]));
        m.connect(floor, a);
        let tested = data.arcs[&a].data.convex == join;
        let nodes: Vec<Id> = data.arcs[&a].nodes.iter().copied().collect();
        for n in nodes {
            if n == floor {
                continue;
            }
            let role = if tested {
                if !passes_side(k, data, n) {
                    continue;
                }
                roles::EXTRUDE_SIDE
            } else {
                roles::EXTRUDE_OTHER_SIDE
            };
            let mut node = clone_node(&data.nodes[&n]);
            node.data.role = role;
            m.add_node(node);
            m.connect(n, a);
        }
    }
    let others = [roles::EXTRUDE_SIDE, roles::EXTRUDE_OTHER_SIDE];
    let check = if join { None } else { Some(floor) };
    if !join_sides_to_limits(k, data, m, check, &others) {
        return false;
    }
    if join {
        for s in with_role(m, roles::EXTRUDE_OTHER_SIDE) {
            let Some(ds) = data.nodes.get(&s) else {
                return false;
            };
            if ds.arcs.is_empty() {
                return false;
            }
            let mut found = false;
            for a in ds.arcs.iter().copied() {
                for n in data.arcs[&a].nodes.iter().copied() {
                    if m.nodes.get(&n).map(|x| x.data.role) == Some(roles::EXTRUDE_LIMIT) {
                        join_arc(data, m, a, s, n);
                        found = true;
                    }
                }
            }
            if !found {
                return false;
            }
        }
    }
    true
}

/// The growth of a cut-through match. The face across the side's cut-through edge
/// becomes the far face; faces across the far face's other edges in the loop of
/// that edge that pass the side test become sides, their edges marked as
/// cut-through edges; each side is then joined to its limits.
fn extend_cut_through(k: &dyn Kernel, data: &mut FaceGraph, m: &mut FaceGraph) -> bool {
    let mut side = None;
    for id in with_role(m, roles::EXTRUDE_SIDE) {
        if let Some(d) = data.nodes.get_mut(&id) {
            d.data.role = roles::EXTRUDE_SIDE;
        }
        side = Some(id);
    }
    let Some(side) = side else {
        return false;
    };
    let through = data.nodes[&side]
        .arcs
        .iter()
        .copied()
        .rfind(|a| data.arcs[a].data.role == roles::CUT_THROUGH_EDGE);
    let Some(through) = through else {
        return false;
    };
    let mut far = None;
    let across: Vec<Id> = data.arcs[&through].nodes.iter().copied().collect();
    for n in across {
        if n != side {
            if let Some(d) = data.nodes.get_mut(&n) {
                d.data.role = roles::EXTRUDE_FAR_SIDE;
            }
            far = Some(n);
        }
    }
    let Some(far) = far else {
        return false;
    };
    m.add_node(clone_node(&data.nodes[&far]));
    join_arc(data, m, through, far, side);
    let side_face = m.nodes[&side].data.face;
    let Some(edge) = data.arcs[&through].data.edge else {
        return false;
    };
    let mut lp = None;
    if let Some(l) = k.edge_coedge_loop(edge) {
        if Some(k.loop_face(l)) == side_face {
            if let Some(p) = k.edge_partner_loop(edge)
                && Some(k.loop_face(p)) != side_face
            {
                lp = Some(p);
            }
        } else {
            lp = Some(l);
        }
    }
    let loop_edges = lp.map(|l| k.loop_edges(l)).unwrap_or_default();
    let far_arcs: Vec<Id> = data.nodes[&far].arcs.iter().copied().collect();
    for a in far_arcs {
        let in_loop = data.arcs[&a]
            .data
            .edge
            .is_some_and(|e| loop_edges.contains(&e));
        if !in_loop || a == through {
            continue;
        }
        let nodes: Vec<Id> = data.arcs[&a].nodes.iter().copied().collect();
        for n in nodes {
            if n == far || !passes_side(k, data, n) {
                continue;
            }
            let mut arc = clone_arc(&data.arcs[&a]);
            arc.data.role = roles::CUT_THROUGH_EDGE;
            let mut node = clone_node(&data.nodes[&n]);
            node.data.role = roles::EXTRUDE_SIDE;
            m.add_node(node);
            m.add_arc(arc);
            m.connect(far, a);
            m.connect(n, a);
        }
    }
    join_sides_to_limits(k, data, m, None, &[roles::EXTRUDE_SIDE])
}

/// Whether the limits of a match lie in one plane (or
/// are one non-planar face), and no side or other side meets the first limit along a
/// tangent edge, nor a side along a circular or elliptical edge when that limit is
/// curved; a spline first limit fails.
fn limits_consistent(k: &dyn Kernel, m: &FaceGraph) -> bool {
    let mut floor = None;
    let mut side = None;
    let mut first: Option<Id> = None;
    let mut limits = 0;
    for n in m.nodes.values() {
        match n.data.role {
            2 | 6 => floor = Some(n.id),
            4 => side = Some(n.id),
            3 => {
                limits += 1;
                let Some(f) = first else {
                    first = Some(n.id);
                    continue;
                };
                let (fa, fb) = (m.nodes[&f].data.face, n.data.face);
                let (Some(fa), Some(fb)) = (fa, fb) else {
                    return false;
                };
                if k.is_face_planar(fa) {
                    if !k.is_face_planar(fb) {
                        return false;
                    }
                    let na = k.face_normal(fa);
                    if !biparallel(na, k.face_normal(fb), RESNOR)
                        || !is_perpendicular_to(
                            na,
                            sub(k.face_point(fa), k.face_point(fb)),
                            EQUAL_VECTOR,
                        )
                    {
                        return false;
                    }
                } else if fa != fb {
                    return false;
                }
            }
            _ => {}
        }
    }
    let (Some(first), Some(_), Some(_)) = (first, side, floor) else {
        return false;
    };
    if limits == 0 {
        return false;
    }
    let limit_surface = m.nodes[&first].data.surface_type;
    for n in m.nodes.values() {
        if !matches!(n.data.role, 4 | 5) {
            continue;
        }
        let Some(a) = shared_arc(m, first, n.id) else {
            continue;
        };
        let arc = &m.arcs[&a].data;
        if (!arc.concave && !arc.convex)
            || (n.data.role == 4
                && (2..6).contains(&arc.curve_type)
                && (1..6).contains(&limit_surface))
        {
            return false;
        }
    }
    limit_surface != 7
}

/// The completeness of a cut with side interaction: the limits are consistent, and
/// unless every concave floor edge has a side, the floor edges left without one are
/// at most a fifth of the floor's edges.
fn cut_side_complete(k: &dyn Kernel, m: &FaceGraph) -> bool {
    let sides = count_role(m, roles::EXTRUDE_SIDE);
    let Some(floor) = m.nodes.values().rfind(|n| n.data.role == 2) else {
        return false;
    };
    if floor.data.concave_count != sides {
        let edges = floor.data.face.map_or(0, |f| k.face_edges(f).len());
        if f64::from(floor.data.concave_count - sides) / edges as f64 > 0.2 {
            return false;
        }
    }
    limits_consistent(k, m)
}

/// The completeness of a join with side interaction: a limit not parallel to the
/// floor has no convex edge, and the limits are consistent.
fn join_side_complete(k: &dyn Kernel, m: &FaceGraph) -> bool {
    let floor = m.nodes.values().rfind(|n| n.data.role == 2);
    let limit = m.nodes.values().rfind(|n| n.data.role == 3);
    if let (Some(fl), Some(t)) = (floor, limit) {
        let (a, b) = (
            fl.data.face.unwrap_or(usize::MAX),
            t.data.face.unwrap_or(usize::MAX),
        );
        if !faces_planar_and_parallel(k, a, b) && t.arcs.iter().any(|x| m.arcs[x].data.convex) {
            return false;
        }
    }
    limits_consistent(k, m)
}

/// The completeness of a cut through a face: every side has a cut-through edge on
/// the far face, and the limits are consistent.
fn cut_through_complete(k: &dyn Kernel, m: &FaceGraph) -> bool {
    let mut through = 0;
    let mut sides = 0;
    for n in m.nodes.values() {
        if n.data.role == roles::EXTRUDE_FAR_SIDE {
            through += n
                .arcs
                .iter()
                .filter(|a| m.arcs[a].data.role == roles::CUT_THROUGH_EDGE)
                .count();
        }
        if n.data.role == roles::EXTRUDE_SIDE {
            sides += 1;
        }
    }
    through == sides && limits_consistent(k, m)
}

/// The number of match nodes with `role`.
fn count_role(m: &FaceGraph, role: i32) -> i32 {
    m.nodes.values().filter(|n| n.data.role == role).count() as i32
}

/// The ids of match nodes with `role`, in id order.
fn with_role(m: &FaceGraph, role: i32) -> Vec<Id> {
    m.nodes
        .values()
        .filter(|n| n.data.role == role)
        .map(|n| n.id)
        .collect()
}

/// Frees the data a repeat match leaves out and holds the floor and sides.
fn mark_repeat(m: &FaceGraph, data: &mut FaceGraph) {
    let set = |data: &mut FaceGraph, n: &Node<_>, flag: bool, free: bool| {
        if let Some(d) = data.nodes.get_mut(&n.id) {
            d.flag = flag;
            if free {
                d.matched = 0;
            }
        }
        for a in &n.arcs {
            if let Some(d) = data.arcs.get_mut(a) {
                d.flag = flag;
                if free {
                    d.matched = 0;
                }
            }
        }
    };
    for n in m.nodes.values() {
        if matches!(n.data.role, 0 | 3 | 5 | 6) {
            set(data, n, false, true);
        }
    }
    for n in m.nodes.values() {
        if matches!(n.data.role, 2 | 4) {
            set(data, n, true, false);
        }
    }
}

/// The base growth of a match; see [`PatternExtrude::extend`].
fn extend_base(k: &dyn Kernel, data: &mut FaceGraph, m: &mut FaceGraph) -> bool {
    let mut floor: Option<Id> = None;
    for id in with_role(m, roles::EXTRUDE_FLOOR) {
        if let Some(d) = data.nodes.get_mut(&id) {
            d.data.role = roles::EXTRUDE_FLOOR;
        }
        floor = Some(id);
    }
    let Some(floor) = floor else {
        return false;
    };
    let Some(seed_arc) = m.arcs.keys().next().copied() else {
        return false;
    };
    let mut side_test = FaceGraph::default();
    let t = side_test.add_node(Node::new(crate::recognition_graph::FaceNode {
        kind: crate::recognition_graph::NodeKind::ExtrudeSide,
        ..Default::default()
    }));
    let mut elements = TemplateElements::new(k);
    let floor_arcs: Vec<Id> = data
        .nodes
        .get(&floor)
        .map(|n| n.arcs.iter().copied().collect())
        .unwrap_or_default();
    for a in floor_arcs {
        if a == seed_arc {
            continue;
        }
        let nodes: Vec<Id> = data.arcs[&a].nodes.iter().copied().collect();
        for n in nodes {
            if n == floor || !elements.node_test(&mut side_test, t, data, n) {
                continue;
            }
            let arc = clone_arc(&data.arcs[&a]);
            let mut node = clone_node(&data.nodes[&n]);
            node.data.role = roles::EXTRUDE_SIDE;
            m.add_node(node);
            m.add_arc(arc);
            m.connect(floor, a);
            m.connect(n, a);
        }
    }
    for s in with_role(m, roles::EXTRUDE_SIDE) {
        let Some(ds) = data.nodes.get(&s) else {
            continue;
        };
        let arcs: Vec<Id> = ds.arcs.iter().copied().collect();
        for a in arcs {
            let nodes: Vec<Id> = data.arcs[&a].nodes.iter().copied().collect();
            for n in nodes {
                let mn = m.nodes.get(&n).map(|x| x.data.role);
                if matches!(mn, Some(r) if r == roles::EXTRUDE_LIMIT || r == roles::EXTRUDE_FLOOR) {
                    join_arc(data, m, a, s, n);
                    break;
                }
                let in_match = m.arcs.contains_key(&a);
                match mn {
                    None => {
                        let mut node = clone_node(&data.nodes[&n]);
                        node.data.role = roles::EXTRUDE_LIMIT;
                        m.add_node(node);
                        join_arc(data, m, a, s, n);
                        break;
                    }
                    Some(r) if !in_match && r == roles::EXTRUDE_SIDE && n != s => {
                        join_arc(data, m, a, s, n);
                        break;
                    }
                    _ => {}
                }
            }
        }
    }
    true
}

/// Adds a clone of data arc `a` to the match and joins it to `x` and `y`.
fn join_arc(data: &FaceGraph, m: &mut FaceGraph, a: Id, x: Id, y: Id) {
    m.add_arc(clone_arc(&data.arcs[&a]));
    m.connect(x, a);
    m.connect(y, a);
}

/// The join completeness test: the floor's convex edges match the sides, and a
/// limit not parallel to the floor has no convex edge.
fn join_complete(k: &dyn Kernel, m: &FaceGraph) -> bool {
    let floor = m
        .nodes
        .values()
        .find(|n| n.data.role == roles::EXTRUDE_FLOOR);
    let Some(floor) = floor else {
        return false;
    };
    if floor.data.convex_count != count_role(m, roles::EXTRUDE_SIDE) {
        return false;
    }
    let fl = floor.data.face.unwrap_or(usize::MAX);
    m.nodes.values().all(|n| {
        n.data.role != roles::EXTRUDE_LIMIT
            || faces_planar_and_parallel(k, fl, n.data.face.unwrap_or(usize::MAX))
            || !n.arcs.iter().any(|a| m.arcs[a].data.convex)
    })
}

/// The faces and arcs a build reads from a match.
struct Parts {
    floor: Id,
    floor_face: usize,
    sides: Vec<Id>,
    limits: Vec<Id>,
}

fn parts(m: &FaceGraph) -> Option<Parts> {
    let mut floor = None;
    let mut sides = Vec::new();
    let mut limits = Vec::new();
    for n in m.nodes.values() {
        match n.data.role {
            r if r == roles::EXTRUDE_LIMIT => limits.push(n.id),
            r if r == roles::EXTRUDE_FLOOR => floor = Some(n.id),
            r if r == roles::EXTRUDE_SIDE => sides.push(n.id),
            _ => {}
        }
    }
    let floor = floor?;
    Some(Parts {
        floor,
        floor_face: m.nodes[&floor].data.face?,
        sides,
        limits,
    })
}

fn face_of(m: &FaceGraph, n: Id) -> Option<usize> {
    m.nodes.get(&n)?.data.face
}

/// Adds the profile data of every arc of match node `n`; false when an edge does
/// not convert.
fn add_profile(k: &dyn Kernel, m: &FaceGraph, n: Id, f: &mut FeatureExtrude) -> bool {
    for a in &m.nodes[&n].arcs {
        let Some(edge) = m.arcs[a].data.edge else {
            return false;
        };
        let Some(d) = convert_edge_to_data(k, edge) else {
            return false;
        };
        f.profile.push(d);
    }
    true
}

/// Measures an extrude cut.
fn build_cut(k: &dyn Kernel, m: &FaceGraph) -> Option<FeatureExtrude> {
    let p = parts(m)?;
    let (&s1, &t1) = (p.sides.first()?, p.limits.first()?);
    let fl = p.floor_face;
    let side_face = face_of(m, s1)?;
    let limit_face = face_of(m, t1)?;
    let mut f = FeatureExtrude::new();
    f.to_next = !faces_planar_and_parallel(k, fl, limit_face);
    if f.to_next
        && let Some(a) = common_arc(m, s1, t1)
        && m.arcs[&a].data.concave
    {
        return None;
    }
    for s in &p.sides {
        let n = &m.nodes[s].data;
        f.base.add_face(n.face?, n.role);
    }
    f.base.add_face(fl, m.nodes[&p.floor].data.role);
    if p.limits.len() == 1 && k.face_loops(limit_face).len() == 1 {
        f.base.add_face(limit_face, m.nodes[&t1].data.role);
    }
    if f.to_next {
        f.profile_face = Some(fl);
        f.set_to_next_face(Some(limit_face));
        if !add_profile(k, m, p.floor, &mut f) {
            return None;
        }
    } else {
        f.profile_face = Some(limit_face);
        for t in &p.limits {
            if !add_profile(k, m, *t, &mut f) {
                return None;
            }
        }
    }
    f.calculate_profile_center(k);
    if !f.to_next
        && let Some(d) = plane_distance(k, limit_face, fl)
    {
        f.distance = d;
    }
    let (a, b) = if f.to_next {
        (fl, side_face)
    } else {
        (limit_face, fl)
    };
    let dir = direction_toward(k, a, b).unwrap_or([0.0; 3]);
    f.direction = dir;
    f.operation = operations::CUT;
    let other = if f.to_next { fl } else { limit_face };
    if let Some(t) = taper(k, side_face, other, dir, true) {
        f.taper_angle = t;
    }
    Some(f)
}

/// Measures an extrude join. Without a limit face, the faces next to the match
/// across edges used once by its faces give the limit, and those edges join the
/// profile.
fn build_join(k: &dyn Kernel, m: &FaceGraph) -> Option<FeatureExtrude> {
    let p = parts(m)?;
    let fl = p.floor_face;
    let side_face = face_of(m, *p.sides.first()?)?;
    let mut f = FeatureExtrude::new();
    let mut limit_face = match p.limits.first() {
        Some(t) => face_of(m, *t),
        None => None,
    };
    let no_limit = p.limits.is_empty();
    let mut boundary: Vec<usize> = Vec::new();
    if no_limit {
        let faces: Vec<usize> = m.nodes.values().filter_map(|n| n.data.face).collect();
        let mut uses: BTreeMap<usize, i32> = BTreeMap::new();
        for face in &faces {
            for e in k.face_edges(*face) {
                *uses.entry(e).or_insert(0) += 1;
            }
        }
        for (e, n) in uses {
            if n != 1 {
                continue;
            }
            let ef = k.edge_faces(e);
            if ef.len() < 2 {
                continue;
            }
            for g in [ef[0], ef[1]] {
                if !faces.contains(&g) && k.is_face_planar(g) {
                    boundary.push(e);
                    limit_face = Some(g);
                    break;
                }
            }
        }
    }
    f.to_next = match limit_face {
        None => true,
        Some(t) => !faces_planar_and_parallel(k, fl, t),
    };
    if f.to_next
        && let Some(t) = p.limits.first()
        && m.nodes[t].arcs.iter().any(|a| m.arcs[a].data.convex)
    {
        return None;
    }
    for s in &p.sides {
        let n = &m.nodes[s].data;
        f.base.add_face(n.face?, n.role);
    }
    f.base.add_face(fl, m.nodes[&p.floor].data.role);
    if !f.to_next {
        for t in &p.limits {
            let n = &m.nodes[t];
            if n.arcs.iter().any(|a| m.arcs[a].data.convex) {
                f.base.add_face(n.data.face?, n.data.role);
            }
        }
    }
    if f.to_next {
        f.profile_face = Some(fl);
        f.set_to_next_face(limit_face);
        if !add_profile(k, m, p.floor, &mut f) {
            return None;
        }
    } else {
        f.profile_face = limit_face;
        for t in &p.limits {
            if !add_profile(k, m, *t, &mut f) {
                return None;
            }
        }
        if no_limit {
            for e in &boundary {
                f.profile.push(convert_edge_to_data(k, *e)?);
            }
        }
    }
    f.calculate_profile_center(k);
    let limit = limit_face.unwrap_or(usize::MAX);
    if !f.to_next
        && let Some(d) = plane_distance(k, limit, fl)
    {
        f.distance = d;
    }
    let dir = if f.to_next {
        direction_toward(k, fl, side_face)
    } else {
        direction_toward(k, limit, fl)
    }
    .unwrap_or([0.0; 3]);
    f.direction = dir;
    f.operation = operations::JOIN;
    let other = if f.to_next { fl } else { limit };
    if let Some(t) = taper(k, side_face, other, dir, false) {
        f.taper_angle = t;
    }
    Some(f)
}

/// The floor (or far face), first side and only limit of a side-interaction or
/// cut-through match: the nodes with role `base`, 4 and 3; none unless the match
/// has exactly one limit.
fn base_side_limit(m: &FaceGraph, base: i32) -> Option<(Id, Vec<Id>, Id)> {
    let mut b = None;
    let mut sides = Vec::new();
    let mut limits = Vec::new();
    for n in m.nodes.values() {
        match n.data.role {
            3 => limits.push(n.id),
            4 => sides.push(n.id),
            r if r == base => b = Some(n.id),
            _ => {}
        }
    }
    if limits.len() != 1 {
        return None;
    }
    Some((b?, sides, limits[0]))
}

/// Measures an extrude with side interaction. The floor is the profile face and its
/// edges the profile. When the floor's first edge is at a right angle and the limit
/// is parallel to the floor, the direction runs from the limit toward the floor and
/// the taper is measured against the limit; otherwise from the floor toward the
/// first side, against the floor.
fn build_side_interaction(k: &dyn Kernel, m: &FaceGraph, join: bool) -> Option<FeatureExtrude> {
    let (floor, sides, t) = base_side_limit(m, roles::EXTRUDE_FLOOR)?;
    let s1 = *sides.first()?;
    let fl = face_of(m, floor)?;
    let side_face = face_of(m, s1)?;
    let limit_face = face_of(m, t)?;
    let mut f = FeatureExtrude::new();
    f.to_next = !faces_planar_and_parallel(k, fl, limit_face);
    if f.to_next {
        let refused = if join {
            m.nodes[&t].arcs.iter().any(|a| m.arcs[a].data.convex)
        } else {
            shared_arc(m, s1, t).is_some_and(|a| m.arcs[&a].data.concave)
        };
        if refused {
            return None;
        }
    }
    for s in &sides {
        let n = &m.nodes[s].data;
        f.base.add_face(n.face?, n.role);
    }
    f.base.add_face(fl, m.nodes[&floor].data.role);
    let same_count = k.face_edges(fl).len() == k.face_edges(limit_face).len();
    let add_limit = if join {
        same_count && !f.to_next && (entity_area(k, fl) - entity_area(k, limit_face)).abs() < 1e-6
    } else {
        same_count
            && m.nodes[&floor].data.convex_count == m.nodes[&t].data.convex_count
            && faces_planar_and_parallel(k, fl, limit_face)
            && !is_codirectional_to(k.face_normal(fl), k.face_normal(limit_face), 1e-6)
    };
    if add_limit {
        f.base.add_face(limit_face, m.nodes[&t].data.role);
    }
    let first_angle = m.nodes[&floor]
        .arcs
        .iter()
        .next()
        .map_or(0.0, |a| m.arcs[a].data.angle);
    let reverse = (first_angle.abs() - FRAC_PI_2).abs() <= 1e-6 && !f.to_next;
    f.profile_face = Some(fl);
    if f.to_next {
        f.set_to_next_face(Some(limit_face));
    }
    if !add_profile(k, m, floor, &mut f) {
        return None;
    }
    f.calculate_profile_center(k);
    if !f.to_next
        && let Some(d) = plane_distance(k, limit_face, fl)
    {
        f.distance = d;
    }
    let (a, b) = if reverse {
        (limit_face, fl)
    } else {
        (fl, side_face)
    };
    let dir = direction_toward(k, a, b).unwrap_or([0.0; 3]);
    f.direction = dir;
    f.operation = if join {
        operations::JOIN
    } else {
        operations::CUT
    };
    let against = if reverse { limit_face } else { fl };
    if let Some(v) = taper(k, side_face, against, dir, !join) {
        f.taper_angle = v;
    }
    Some(f)
}

/// Measures an extrude cut through a face. The far face is the profile face, its
/// cut-through edges the profile, and the direction runs from it toward the limit;
/// only the sides are kept as the feature's faces.
fn build_cut_through(k: &dyn Kernel, m: &FaceGraph) -> Option<FeatureExtrude> {
    let (far, sides, t) = base_side_limit(m, roles::EXTRUDE_FAR_SIDE)?;
    let s1 = *sides.first()?;
    let far_face = face_of(m, far)?;
    let side_face = face_of(m, s1)?;
    let limit_face = face_of(m, t)?;
    let mut f = FeatureExtrude::new();
    f.to_next = !faces_planar_and_parallel(k, far_face, limit_face);
    if f.to_next && shared_arc(m, s1, t).is_some_and(|a| m.arcs[&a].data.concave) {
        return None;
    }
    for s in &sides {
        let n = &m.nodes[s].data;
        f.base.add_face(n.face?, n.role);
    }
    f.profile_face = Some(far_face);
    if f.to_next {
        f.set_to_next_face(Some(limit_face));
    }
    for a in &m.nodes[&far].arcs {
        let arc = &m.arcs[a].data;
        if arc.role == roles::CUT_THROUGH_EDGE {
            f.profile.push(convert_edge_to_data(k, arc.edge?)?);
        }
    }
    f.calculate_profile_center(k);
    let dir = direction_toward(k, far_face, limit_face).unwrap_or([0.0; 3]);
    f.direction = dir;
    f.operation = operations::CUT;
    if let Some(v) = taper(k, side_face, far_face, dir, true) {
        f.taper_angle = v;
    }
    Some(f)
}

/// The extrude finder.
#[derive(Clone, Copy, Debug, Default)]
pub struct FeatureExtrudeFinder;

impl FeatureExtrudeFinder {
    /// The templates a mode-0 run tries, in order.
    const RUN: [ExtrudeKind; 5] = [
        ExtrudeKind::Cut,
        ExtrudeKind::Join,
        ExtrudeKind::CutThrough,
        ExtrudeKind::JoinSideInteraction,
        ExtrudeKind::CutSideInteraction,
    ];

    /// The templates a mode-1 run tries, in order.
    const RUN_FIRST_NODE: [ExtrudeKind; 5] = [
        ExtrudeKind::Cut,
        ExtrudeKind::CutThrough,
        ExtrudeKind::Join,
        ExtrudeKind::JoinSideInteraction,
        ExtrudeKind::CutSideInteraction,
    ];

    /// Adds the faces an extrude search starts from: `face` itself, then every face
    /// two face–edge–face steps from it that recognition may remove, each once, in
    /// the order reached.
    pub fn seed(k: &dyn Kernel, m: &FrFeatureManager, face: usize, out: &mut Vec<usize>) {
        if !out.contains(&face) {
            out.push(face);
        }
        for e in k.face_edges(face) {
            for f in k.edge_faces(e) {
                for e2 in k.face_edges(f) {
                    for g in k.edge_faces(e2) {
                        if !m.is_in_non_removed_faces(g) && !out.contains(&g) {
                            out.push(g);
                        }
                    }
                }
            }
        }
    }

    /// Tries each template of `order` once in `mode`; the first match that measures
    /// as an extrude is added. The side-interaction templates search a copy of the
    /// data.
    fn run(
        k: &dyn Kernel,
        data: &mut FaceGraph,
        mode: i32,
        order: &[ExtrudeKind],
        out: &mut Vec<FoundFeature>,
    ) -> bool {
        for kind in order {
            let mut search = PatternExtrude::new(*kind);
            let mut copy;
            let graph = if matches!(
                kind,
                ExtrudeKind::CutSideInteraction | ExtrudeKind::JoinSideInteraction
            ) {
                copy = data.clone();
                &mut copy
            } else {
                &mut *data
            };
            if let Some(m) = search.find(k, graph, mode)
                && let Some(f) = search.build(k, &m)
            {
                out.push(FoundFeature::Extrude(f));
                return true;
            }
        }
        false
    }

    /// Finds one extrude in `data`. Mode 0 walks the data; mode 1 first matches the
    /// first data node with each template, then runs as mode 0 and returns that
    /// result. Other modes find nothing. After a mode-0 find outside a selective
    /// run with revolves targeted, the first listed feature gives way to the
    /// revolve its faces belong to, which is added last.
    pub fn find(
        k: &dyn Kernel,
        m: &FrFeatureManager,
        data: &mut FaceGraph,
        mode: i32,
        out: &mut Vec<FoundFeature>,
    ) -> bool {
        match mode {
            0 => {}
            1 => {
                Self::run(k, data, 1, &Self::RUN_FIRST_NODE, out);
            }
            _ => return false,
        }
        let found = Self::run(k, data, 0, &Self::RUN, out);
        if found
            && mode == 0
            && !is_selective_fr()
            && m.is_in_target_features_map(types::REVOLVE)
            && let Some(first) = out.first()
        {
            let faces = first.base().faces.clone();
            if let Some(revolve) = FeatureRevolveFinder::new().substitute(k, m, &faces) {
                out.remove(0);
                out.push(FoundFeature::Revolve(revolve));
            }
        }
        found
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::recognition_loader::load;
    use crate::recognition_testkit::TableKernel;

    /// A square pocket 2 wide and 1 deep cut down from z = 0 into a top face: the
    /// faces are the top, the floor, then the walls at y = −1, x = 1, y = 1, x = −1.
    pub(crate) fn pocket() -> (TableKernel, Vec<usize>) {
        let mut k = TableKernel::default();
        let corner = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]];
        let ring = |k: &mut TableKernel, z: f64, s: f64, convex: bool| -> Vec<usize> {
            (0..4)
                .map(|i| {
                    let (a, b) = (corner[i], corner[(i + 1) % 4]);
                    let e = k.line([a[0] * s, a[1] * s, z], [b[0] * s, b[1] * s, z]);
                    k.edges[e].convex = convex;
                    k.edges[e].concave = !convex && s == 1.0;
                    e
                })
                .collect()
        };
        let outer = ring(&mut k, 0.0, 4.0, true);
        let rim = ring(&mut k, 0.0, 1.0, true);
        let foot = ring(&mut k, -1.0, 1.0, false);
        let posts: Vec<usize> = (0..4)
            .map(|i| {
                let c = corner[i];
                let e = k.line([c[0], c[1], 0.0], [c[0], c[1], -1.0]);
                k.edges[e].concave = true;
                e
            })
            .collect();
        let top = k.face(0, &outer);
        let inner = k.add_loop(top, false, &rim);
        k.faces[top].loops.push(inner);
        k.faces[top].normal = [0.0, 0.0, 1.0];
        k.faces[top].point = [3.0, 3.0, 0.0];
        let floor = k.face(0, &foot);
        k.faces[floor].normal = [0.0, 0.0, 1.0];
        k.faces[floor].point = [0.0, 0.0, -1.0];
        let normals = [
            [0.0, 1.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, -1.0, 0.0],
            [1.0, 0.0, 0.0],
        ];
        let mut faces = vec![top, floor];
        for i in 0..4 {
            let w = k.face(0, &[rim[i], posts[(i + 1) % 4], foot[i], posts[i]]);
            k.faces[w].normal = normals[i];
            k.faces[w].point = [corner[i][0], corner[i][1], -0.5];
            faces.push(w);
        }
        (k, faces)
    }

    #[test]
    fn a_pocket_is_found_as_a_blind_cut_down_to_its_floor() {
        let (k, faces) = pocket();
        let mut data = load(&k, &faces).expect("graph");
        let mut out = Vec::new();
        let m = FrFeatureManager::default();
        assert!(FeatureExtrudeFinder::find(&k, &m, &mut data, 0, &mut out));
        let FoundFeature::Extrude(f) = &out[0] else {
            panic!("an extrude");
        };
        assert_eq!(f.operation, operations::CUT);
        assert!(!f.to_next);
        assert_eq!(f.profile_face, Some(faces[0]));
        assert_eq!(f.profile.len(), 4);
        assert_eq!(f.distance, 1.0);
        assert_eq!(f.direction, [0.0, 0.0, -1.0]);
        assert_eq!(f.taper_angle, 0.0);
        assert_eq!(f.base.profile_center, [0.0, 0.0, 0.0]);
        let mut kept = f.base.faces.clone();
        kept.sort_unstable();
        assert_eq!(kept, vec![1, 2, 3, 4, 5]);
        assert_eq!(f.base.face_roles[&faces[1]], roles::EXTRUDE_FLOOR);
    }

    #[test]
    fn the_seed_reaches_faces_two_edges_away_but_not_protected_ones() {
        let (k, faces) = pocket();
        let mut m = FrFeatureManager::default();
        m.add_non_removed_face(faces[4]);
        let mut seed = Vec::new();
        FeatureExtrudeFinder::seed(&k, &m, faces[1], &mut seed);
        assert_eq!(seed[0], faces[1]);
        assert!(seed.contains(&faces[0]));
        assert!(!seed.contains(&faces[4]));
        assert_eq!(seed.len(), 5);
    }
}
