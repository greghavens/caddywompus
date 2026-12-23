//! The hole finder of the recogniser (§11.3): picks the faces of one candidate hole,
//! then tries the hole templates on their graph.

use crate::feature_fillet::is_valid_face as is_valid_fillet_face;
use crate::feature_hole::FeatureHole;
use crate::feature_revolve_finder::FeatureRevolveFinder;
use crate::found_feature::FoundFeature;
use crate::fr_feature::types;
use crate::fr_feature_manager::{FrFeatureManager, is_selective_fr};
use crate::recognition_geometry::{
    Kernel, RESABS, RESNOR, V3, biparallel, circular_edge_definition, cone_base_point_and_axis,
    curve_type, is_exterior_face, points_equal, sub, surface_type,
};
use crate::recognition_graph::{FaceGraph, find_match};
use crate::recognition_patterns::Template;
use crate::recognition_templates::{TemplateElements, roles};

/// The hole templates in the order the finder tries them.
pub const HOLE_TEMPLATE_ORDER: [Template; 9] = [
    Template::HoleCBoreAngle,
    Template::HoleCBoreFlat,
    Template::HoleCBoreToNext,
    Template::HoleCSinkAngle,
    Template::HoleCSinkFlat,
    Template::HoleCSinkToNext,
    Template::HoleDrilledAngle,
    Template::HoleDrilledFlat,
    Template::HoleDrilledToNext,
];

/// The number of internal loops of a face.
fn internal_loop_count(k: &dyn Kernel, face: usize) -> usize {
    k.face_loops(face)
        .into_iter()
        .filter(|l| !k.loop_is_external(*l))
        .count()
}

/// The other face across a two-sided edge.
fn across(k: &dyn Kernel, edge: usize, face: usize) -> Option<usize> {
    let faces = k.edge_faces(edge);
    (faces.len() == 2).then(|| if faces[0] == face { faces[1] } else { faces[0] })
}

/// Whether a point and direction lie on the axis through `point` along `axis`: the
/// same point with a parallel direction, or an offset parallel to the axis.
fn on_axis(p: V3, d: V3, point: V3, axis: V3) -> bool {
    if points_equal(p, point, RESABS) {
        biparallel(d, axis, RESNOR)
    } else {
        biparallel(sub(p, point), axis, RESNOR)
    }
}

/// The hole finder's state.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct FeatureHoleFinder {
    /// Faces visited while growing the current candidate.
    pub visited: Vec<usize>,
    /// Faces of candidates no template matched; they are not tried again.
    pub rejected: Vec<usize>,
    /// The axis point of the current candidate.
    pub axis_point: V3,
    /// The axis of the current candidate.
    pub axis: V3,
}

impl FeatureHoleFinder {
    /// Whether the single-loop face is a hole wall: an outer loop of two edges, or
    /// outer loops with two straight edges and fewer than three circular ones.
    fn is_wall_with_one_loop(k: &dyn Kernel, face: usize) -> bool {
        let mut lines = 0;
        let mut circles = 0;
        for l in k.face_loops(face) {
            if !k.loop_is_external(l) {
                continue;
            }
            let edges = k.loop_edges(l);
            if edges.len() == 2 {
                return true;
            }
            for e in edges {
                if k.is_edge_linear(e) {
                    lines += 1;
                }
                if k.is_edge_circular(e) {
                    circles += 1;
                }
            }
        }
        lines == 2 && circles < 3
    }

    /// Whether `face` belongs to the current candidate: a free inner cylinder or cone
    /// on its axis, or a plane with at most one inner loop whose outer loop has a
    /// circle centred on it.
    fn is_on_candidate_axis(&self, k: &dyn Kernel, m: &FrFeatureManager, face: usize) -> bool {
        if m.is_in_non_removed_faces(face) {
            return false;
        }
        match surface_type(k, face) {
            1 | 3 => {
                if is_exterior_face(k, face) || is_valid_fillet_face(k, face) {
                    return false;
                }
                cone_base_point_and_axis(k, face)
                    .is_some_and(|(p, d)| on_axis(p, d, self.axis_point, self.axis))
            }
            0 if internal_loop_count(k, face) < 2 => k
                .face_loops(face)
                .into_iter()
                .filter(|l| k.loop_is_external(*l))
                .flat_map(|l| k.loop_edges(l))
                .filter_map(|e| circular_edge_definition(k, e))
                .any(|(c, n, _)| on_axis(c, n, self.axis_point, self.axis)),
            _ => false,
        }
    }

    /// Adds `face` and the faces it reaches across known edges to `set` while they
    /// lie on the candidate's axis.
    fn grow_face(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        face: usize,
        set: &mut Vec<usize>,
    ) {
        if self.visited.contains(&face) || self.rejected.contains(&face) {
            return;
        }
        self.visited.push(face);
        if !self.is_on_candidate_axis(k, m, face) {
            return;
        }
        set.push(face);
        for e in k.face_edges(face) {
            if curve_type(k, e) == 7 {
                continue;
            }
            if let Some(other) = across(k, e, face) {
                self.grow_face(k, m, other, set);
            }
        }
    }

    /// Starts a candidate at `seed`: takes the axis of an inner cylinder or cone, or
    /// of a circle on a plane whose outer loops each have a concave edge, and grows
    /// the candidate from it. Whether `set` ends up non-empty.
    pub fn grow(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        seed: usize,
        set: &mut Vec<usize>,
    ) -> bool {
        match surface_type(k, seed) {
            1 | 3 => {
                if is_exterior_face(k, seed) {
                    return false;
                }
                let Some((p, d)) = cone_base_point_and_axis(k, seed) else {
                    return false;
                };
                self.axis_point = p;
                self.axis = d;
            }
            0 => {
                if internal_loop_count(k, seed) > 1 {
                    return false;
                }
                for l in k.face_loops(seed) {
                    if !k.loop_is_external(l) {
                        continue;
                    }
                    let mut none_concave = true;
                    for e in k.loop_edges(l) {
                        none_concave = !k.is_edge_concave(e) && none_concave;
                        if let Some((c, n, _)) = circular_edge_definition(k, e) {
                            self.axis_point = c;
                            self.axis = n;
                        }
                    }
                    if none_concave {
                        return false;
                    }
                }
            }
            _ => return false,
        }
        self.visited.push(seed);
        set.push(seed);
        for e in k.face_edges(seed) {
            if curve_type(k, e) == 7 {
                continue;
            }
            if let Some(other) = across(k, e, seed) {
                self.grow_face(k, m, other, set);
            }
        }
        !set.is_empty()
    }

    /// Picks the faces of the next candidate hole among `faces` into `set`; `set`
    /// stays empty when there is none.
    pub fn next_candidate(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        faces: &[usize],
        set: &mut Vec<usize>,
    ) {
        let mut faces_left = Vec::new();
        m.remove_non_removed_faces(faces, &mut faces_left);
        self.visited.clear();
        let mut seen: Vec<usize> = Vec::new();
        for &f in &faces_left {
            if self.visited.contains(&f) || self.rejected.contains(&f) {
                seen.push(f);
                continue;
            }
            if !k.is_face_cylindrical(f) || is_exterior_face(k, f) || seen.contains(&f) {
                continue;
            }
            if is_valid_fillet_face(k, f) {
                seen.push(f);
                continue;
            }
            if internal_loop_count(k, f) != 0 {
                continue;
            }
            seen.push(f);
            let loops = k.face_loops(f).len();
            if loops == 1 && !Self::is_wall_with_one_loop(k, f) {
                seen.push(f);
                continue;
            }
            if loops != 2 || k.face_edges(f).len() < 3 {
                set.push(f);
                self.grow(k, m, f, set);
                return;
            }
            seen.push(f);
        }
        for &f in &faces_left {
            if seen.contains(&f) {
                continue;
            }
            match surface_type(k, f) {
                0 => {
                    if k.face_edges(f).iter().any(|e| k.is_edge_circular(*e)) {
                        let before = set.len();
                        self.grow(k, m, f, set);
                        if before + 1 < set.len() {
                            return;
                        }
                    }
                }
                1 | 3 if !is_exterior_face(k, f) => {
                    set.push(f);
                    self.grow(k, m, f, set);
                    return;
                }
                _ => {}
            }
        }
    }

    /// Marks every data node coaxial with the matched main cylinder as used.
    fn mark_coaxial_used(k: &dyn Kernel, data: &mut FaceGraph, matched: &FaceGraph) {
        let Some(main) = matched
            .nodes
            .values()
            .find(|n| n.data.role == roles::HOLE_MAIN)
            .and_then(|n| n.data.face)
        else {
            return;
        };
        let Some((point, axis)) = cone_base_point_and_axis(k, main) else {
            return;
        };
        for n in data.nodes.values_mut() {
            let Some((p, d)) = n.data.face.and_then(|f| cone_base_point_and_axis(k, f)) else {
                return;
            };
            let along = if points_equal(point, p, RESABS) {
                d
            } else {
                sub(p, point)
            };
            if biparallel(axis, along, RESNOR) && !n.flag {
                n.matched = -1;
                n.flag = true;
            }
        }
    }

    /// Tries the hole templates in order on `data`; the first match that builds a hole
    /// wins. A counterbore or countersink match that fails its checks frees the data
    /// it used before the next template is tried.
    pub fn find_hole(k: &dyn Kernel, data: &mut FaceGraph) -> Option<FeatureHole> {
        let mut elements = TemplateElements::new(k);
        for t in HOLE_TEMPLATE_ORDER {
            let mut template = t.graph();
            let Some(matched) = find_match(data, &mut template, &mut elements) else {
                continue;
            };
            if let Some(hole) = t.build_hole(k, &matched) {
                Self::mark_coaxial_used(k, data, &matched);
                return Some(hole);
            }
            let drilled = matches!(
                t,
                Template::HoleDrilledAngle
                    | Template::HoleDrilledFlat
                    | Template::HoleDrilledToNext
            );
            if !drilled {
                for id in matched.nodes.keys() {
                    if let Some(n) = data.nodes.get_mut(id) {
                        n.flag = false;
                        n.matched = 0;
                    }
                }
                for id in matched.arcs.keys() {
                    if let Some(a) = data.arcs.get_mut(id) {
                        a.flag = false;
                        a.matched = 0;
                    }
                }
            }
        }
        None
    }

    /// The mode-1 search: tries the hole templates in order on `data`, each but the
    /// first on freshly freed data, and adds the first hole a match builds. The
    /// data is freed after each template that does not give a hole.
    pub fn find_first(k: &dyn Kernel, data: &mut FaceGraph, out: &mut Vec<FoundFeature>) -> bool {
        let mut elements = TemplateElements::new(k);
        for t in HOLE_TEMPLATE_ORDER {
            if t != Template::HoleCBoreAngle {
                data.reset();
            }
            let mut template = t.graph();
            if let Some(matched) = find_match(data, &mut template, &mut elements)
                && let Some(hole) = t.build_hole(k, &matched)
            {
                out.push(FoundFeature::Hole(hole));
                return true;
            }
            data.reset();
        }
        false
    }

    /// Searches `data` in `mode`: 0 is [`Self::find`], which always reports more
    /// to find; 1 is [`Self::find_first`]; any other mode finds nothing.
    pub fn find_mode(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        data: &mut FaceGraph,
        mode: i32,
        out: &mut Vec<FoundFeature>,
    ) -> bool {
        match mode {
            0 => {
                self.find(k, m, data, out);
                true
            }
            1 => Self::find_first(k, data, out),
            _ => false,
        }
    }

    /// Finds a hole in `data`, adding it to `out`; when there is none, the graph's
    /// faces are not tried again. Outside a selective run, a hole that is not in a
    /// closed region gives way to the revolve its faces belong to when revolves
    /// are targeted.
    pub fn find(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        data: &mut FaceGraph,
        out: &mut Vec<FoundFeature>,
    ) {
        match Self::find_hole(k, data) {
            Some(hole) => {
                if !is_selective_fr()
                    && !hole.is_in_closed_region(k)
                    && m.is_in_target_features_map(types::REVOLVE)
                    && let Some(revolve) =
                        FeatureRevolveFinder::new().substitute(k, m, &hole.base.faces)
                {
                    out.push(FoundFeature::Revolve(revolve));
                    return;
                }
                out.push(FoundFeature::Hole(hole));
            }
            None => {
                for n in data.nodes.values() {
                    if let Some(f) = n.data.face {
                        self.rejected.push(f);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_geometry::{ConeInfo, EllipseParameters};
    use crate::recognition_loader::load;
    use crate::recognition_testkit::{TEdge, TableKernel};

    /// A circle of `radius` at height `z` on the z axis.
    fn circle(k: &mut TableKernel, z: f64, convex: bool) -> usize {
        k.edge(TEdge {
            curve: 1,
            closed: true,
            convex,
            concave: !convex,
            ellipse: EllipseParameters {
                centre: [0.0, 0.0, z],
                normal: [0.0, 0.0, 1.0],
                major_axis: [0.5, 0.0, 0.0],
                ratio: 1.0,
                ..EllipseParameters::default()
            },
            ..TEdge::default()
        })
    }

    /// A blind drilled hole of radius 0.5 and depth 2 down from z = 0 in a top face.
    fn blind_hole() -> (TableKernel, usize, usize, usize) {
        let mut k = TableKernel::default();
        let sides: Vec<usize> = [
            ([-2.0, -2.0, 0.0], [2.0, -2.0, 0.0]),
            ([2.0, -2.0, 0.0], [2.0, 2.0, 0.0]),
            ([2.0, 2.0, 0.0], [-2.0, 2.0, 0.0]),
            ([-2.0, 2.0, 0.0], [-2.0, -2.0, 0.0]),
        ]
        .iter()
        .map(|(a, b)| k.line(*a, *b))
        .collect();
        let rim = circle(&mut k, 0.0, true);
        let foot = circle(&mut k, -2.0, false);
        let top = k.face(0, &sides);
        let inner = k.add_loop(top, false, &[rim]);
        k.faces[top].loops.push(inner);
        let wall = k.face(1, &[rim, foot]);
        k.faces[wall].cone = Some(ConeInfo {
            base: [0.0, 0.0, -2.0],
            axis: [0.0, 0.0, 1.0],
            major_axis: [0.5, 0.0, 0.0],
            cosine: 1.0,
            ratio: 1.0,
            ..ConeInfo::default()
        });
        k.faces[wall].point = [0.5, 0.0, -1.0];
        k.faces[wall].normal = [-1.0, 0.0, 0.0];
        let floor = k.face(0, &[foot]);
        (k, top, wall, floor)
    }

    #[test]
    fn a_blind_hole_is_found_from_its_wall_and_floor() {
        let (k, top, wall, floor) = blind_hole();
        let m = FrFeatureManager::default();
        let mut finder = FeatureHoleFinder::default();
        let mut set = Vec::new();
        finder.next_candidate(&k, &m, &[top, wall, floor], &mut set);
        assert_eq!(set, vec![wall, wall, floor]);
        let mut data = load(&k, &set).expect("graph");
        let mut found = Vec::new();
        finder.find(&k, &m, &mut data, &mut found);
        assert_eq!(found.len(), 1);
        let FoundFeature::Hole(hole) = &found[0] else {
            panic!("a hole");
        };
        assert_eq!(hole.base.faces, vec![wall, floor]);
        assert_eq!(hole.base.face_roles[&floor], roles::HOLE_FLAT_BOTTOM);
        assert_eq!(hole.diameter, 1.0);
    }

    #[test]
    fn faces_of_an_unmatched_candidate_are_not_tried_again() {
        let (k, top, wall, floor) = blind_hole();
        let mut finder = FeatureHoleFinder::default();
        let mut data = load(&k, &[top]).expect("graph");
        let mut found = Vec::new();
        finder.find(&k, &FrFeatureManager::default(), &mut data, &mut found);
        assert!(found.is_empty());
        assert_eq!(finder.rejected, vec![top]);
        let mut set = Vec::new();
        finder.next_candidate(
            &k,
            &FrFeatureManager::default(),
            &[top, wall, floor],
            &mut set,
        );
        assert_eq!(set, vec![wall, wall, floor]);
    }

    #[test]
    fn mode_one_finds_the_hole_on_already_marked_data_and_other_modes_find_nothing() {
        let (k, _top, wall, floor) = blind_hole();
        let m = FrFeatureManager::default();
        let mut finder = FeatureHoleFinder::default();
        let mut data = load(&k, &[wall, floor]).expect("graph");
        for n in data.nodes.values_mut() {
            n.flag = true;
        }
        let mut found = Vec::new();
        assert!(finder.find_mode(&k, &m, &mut data, 1, &mut found));
        let FoundFeature::Hole(hole) = &found[0] else {
            panic!("a hole");
        };
        assert_eq!(hole.base.faces, vec![wall, floor]);
        assert!(!finder.find_mode(&k, &m, &mut data, 2, &mut found));
        assert_eq!(found.len(), 1);
    }
}
