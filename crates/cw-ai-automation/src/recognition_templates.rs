//! The template element tests of the recogniser (§11.3).
//!
//! A template node or arc runs the test of its kind against a data node or arc. The
//! tests read the data element's face or edge through the kernel, may read the data
//! node's arcs, and some write role codes onto data arcs or onto the template
//! element itself. A data arc's flag is the matcher's used flag; the chamfer test
//! sets and clears it.

use std::f64::consts::PI;

use crate::recognition_geometry::{
    self as geo, Kernel, RESABS, RESNOR, aggregate_length, biparallel, curve_type,
    edge_middle_position, elliptical_arc_radius, entity_area, equivalent_double_values,
    is_all_edges_same_angle, is_perpendicular_to, line_direction, line_plane_distance, plane_of,
    points_equal, surface_type, two_arcs_co_circle, two_edges_co_line, two_faces_intersect,
    two_plane_intersection,
};
use crate::recognition_graph::{ArcKind, EdgeArc, Elements, FaceGraph, FaceNode, Id, NodeKind};

/// Role codes the tests write (§11.3).
pub mod roles {
    /// Extrude floor.
    pub const EXTRUDE_FLOOR: i32 = 2;
    /// Extrude limit.
    pub const EXTRUDE_LIMIT: i32 = 3;
    /// Extrude side.
    pub const EXTRUDE_SIDE: i32 = 4;
    /// Extrude side across a convex (cut) or non-convex (join) floor edge of a
    /// side-interaction match.
    pub const EXTRUDE_OTHER_SIDE: i32 = 5;
    /// Extrude far side of a cut-through.
    pub const EXTRUDE_FAR_SIDE: i32 = 6;
    /// Hole main cylinder.
    pub const HOLE_MAIN: i32 = 101;
    /// Hole flat bottom.
    pub const HOLE_FLAT_BOTTOM: i32 = 102;
    /// Hole cone tip.
    pub const HOLE_CONE_TIP: i32 = 103;
    /// Counterbore cylinder.
    pub const HOLE_CBORE: i32 = 104;
    /// Counterbore shoulder.
    pub const HOLE_CBORE_SHOULDER: i32 = 105;
    /// Countersink cone.
    pub const HOLE_CSINK: i32 = 106;
    /// Hole top edge.
    pub const HOLE_TOP_EDGE: i32 = 107;
    /// Hole bottom edge.
    pub const HOLE_BOTTOM_EDGE: i32 = 108;
    /// Revolve face.
    pub const REVOLVE_FACE: i32 = 201;
    /// Fillet face on a cylinder, cone or spline.
    pub const FILLET_FACE: i32 = 301;
    /// Fillet face on a torus or sphere.
    pub const FILLET_FACE_ROUND: i32 = 302;
    /// Chamfer face.
    pub const CHAMFER_FACE: i32 = 401;
    /// Extrude cut-through opening edge.
    pub const CUT_THROUGH_EDGE: i32 = 1202;
    /// Fillet rail on a cylinder, cone or spline face.
    pub const FILLET_RAIL: i32 = 1301;
    /// Fillet rail on a torus or sphere face.
    pub const FILLET_RAIL_ROUND: i32 = 1401;
    /// Chamfer boundary edge.
    pub const CHAMFER_EDGE: i32 = 1601;
}

/// The template element behaviour of the recogniser over a kernel.
#[allow(missing_debug_implementations)]
pub struct TemplateElements<'k> {
    /// The kernel the tests query.
    pub kernel: &'k dyn Kernel,
}

impl<'k> TemplateElements<'k> {
    /// Element tests over `kernel`.
    #[must_use]
    pub fn new(kernel: &'k dyn Kernel) -> Self {
        Self { kernel }
    }
}

/// The arc ids of a data node in set order.
fn node_arcs(g: &FaceGraph, n: Id) -> Vec<Id> {
    g.nodes[&n].arcs.iter().copied().collect()
}

/// The edge of a data arc.
fn arc_edge(g: &FaceGraph, a: Id) -> usize {
    g.arcs[&a].data.edge.unwrap_or(usize::MAX)
}

/// Whether every value of `values` matches the first, within 1e-6, and is non-zero.
fn same_non_zero(values: impl Iterator<Item = f64>) -> Option<f64> {
    let mut first = 0.0;
    for v in values {
        if first == 0.0 {
            first = v;
        }
        let d = first - v;
        if d.abs() > 1e-6 || first == 0.0 {
            return None;
        }
    }
    Some(first)
}

impl TemplateElements<'_> {
    /// The hole node test.
    fn hole(t: &FaceNode, d: &FaceNode) -> bool {
        if d.surface_type != t.surface_type {
            return false;
        }
        if t.role == roles::HOLE_FLAT_BOTTOM && d.loop_count != 1 {
            return false;
        }
        if t.loop_count != 0 && t.loop_count != d.loop_count {
            return false;
        }
        let concave_any = t.concave_count == -1 || t.concave_count == 0;
        if !concave_any && t.concave_count != d.concave_count {
            return false;
        }
        if t.convex_count != 0 && t.convex_count != d.convex_count {
            return false;
        }
        if t.concave_count == -1 && d.concave_count != 0 {
            return false;
        }
        d.role == 0 || d.role == t.role
    }

    /// The revolve node test.
    fn revolve(&self, t: &mut FaceNode, d: &FaceNode) -> bool {
        t.role = roles::REVOLVE_FACE;
        if matches!(d.surface_type, 1 | 3 | 5 | 6) {
            t.role = d.role;
            return true;
        }
        if d.surface_type != 0 {
            return false;
        }
        let face = d.face.unwrap_or(usize::MAX);
        let edges = self.kernel.face_edges(face);
        let (mut lines, mut circles, mut other) = (0, 0, 0);
        for e in &edges {
            match curve_type(self.kernel, *e) {
                0 | 1 => lines += 1,
                2 | 3 => circles += 1,
                7 => other += 1,
                _ => {}
            }
        }
        if !edges.is_empty() && circles + lines != edges.len() - other {
            return false;
        }
        t.role = d.role;
        true
    }

    /// The extrude cut and join floor tests: one surface type, the given edge count
    /// equal to the face's edge count, and one shared non-zero edge value.
    fn clue(&self, t: &FaceNode, data: &FaceGraph, d: Id, join: bool) -> bool {
        let dn = &data.nodes[&d].data;
        if dn.role == roles::EXTRUDE_FLOOR {
            return false;
        }
        let edges = self.kernel.face_edges(dn.face.unwrap_or(usize::MAX));
        let count = if join {
            dn.convex_count
        } else {
            dn.concave_count
        };
        if t.surface_type != dn.surface_type || usize::try_from(count).ok() != Some(edges.len()) {
            return false;
        }
        same_non_zero(
            node_arcs(data, d)
                .into_iter()
                .map(|a| data.arcs[&a].data.angle),
        )
        .is_some()
    }

    /// The extrude floor tests with side interaction.
    fn clue_side_interaction(&self, t: &FaceNode, data: &FaceGraph, d: Id, join: bool) -> bool {
        let dn = &data.nodes[&d].data;
        if dn.role == roles::EXTRUDE_FLOOR
            || t.surface_type != dn.surface_type
            || dn.concave_count == 0
            || dn.convex_count == 0
        {
            return false;
        }
        let face = dn.face.unwrap_or(usize::MAX);
        let edges = self.kernel.face_edges(face);
        if usize::try_from(dn.convex_count + dn.concave_count).ok() != Some(edges.len()) {
            return false;
        }
        let (mut convex, mut concave) = (0.0, 0.0);
        for a in node_arcs(data, d) {
            let arc = &data.arcs[&a].data;
            for (on, value) in [(arc.convex, &mut convex), (arc.concave, &mut concave)] {
                if on {
                    if *value == 0.0 {
                        *value = arc.angle;
                    }
                    if (*value - arc.angle).abs() > 1e-6 || *value == 0.0 {
                        return false;
                    }
                }
            }
        }
        if join && (concave + PI - convex).abs() > 1e-6 {
            return false;
        }
        for lp in self.kernel.face_loops(face) {
            if self.kernel.loop_is_external(lp) {
                continue;
            }
            for e in self.kernel.loop_edges(lp) {
                let hit = node_arcs(data, d).into_iter().any(|a| {
                    let arc = &data.arcs[&a].data;
                    arc.edge == Some(e) && if join { arc.concave } else { arc.convex }
                });
                if hit {
                    return false;
                }
            }
        }
        true
    }

    /// The extrude cut-through test; marks the opening edge.
    fn cut_through(&self, data: &mut FaceGraph, d: Id) -> bool {
        let k = self.kernel;
        let dn = data.nodes[&d].data.clone();
        if dn.role == roles::EXTRUDE_SIDE {
            return false;
        }
        let face = dn.face.unwrap_or(usize::MAX);
        let edges = k.face_edges(face);
        if !matches!(dn.surface_type, 0 | 1 | 3) {
            return false;
        }
        if k.face_loops(face).iter().any(|l| !k.loop_is_external(*l)) {
            return false;
        }
        if !(edges.len() == 2 || edges.len() == 4) || dn.convex_count <= 1 {
            return false;
        }
        for a in node_arcs(data, d) {
            let edge = arc_edge(data, a);
            let Some(mut lp) = k.edge_coedge_loop(edge) else {
                continue;
            };
            if k.loop_is_external(lp) {
                match k.edge_partner_loop(edge) {
                    Some(p) if !k.loop_is_external(p) => lp = p,
                    _ => continue,
                }
            }
            let loop_face = k.loop_face(lp);
            if !k.is_face_planar(loop_face) {
                continue;
            }
            let loop_edges = k.loop_edges(lp);
            if loop_edges.iter().any(|e| k.is_edge_concave(*e)) {
                return false;
            }
            if is_all_edges_same_angle(k, loop_face, &loop_edges) {
                data.arcs.get_mut(&a).expect("data arc").data.role = roles::CUT_THROUGH_EDGE;
                return true;
            }
        }
        false
    }

    /// The planar side rule: straight edges parallel or perpendicular to the first;
    /// the first edge is counted once more among the parallel edges.
    fn planar_side_edges(&self, face: usize) -> Option<(Vec<usize>, Vec<usize>)> {
        let k = self.kernel;
        if !k.is_face_planar(face) {
            return None;
        }
        let edges = k.face_edges(face);
        let first = *edges.first()?;
        if !k.is_edge_linear(first) {
            return None;
        }
        let d0 = geo::sub(k.edge_end(first), k.edge_start(first));
        let mut parallel = vec![first];
        let mut perpendicular = Vec::new();
        for e in edges {
            if !k.is_edge_linear(e) {
                return None;
            }
            let d = geo::sub(k.edge_end(e), k.edge_start(e));
            let is_par = biparallel(d0, d, RESNOR);
            let is_perp = is_perpendicular_to(d0, d, RESNOR);
            if is_par {
                parallel.push(e);
            } else if is_perp {
                perpendicular.push(e);
            } else {
                return None;
            }
        }
        Some((parallel, perpendicular))
    }

    /// Whether `(Σa / 2)(Σb / 2)` is the face area within 1e-6.
    fn rectangle_area(&self, face: usize, a: &[usize], b: &[usize]) -> bool {
        let la = aggregate_length(self.kernel, a);
        let lb = aggregate_length(self.kernel, b);
        (la * 0.5 * lb * 0.5 - entity_area(self.kernel, face)).abs() <= 1e-6
    }

    /// Splits the edges into curves of the given kind and straight edges; none when
    /// another kind of edge is present.
    fn curved_and_straight(
        &self,
        face: usize,
        curved: impl Fn(usize) -> bool,
    ) -> Option<(Vec<usize>, Vec<usize>)> {
        let k = self.kernel;
        let (mut c, mut s) = (Vec::new(), Vec::new());
        for e in k.face_edges(face) {
            if curved(e) {
                c.push(e);
            } else if k.is_edge_linear(e) {
                s.push(e);
            } else {
                return None;
            }
        }
        Some((c, s))
    }

    /// The extrude side test.
    fn side(&self, d: &FaceNode) -> bool {
        let k = self.kernel;
        let st = d.surface_type;
        if st > 4 {
            return false;
        }
        let face = d.face.unwrap_or(usize::MAX);
        if k.face_loops(face).iter().any(|l| !k.loop_is_external(*l)) {
            return false;
        }
        let n = k.face_edges(face).len();
        if n == 2 || n == 4 {
            return true;
        }
        match st {
            0 => match self.planar_side_edges(face) {
                Some((par, perp)) if !par.is_empty() && !perp.is_empty() => {
                    self.rectangle_area(face, &par, &perp)
                }
                _ => false,
            },
            1 => {
                if !k.is_face_conical(face) {
                    return false;
                }
                match self.curved_and_straight(face, |e| k.is_edge_circular(e)) {
                    Some((_, s)) if s.is_empty() => true,
                    Some((c, s)) => self.rectangle_area(face, &c, &s),
                    None => false,
                }
            }
            3 => {
                if !k.is_face_conical(face) {
                    return false;
                }
                matches!(self.curved_and_straight(face, |e| k.is_edge_circular(e)), Some((_, s)) if s.is_empty())
            }
            2 | 4 => {
                if !k.is_face_elliptical_cylindrical(face)
                    || !k.is_face_strongly_elliptical_conical(face)
                {
                    return false;
                }
                match self.curved_and_straight(face, |e| k.is_edge_elliptical(e)) {
                    Some((_, s)) if s.is_empty() => true,
                    Some((c, s)) if st == 2 => self.rectangle_area(face, &c, &s),
                    _ => false,
                }
            }
            _ => false,
        }
    }

    /// The chamfer neighbour test at `edge`; faces of other surface types pass.
    fn chamfer_neighbour(&self, chamfer: usize, other: usize, edge: usize) -> bool {
        let k = self.kernel;
        let sc = surface_type(k, chamfer);
        if sc != 0 && sc != 3 {
            return true;
        }
        let so = surface_type(k, other);
        if !(0..=3).contains(&so) || so == 2 {
            return true;
        }
        let mid = edge_middle_position(k, edge);
        let d = geo::dot(k.face_normal_at(chamfer, mid), k.face_normal_at(other, mid));
        !(d.abs() < 1e-6 || d <= -1e-6)
    }

    /// The face across `edge` from `face`, when exactly two faces meet there.
    fn across(&self, face: usize, edge: usize) -> Option<Option<usize>> {
        let faces = self.kernel.edge_faces(edge);
        if faces.len() != 2 {
            return None;
        }
        Some(Some(if faces[0] == face { faces[1] } else { faces[0] }))
    }

    /// The planar chamfer face test.
    fn chamfer_planar(&self, data: &mut FaceGraph, d: Id) -> bool {
        let k = self.kernel;
        let dn = data.nodes[&d].data.clone();
        let face = dn.face.unwrap_or(usize::MAX);
        if dn.loop_count != 1 || data.nodes[&d].arcs.len() <= 3 {
            return false;
        }
        let arcs = node_arcs(data, d);
        let mut best = 0.0;
        let mut pair = None;
        for (i, a) in arcs.iter().enumerate() {
            {
                let arc = data.arcs.get_mut(a).expect("data arc");
                arc.flag = true;
                arc.data.role = 0;
            }
            let ea = arc_edge(data, *a);
            let ta = data.arcs[a].data.curve_type;
            if ta == 7 {
                return false;
            }
            if k.is_edge_tangent(ea) || ta != 1 {
                continue;
            }
            let da = line_direction(k, ea).unwrap_or_default();
            let (concave_a, convex_a) = (k.is_edge_concave(ea), k.is_edge_convex(ea));
            let mut parallel = 1;
            for b in &arcs[i + 1..] {
                let eb = arc_edge(data, *b);
                let tb = data.arcs[b].data.curve_type;
                if tb == 7 {
                    return false;
                }
                if k.is_edge_tangent(eb) || tb != 1 {
                    continue;
                }
                let db = line_direction(k, eb).unwrap_or_default();
                let (concave_b, convex_b) = (k.is_edge_concave(eb), k.is_edge_convex(eb));
                if !biparallel(da, db, 1e-6) || two_edges_co_line(k, ea, eb) {
                    continue;
                }
                parallel += 1;
                if parallel > 2 {
                    return false;
                }
                if convex_a != convex_b || concave_a != concave_b {
                    continue;
                }
                let Some(nb) = self.across(face, eb) else {
                    return false;
                };
                let nb = nb.unwrap_or(usize::MAX);
                if !self.chamfer_neighbour(face, nb, eb) {
                    continue;
                }
                let Some(na) = self.across(face, ea) else {
                    return false;
                };
                let na = na.unwrap_or(usize::MAX);
                if !self.chamfer_neighbour(face, na, ea) {
                    continue;
                }
                if surface_type(k, na) != 0 || surface_type(k, nb) != 0 {
                    continue;
                }
                let Some(line) = two_plane_intersection(k, na, nb) else {
                    continue;
                };
                let dist = line_plane_distance(Some(line), plane_of(k, face));
                if !equivalent_double_values(best, 0.0) && best <= dist {
                    continue;
                }
                best = dist;
                pair = Some((*a, *b));
            }
        }
        if equivalent_double_values(best, 0.0) {
            return false;
        }
        let (a, b) = pair.expect("pair with the best distance");
        for x in [a, b] {
            let arc = data.arcs.get_mut(&x).expect("data arc");
            arc.data.role = roles::CHAMFER_EDGE;
            arc.flag = false;
        }
        data.nodes.get_mut(&d).expect("data node").data.role = roles::CHAMFER_FACE;
        true
    }

    /// The chamfer face test.
    fn chamfer(&self, data: &mut FaceGraph, d: Id) -> bool {
        let k = self.kernel;
        let dn = data.nodes[&d].data.clone();
        if dn.surface_type == 0 {
            return self.chamfer_planar(data, d);
        }
        let arc_count = data.nodes[&d].arcs.len();
        if dn.surface_type != 3 || !(1..=2).contains(&dn.loop_count) || arc_count == 0 {
            return false;
        }
        let face = dn.face.unwrap_or(usize::MAX);
        let (mut first, mut second): (Option<Id>, Option<Id>) = (None, None);
        for a in node_arcs(data, d) {
            {
                let arc = data.arcs.get_mut(&a).expect("data arc");
                arc.flag = true;
                arc.data.role = 0;
            }
            let e = arc_edge(data, a);
            if k.is_edge_tangent(e) || !(2..=3).contains(&curve_type(k, e)) {
                continue;
            }
            match (first, second) {
                (None, _) => first = Some(a),
                (Some(f), None) => {
                    if two_arcs_co_circle(k, arc_edge(data, f), e) {
                        return false;
                    }
                    second = Some(a);
                }
                (Some(f), Some(s)) => {
                    if two_arcs_co_circle(k, arc_edge(data, f), e) {
                        continue;
                    }
                    if !two_arcs_co_circle(k, arc_edge(data, s), e) {
                        return false;
                    }
                    continue;
                }
            }
            let arc = data.arcs.get_mut(&a).expect("data arc");
            arc.data.role = roles::CHAMFER_EDGE;
            arc.flag = false;
        }
        let Some(f) = first else {
            return false;
        };
        let (convex, concave) = (data.arcs[&f].data.convex, data.arcs[&f].data.concave);
        if !convex && !concave {
            return false;
        }
        let Some(Some(nf)) = self.across(face, arc_edge(data, f)) else {
            return false;
        };
        if !self.chamfer_neighbour(face, nf, arc_edge(data, f)) {
            return false;
        }
        match second {
            None if arc_count != 3 => return false,
            None => {}
            Some(s) => {
                let sa = &data.arcs[&s].data;
                if sa.concave != concave || sa.convex != convex {
                    return false;
                }
                let Some(Some(ns)) = self.across(face, arc_edge(data, s)) else {
                    return false;
                };
                if !self.chamfer_neighbour(face, ns, arc_edge(data, s)) {
                    return false;
                }
            }
        }
        data.nodes.get_mut(&d).expect("data node").data.role = roles::CHAMFER_FACE;
        true
    }

    /// The other face at `edge` that is not `face`: the first of the two, else none.
    fn other_face(&self, face: usize, edge: usize) -> Option<Option<usize>> {
        let faces = self.kernel.edge_faces(edge);
        if faces.len() != 2 {
            return None;
        }
        Some(faces.iter().copied().find(|f| *f != face))
    }

    /// The fillet test on a cylinder or cone.
    fn fillet_ruled(&self, t: &mut FaceNode, data: &mut FaceGraph, d: Id) -> bool {
        let k = self.kernel;
        let dn = data.nodes[&d].data.clone();
        if dn.loop_count != 1 || data.nodes[&d].arcs.is_empty() {
            return false;
        }
        let face = dn.face.unwrap_or(usize::MAX);
        let (mut l1, mut l2): (Option<Id>, Option<Id>) = (None, None);
        for a in node_arcs(data, d) {
            data.arcs.get_mut(&a).expect("data arc").data.role = 0;
            let e = arc_edge(data, a);
            match curve_type(k, e) {
                3 => {
                    if k.ellipse_arc_sweep_angle(e) - PI >= -1e-6 {
                        return false;
                    }
                }
                1 => {
                    let arc = &data.arcs[&a].data;
                    if arc.concave || arc.convex {
                        continue;
                    }
                    match (l1, l2) {
                        (None, _) => l1 = Some(a),
                        (Some(f), None) => {
                            if !two_edges_co_line(k, arc_edge(data, f), e) {
                                l2 = Some(a);
                            }
                        }
                        (Some(f), Some(s)) => {
                            if !two_edges_co_line(k, arc_edge(data, f), e)
                                && !two_edges_co_line(k, arc_edge(data, s), e)
                            {
                                return false;
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        let (Some(l1), Some(l2)) = (l1, l2) else {
            return false;
        };
        let Some(f1) = self.other_face(face, arc_edge(data, l1)) else {
            return false;
        };
        let Some(f2) = self.other_face(face, arc_edge(data, l2)) else {
            return false;
        };
        let (Some(f1), Some(f2)) = (f1, f2) else {
            return false;
        };
        if !two_faces_intersect(k, f1, f2) {
            return false;
        }
        self.mark_fillet(
            t,
            data,
            d,
            &[l1, l2],
            roles::FILLET_RAIL,
            roles::FILLET_FACE,
        );
        true
    }

    /// Writes the fillet roles onto rails, the data node and the template node.
    fn mark_fillet(
        &self,
        t: &mut FaceNode,
        data: &mut FaceGraph,
        d: Id,
        rails: &[Id],
        rail_role: i32,
        face_role: i32,
    ) {
        for r in rails {
            data.arcs.get_mut(r).expect("data arc").data.role = rail_role;
        }
        data.nodes.get_mut(&d).expect("data node").data.role = face_role;
        t.role = face_role;
    }

    /// The fillet test on a sphere.
    fn fillet_sphere(&self, t: &mut FaceNode, data: &mut FaceGraph, d: Id) -> bool {
        let dn = &data.nodes[&d];
        if dn.data.loop_count != 1 || dn.arcs.len() <= 2 {
            return false;
        }
        for a in node_arcs(data, d) {
            let arc = data.arcs.get_mut(&a).expect("data arc");
            arc.data.role = 0;
            if arc.data.curve_type == 7 {
                return false;
            }
            if (2..=3).contains(&arc.data.curve_type) && !arc.data.concave && !arc.data.convex {
                arc.data.role = roles::FILLET_RAIL_ROUND;
            }
        }
        data.nodes.get_mut(&d).expect("data node").data.role = roles::FILLET_FACE_ROUND;
        t.role = roles::FILLET_FACE_ROUND;
        true
    }

    /// The fillet test on a spline.
    fn fillet_spline(&self, t: &mut FaceNode, data: &mut FaceGraph, d: Id) -> bool {
        let k = self.kernel;
        let dn = data.nodes[&d].data.clone();
        let count = data.nodes[&d].arcs.len();
        if dn.loop_count != 1 || count < 3 {
            return false;
        }
        let arcs = node_arcs(data, d);
        let (mut found, mut largest, mut round, mut chosen) = (0, 0.0, false, None::<Id>);
        for a in &arcs {
            data.arcs.get_mut(a).expect("data arc").data.role = 0;
            let e = arc_edge(data, *a);
            let ct = curve_type(k, e);
            if count == 3 && (ct == 3 || ct == 5) {
                let r = elliptical_arc_radius(k, e).unwrap_or(0.0);
                if largest < r {
                    found += 1;
                    chosen = Some(*a);
                    largest = r;
                }
                if found > 0 && k.is_edge_tangent(e) && k.edge_faces(e).len() != 1 {
                    round = true;
                }
            } else if ct == 3 && count > 3 {
                let r = elliptical_arc_radius(k, e).unwrap_or(0.0);
                if chosen.is_none() {
                    largest = r;
                    chosen = Some(*a);
                }
                found += 1;
                if !equivalent_double_values(largest, r)
                    && k.is_edge_tangent(e)
                    && k.edge_faces(e).len() != 1
                {
                    round = true;
                }
            }
        }
        let (mut first_side, mut last_side) = (None::<usize>, None::<usize>);
        if found == 0 {
            for a in &arcs {
                data.arcs.get_mut(a).expect("data arc").data.role = 0;
                let e = arc_edge(data, *a);
                if k.is_edge_concave(e) || k.is_edge_convex(e) {
                    if first_side.is_none() {
                        first_side = Some(e);
                    } else {
                        last_side = Some(e);
                    }
                }
            }
        }
        if round {
            for a in &arcs {
                data.arcs.get_mut(a).expect("data arc").data.role = roles::FILLET_RAIL_ROUND;
            }
            data.nodes.get_mut(&d).expect("data node").data.role = roles::FILLET_FACE_ROUND;
            t.role = roles::FILLET_FACE_ROUND;
            return true;
        }
        let reference = if found == 0 {
            if first_side.is_none() || last_side.is_none() {
                return false;
            }
            first_side
        } else {
            chosen.map(|c| arc_edge(data, c))
        };
        let reference = reference.expect("reference edge");
        let (s, e) = (k.edge_start(reference), k.edge_end(reference));
        let (mut at_start, mut at_end) = (None, None);
        for a in &arcs {
            let edge = arc_edge(data, *a);
            if curve_type(k, edge) == 3 {
                continue;
            }
            let (es, ee) = (k.edge_start(edge), k.edge_end(edge));
            if points_equal(s, es, RESABS) || points_equal(s, ee, RESABS) {
                at_start = Some(*a);
            } else if points_equal(e, es, RESABS) || points_equal(e, ee, RESABS) {
                at_end = Some(*a);
            }
        }
        let (Some(a), Some(b)) = (at_start, at_end) else {
            return false;
        };
        self.mark_fillet(t, data, d, &[a, b], roles::FILLET_RAIL, roles::FILLET_FACE);
        true
    }

    /// The fillet test on a torus.
    fn fillet_torus(&self, t: &mut FaceNode, data: &mut FaceGraph, d: Id) -> bool {
        let k = self.kernel;
        let dn = data.nodes[&d].data.clone();
        if dn.loop_count >= 3 {
            return false;
        }
        let face = dn.face.unwrap_or(usize::MAX);
        let Some(torus) = k.torus_info(face) else {
            return false;
        };
        let count = data.nodes[&d].arcs.len();
        if count == 0 {
            return false;
        }
        let (mut all_cylinders, mut circles) = (true, 0usize);
        let (mut a1, mut a2): (Option<Id>, Option<Id>) = (None, None);
        for a in node_arcs(data, d) {
            data.arcs.get_mut(&a).expect("data arc").data.role = 0;
            let arc = data.arcs[&a].data.clone();
            if arc.concave || arc.convex {
                continue;
            }
            let e = arc_edge(data, a);
            if k.is_edge_circular(e) {
                let (_, normal, _) = geo::circular_edge_definition(k, e).unwrap_or_default();
                circles += 1;
                if biparallel(torus.axis, normal, RESNOR) {
                    match (a1, a2) {
                        (None, _) => a1 = Some(a),
                        (Some(f), None) => {
                            if !two_arcs_co_circle(k, e, arc_edge(data, f)) {
                                a2 = Some(a);
                            }
                        }
                        (Some(f), Some(s)) => {
                            if !two_arcs_co_circle(k, e, arc_edge(data, f))
                                && !two_arcs_co_circle(k, e, arc_edge(data, s))
                            {
                                return false;
                            }
                        }
                    }
                    continue;
                }
            }
            let Some(other) = self.other_face(face, e) else {
                return false;
            };
            let cylinder = other.is_some_and(|f| surface_type(k, f) == 1);
            all_cylinders = cylinder && all_cylinders;
        }
        let (Some(a1), Some(a2)) = (a1, a2) else {
            return false;
        };
        let Some(f1) = self.other_face(face, arc_edge(data, a1)) else {
            return false;
        };
        let Some(f2) = self.other_face(face, arc_edge(data, a2)) else {
            return false;
        };
        let (Some(f1), Some(f2)) = (f1, f2) else {
            return false;
        };
        if !two_faces_intersect(k, f1, f2) {
            return false;
        }
        let (e1, e2) = (arc_edge(data, a1), arc_edge(data, a2));
        let n1 = k.face_normal_at(f1, k.edge_start(e1));
        let n2 = k.face_normal_at(f2, k.edge_start(e2));
        let axis_len = geo::length(torus.axis);
        let c1 = (geo::dot(n1, torus.axis) / (geo::length(n1) * axis_len)).abs();
        let c2 = (geo::dot(n2, torus.axis) / (geo::length(n2) * axis_len)).abs();
        let spread = c1 - c2;
        if PI - spread < 1e-6 {
            return false;
        }
        let round = circles == count
            && curve_type(k, e1) == 3
            && curve_type(k, e2) == 3
            && all_cylinders
            && {
                let s1 = k.ellipse_arc_sweep_angle(e1);
                let s2 = k.ellipse_arc_sweep_angle(e2);
                equivalent_double_values(s1, s2)
                    && s1 - PI < 1e-6
                    && torus.minor
                        - ((spread * 0.5).tan() * torus.major + torus.minor) * (s1 * 0.5).cos()
                        < 1e-6
            };
        if round {
            self.mark_fillet(
                t,
                data,
                d,
                &[a1, a2],
                roles::FILLET_RAIL_ROUND,
                roles::FILLET_FACE_ROUND,
            );
        } else {
            self.mark_fillet(
                t,
                data,
                d,
                &[a1, a2],
                roles::FILLET_RAIL,
                roles::FILLET_FACE,
            );
        }
        true
    }

    /// The fillet face test.
    fn fillet(&self, t: &mut FaceNode, data: &mut FaceGraph, d: Id) -> bool {
        match data.nodes[&d].data.surface_type {
            1 | 3 => self.fillet_ruled(t, data, d),
            5 => self.fillet_torus(t, data, d),
            6 => self.fillet_sphere(t, data, d),
            7 => self.fillet_spline(t, data, d),
            _ => false,
        }
    }
}

impl Elements<FaceNode, EdgeArc> for TemplateElements<'_> {
    fn node_test(&mut self, template: &mut FaceGraph, t: Id, data: &mut FaceGraph, d: Id) -> bool {
        let kind = template.nodes[&t].data.kind;
        let tn = &mut template.nodes.get_mut(&t).expect("template node").data;
        match kind {
            NodeKind::Face => tn.default_test(&data.nodes[&d].data),
            NodeKind::Hole => Self::hole(tn, &data.nodes[&d].data),
            NodeKind::Revolve => {
                let dn = data.nodes[&d].data.clone();
                self.revolve(tn, &dn)
            }
            NodeKind::ExtrudeCutClue => self.clue(tn, data, d, false),
            NodeKind::ExtrudeJoinClue => self.clue(tn, data, d, true),
            NodeKind::ExtrudeCutClueSideInteraction => {
                self.clue_side_interaction(tn, data, d, false)
            }
            NodeKind::ExtrudeJoinClueSideInteraction => {
                self.clue_side_interaction(tn, data, d, true)
            }
            NodeKind::ExtrudeCutThroughClue => self.cut_through(data, d),
            NodeKind::ExtrudeSide => self.side(&data.nodes[&d].data),
            NodeKind::ChamferBase => self.chamfer(data, d),
            NodeKind::Fillet => self.fillet(tn, data, d),
        }
    }

    fn arc_test(&mut self, template: &mut FaceGraph, t: Id, data: &mut FaceGraph, d: Id) -> bool {
        let da = data.arcs[&d].data.clone();
        let ta = &mut template.arcs.get_mut(&t).expect("template arc").data;
        match ta.kind {
            ArcKind::Edge => ta.default_test(&da),
            ArcKind::Chamfer => da.role == roles::CHAMFER_EDGE,
            ArcKind::Extrude => da.convex == ta.convex,
            ArcKind::Fillet => {
                if da.role == roles::FILLET_RAIL || da.role == roles::FILLET_RAIL_ROUND {
                    ta.role = da.role;
                    true
                } else {
                    false
                }
            }
            ArcKind::Hole => {
                let edge_role =
                    ta.role == roles::HOLE_TOP_EDGE || ta.role == roles::HOLE_BOTTOM_EDGE;
                if edge_role && da.curve_type < 2 {
                    return false;
                }
                da.convex == ta.convex
            }
        }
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
    use crate::recognition_graph::{Arc, Node};
    use crate::recognition_testkit::{TEdge, TableKernel};

    fn node(g: &mut FaceGraph, data: FaceNode) -> Id {
        g.add_node(Node::new(data))
    }

    fn arc(g: &mut FaceGraph, data: EdgeArc, nodes: &[Id]) -> Id {
        let a = g.add_arc(Arc::new(data));
        for n in nodes {
            g.connect(*n, a);
        }
        a
    }

    fn node_test(
        k: &TableKernel,
        t: FaceNode,
        data: &mut FaceGraph,
        d: Id,
    ) -> (bool, FaceGraph, Id) {
        let mut template = FaceGraph::default();
        let tn = node(&mut template, t);
        let ok = TemplateElements::new(k).node_test(&mut template, tn, data, d);
        (ok, template, tn)
    }

    #[test]
    fn hole_test_reads_zero_as_any_and_minus_one_as_no_concave_edge() {
        let k = TableKernel::default();
        let t = FaceNode {
            kind: NodeKind::Hole,
            role: roles::HOLE_MAIN,
            surface_type: 1,
            concave_count: -1,
            ..FaceNode::default()
        };
        let mut g = FaceGraph::default();
        let through = node(
            &mut g,
            FaceNode {
                surface_type: 1,
                loop_count: 2,
                convex_count: 2,
                ..FaceNode::default()
            },
        );
        let blind = node(
            &mut g,
            FaceNode {
                surface_type: 1,
                loop_count: 2,
                concave_count: 1,
                ..FaceNode::default()
            },
        );
        let taken = node(
            &mut g,
            FaceNode {
                surface_type: 1,
                role: 102,
                ..FaceNode::default()
            },
        );
        assert!(node_test(&k, t.clone(), &mut g, through).0);
        assert!(!node_test(&k, t.clone(), &mut g, blind).0);
        assert!(!node_test(&k, t, &mut g, taken).0);
        // A flat bottom needs exactly one loop.
        let bottom = FaceNode {
            kind: NodeKind::Hole,
            role: roles::HOLE_FLAT_BOTTOM,
            ..FaceNode {
                surface_type: 0,
                ..FaceNode::default()
            }
        };
        let two_loops = node(
            &mut g,
            FaceNode {
                surface_type: 0,
                loop_count: 2,
                ..FaceNode::default()
            },
        );
        assert!(!node_test(&k, bottom, &mut g, two_loops).0);
    }

    #[test]
    fn revolve_test_takes_the_data_role_and_refuses_planes_with_other_curves() {
        let mut k = TableKernel::default();
        let l = k.line([0.0; 3], [1.0, 0.0, 0.0]);
        let s = k.edge(TEdge {
            curve: 3,
            ..TEdge::default()
        });
        let plain = k.face(0, &[l]);
        let curved = k.face(0, &[l, s]);
        let mut g = FaceGraph::default();
        let cyl = node(
            &mut g,
            FaceNode {
                surface_type: 1,
                role: 7,
                ..FaceNode::default()
            },
        );
        let p = node(
            &mut g,
            FaceNode {
                surface_type: 0,
                face: Some(plain),
                ..FaceNode::default()
            },
        );
        let q = node(
            &mut g,
            FaceNode {
                surface_type: 0,
                face: Some(curved),
                ..FaceNode::default()
            },
        );
        let t = FaceNode {
            kind: NodeKind::Revolve,
            ..FaceNode::default()
        };
        let (ok, tg, tn) = node_test(&k, t.clone(), &mut g, cyl);
        assert!(ok);
        assert_eq!(tg.nodes[&tn].data.role, 7);
        assert!(node_test(&k, t.clone(), &mut g, p).0);
        let (ok, tg, tn) = node_test(&k, t, &mut g, q);
        assert!(!ok);
        assert_eq!(tg.nodes[&tn].data.role, roles::REVOLVE_FACE);
    }

    #[test]
    fn cut_floor_needs_every_edge_concave_with_one_value() {
        let mut k = TableKernel::default();
        let edges: Vec<usize> = (0..4)
            .map(|i| k.line([f64::from(i), 0.0, 0.0], [f64::from(i) + 1.0, 0.0, 0.0]))
            .collect();
        let f = k.face(0, &edges);
        let mut g = FaceGraph::default();
        let floor = node(
            &mut g,
            FaceNode {
                surface_type: 0,
                face: Some(f),
                concave_count: 4,
                ..FaceNode::default()
            },
        );
        let arcs: Vec<Id> = (0..4)
            .map(|i| {
                arc(
                    &mut g,
                    EdgeArc {
                        edge: Some(edges[i]),
                        angle: -std::f64::consts::FRAC_PI_2,
                        ..EdgeArc::default()
                    },
                    &[floor],
                )
            })
            .collect();
        let t = FaceNode {
            kind: NodeKind::ExtrudeCutClue,
            surface_type: 0,
            ..FaceNode::default()
        };
        assert!(node_test(&k, t.clone(), &mut g, floor).0);
        g.arcs.get_mut(&arcs[2]).unwrap().data.angle = -1.0;
        assert!(!node_test(&k, t.clone(), &mut g, floor).0);
        g.arcs.get_mut(&arcs[2]).unwrap().data.angle = -std::f64::consts::FRAC_PI_2;
        g.nodes.get_mut(&floor).unwrap().data.role = roles::EXTRUDE_FLOOR;
        assert!(!node_test(&k, t, &mut g, floor).0);
    }

    #[test]
    fn planar_side_counts_its_first_edge_twice_in_the_area_check() {
        let mut k = TableKernel::default();
        // A 2 × 1 rectangle whose long sides are split in two: six edges.
        let pts = [
            [0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0],
            [2.0, 0.0, 0.0],
            [2.0, 1.0, 0.0],
            [1.0, 1.0, 0.0],
            [0.0, 1.0, 0.0],
        ];
        let edges: Vec<usize> = (0..6).map(|i| k.line(pts[i], pts[(i + 1) % 6])).collect();
        let f = k.face(0, &edges);
        let mut g = FaceGraph::default();
        let side = node(
            &mut g,
            FaceNode {
                surface_type: 0,
                face: Some(f),
                ..FaceNode::default()
            },
        );
        let t = FaceNode {
            kind: NodeKind::ExtrudeSide,
            ..FaceNode::default()
        };
        // Parallel sum 1 + 1 + 1 + 1 + 1 = 5, perpendicular 2: (5/2)(2/2) = 2.5.
        k.faces[f].area = 2.0;
        assert!(!node_test(&k, t.clone(), &mut g, side).0);
        k.faces[f].area = 2.5;
        assert!(node_test(&k, t.clone(), &mut g, side).0);
        // Two or four edges pass at once; a hole loop fails.
        let four: Vec<usize> = (0..4)
            .map(|i| k.line([0.0; 3], [f64::from(i), 1.0, 0.0]))
            .collect();
        let quad = k.face(0, &four);
        let q = node(
            &mut g,
            FaceNode {
                surface_type: 0,
                face: Some(quad),
                ..FaceNode::default()
            },
        );
        assert!(node_test(&k, t.clone(), &mut g, q).0);
        let inner = k.add_loop(quad, false, &[]);
        k.faces[quad].loops.push(inner);
        assert!(!node_test(&k, t, &mut g, q).0);
    }

    #[test]
    fn arc_tests_follow_their_kind() {
        let k = TableKernel::default();
        let mut g = FaceGraph::default();
        let line = arc(
            &mut g,
            EdgeArc {
                curve_type: 1,
                convex: true,
                ..EdgeArc::default()
            },
            &[],
        );
        let circle = arc(
            &mut g,
            EdgeArc {
                curve_type: 2,
                convex: true,
                role: roles::FILLET_RAIL,
                ..EdgeArc::default()
            },
            &[],
        );
        let rail = arc(
            &mut g,
            EdgeArc {
                role: roles::CHAMFER_EDGE,
                ..EdgeArc::default()
            },
            &[],
        );
        let mut test = |t: EdgeArc, d: Id| {
            let mut tg = FaceGraph::default();
            let ta = arc(&mut tg, t, &[]);
            let ok = TemplateElements::new(&k).arc_test(&mut tg, ta, &mut g, d);
            (ok, tg.arcs[&ta].data.role)
        };
        let top = EdgeArc {
            kind: ArcKind::Hole,
            role: roles::HOLE_TOP_EDGE,
            convex: true,
            ..EdgeArc::default()
        };
        assert!(!test(top.clone(), line).0);
        assert!(test(top, circle).0);
        assert!(
            test(
                EdgeArc {
                    kind: ArcKind::Chamfer,
                    ..EdgeArc::default()
                },
                rail
            )
            .0
        );
        assert!(
            !test(
                EdgeArc {
                    kind: ArcKind::Chamfer,
                    ..EdgeArc::default()
                },
                circle
            )
            .0
        );
        assert_eq!(
            test(
                EdgeArc {
                    kind: ArcKind::Fillet,
                    ..EdgeArc::default()
                },
                circle
            ),
            (true, roles::FILLET_RAIL)
        );
        assert!(
            !test(
                EdgeArc {
                    kind: ArcKind::Extrude,
                    convex: false,
                    ..EdgeArc::default()
                },
                line
            )
            .0
        );
    }
}
