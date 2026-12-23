//! The revolve finder of the recogniser (§11.3): grows a revolve from a face over
//! the faces that turn about its axis, measures the grown faces as a revolve by
//! angle or a full revolve, and stands in for an extrude or a hole whose faces turn
//! out to be part of a larger revolve.

use std::cell::RefCell;
use std::f64::consts::TAU;

use crate::feature_revolve::{
    FeatureRevolve, create_axis_line, is_cap_plane, is_revolve_edge, is_valid_angle_revolve_face,
    is_valid_cap_face, is_valid_full_revolve_face, is_valid_side_plane, is_vertex_on_revolve_edge,
    sweep_angle_from_faces, sweep_angle_from_revolve_face,
};
use crate::fr_feature_manager::FrFeatureManager;
use crate::recognition_geometry::{
    EQUAL_POINT, EQUAL_VECTOR, Kernel, Line, V3, curve_type, edge_middle_position,
    is_exterior_face, is_parallel_to, is_point_on_line, next_face, points_equal, sub, surface_type,
    two_lines_coaxis,
};
use crate::recognition_graph::{Elements, FaceGraph, Id, clone_arc, clone_node};
use crate::recognition_loader::load;
use crate::recognition_patterns::Template;
use crate::recognition_templates::TemplateElements;

/// The role the finder grows a revolve for: a join or a cut.
pub mod seed_roles {
    /// A revolve that joins material.
    pub const JOIN: i32 = 203;
    /// A revolve that cuts material.
    pub const CUT: i32 = 204;
}

thread_local! {
    /// The face and axis the last axis search started from; a first-node search
    /// grows from them.
    static LAST_AXIS: RefCell<(Option<usize>, Option<Line>)> = const { RefCell::new((None, None)) };
}

/// The axis of `face`, kept as the last axis with the face; none when the face has
/// no axis, which leaves the last axis as it was.
fn find_axis(k: &dyn Kernel, face: usize) -> Option<Line> {
    let axis = create_axis_line(k, face)?;
    LAST_AXIS.with(|last| *last.borrow_mut() = (Some(face), Some(axis)));
    Some(axis)
}

/// The last face and axis, when both are set.
fn last_axis() -> Option<(usize, Line)> {
    LAST_AXIS.with(|last| match *last.borrow() {
        (Some(face), Some(axis)) => Some((face, axis)),
        _ => None,
    })
}

/// `isThreePointsColinear`: false when all three points are one point; otherwise
/// whether the directions from the first point to the other two are parallel.
#[must_use]
pub fn three_points_colinear(a: V3, b: V3, c: V3) -> bool {
    if points_equal(a, b, EQUAL_POINT) && points_equal(b, c, EQUAL_POINT) {
        return false;
    }
    is_parallel_to(sub(a, b), sub(a, c), EQUAL_VECTOR)
}

/// Whether a planar face may join a revolve about `axis`: false when its outer
/// loops hold revolve edges and no other counted edge while its inner loops hold
/// other counted edges. A straight edge from the axis to a revolve edge, or along a
/// line through two revolve-edge ends, is not counted; neither is an edge of an
/// unknown curve.
#[must_use]
pub fn plane_may_join(k: &dyn Kernel, face: usize, axis: Option<Line>) -> bool {
    if axis.is_none() {
        return false;
    }
    let (mut outer_revolve, mut outer_other, mut inner_other) = (0, 0, 0);
    for lp in k.face_loops(face) {
        let external = k.loop_is_external(lp);
        let (mut revolve, mut other) = (0, 0);
        for e in k.loop_edges(lp) {
            let c = curve_type(k, e);
            if c == 2 || c == 3 {
                if is_revolve_edge(k, e, axis) {
                    revolve += 1;
                } else {
                    other += 1;
                }
                continue;
            }
            if c == 7 {
                continue;
            }
            if c == 1 && line_spans_revolve(k, e, axis) {
                continue;
            }
            other += 1;
        }
        if external {
            outer_revolve += revolve;
            outer_other += other;
        } else {
            inner_other += other;
        }
    }
    !(outer_revolve > 0 && outer_other < 1 && inner_other > 0)
}

/// Whether straight edge `e` reaches from the axis to a revolve edge, or lies on a
/// line through two revolve-edge ends.
fn line_spans_revolve(k: &dyn Kernel, e: usize, axis: Option<Line>) -> bool {
    let vertices = k.edge_vertices(e);
    let on_edge = |v: Option<&usize>| v.is_some_and(|v| is_vertex_on_revolve_edge(k, *v, axis));
    let start_on = on_edge(vertices.first());
    let end_on = on_edge(vertices.last());
    let (s, t) = (k.edge_start(e), k.edge_end(e));
    let mid = edge_middle_position(k, e);
    let start_axis = is_point_on_line(s, axis);
    let end_axis = is_point_on_line(t, axis);
    let mid_axis = is_point_on_line(mid, axis);
    let colinear = three_points_colinear(s, t, mid);
    (start_axis && end_on)
        || (end_axis && start_on)
        || (mid_axis && start_on && end_on)
        || (colinear && start_on && end_on)
}

/// The revolve templates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RevolveKind {
    /// A revolve by an angle short of a full turn.
    Angle,
    /// A full revolve.
    Full,
}

/// One search with a revolve template.
#[allow(missing_debug_implementations)]
pub struct PatternRevolve {
    /// The template.
    pub kind: RevolveKind,
    template: FaceGraph,
    /// The data nodes the search visited, in visit order, with repeats.
    pub visited: Vec<Id>,
    /// The last match, kept for a repeat search.
    pub last: Option<FaceGraph>,
    /// The sweep angle.
    pub sweep: f64,
    /// Whether a measured face has an edge on an intersection curve.
    pub on_curved_face: bool,
    /// The operation the measured faces give.
    pub operation: i32,
    /// The axis.
    pub axis: Option<Line>,
    /// The face the search started from.
    pub seed_face: Option<usize>,
    /// The edge the sweep angle was measured on.
    pub edge: Option<usize>,
    /// The faces of the match being measured.
    pub faces: Vec<usize>,
    /// The side planes a revolve by angle met.
    pub side_planes: Vec<usize>,
}

/// The face of data node `n`.
fn face_of(g: &FaceGraph, n: Id) -> usize {
    g.nodes[&n].data.face.unwrap_or(usize::MAX)
}

/// The data nodes across the arcs of `n` whose edge is of a known curve, `n` itself
/// included, in arc order.
fn neighbours(k: &dyn Kernel, g: &FaceGraph, n: Id) -> Vec<Id> {
    let mut out = Vec::new();
    for a in &g.nodes[&n].arcs {
        let arc = &g.arcs[a];
        if curve_type(k, arc.data.edge.unwrap_or(usize::MAX)) == 7 {
            continue;
        }
        out.extend(arc.nodes.iter().copied());
    }
    out
}

/// Adds a clone of data node `n` to match `m` with clones of its arcs, joined.
fn add_to_match(data: &FaceGraph, m: &mut FaceGraph, n: Id) {
    if m.nodes.contains_key(&n) {
        return;
    }
    m.add_node(clone_node(&data.nodes[&n]));
    for a in &data.nodes[&n].arcs {
        if !m.arcs.contains_key(a) {
            m.add_arc(clone_arc(&data.arcs[a]));
        }
        m.connect(n, *a);
    }
}

impl PatternRevolve {
    /// A search with a fresh template of `kind`.
    #[must_use]
    pub fn new(kind: RevolveKind) -> Self {
        let template = match kind {
            RevolveKind::Angle => Template::RevolveAngle,
            RevolveKind::Full => Template::RevolveFull,
        };
        Self {
            kind,
            template: template.graph(),
            visited: Vec::new(),
            last: None,
            sweep: 0.0,
            on_curved_face: false,
            operation: 0,
            axis: None,
            seed_face: None,
            edge: None,
            faces: Vec::new(),
            side_planes: Vec::new(),
        }
    }

    /// Whether the template node accepts data node `n`.
    fn accepts(&mut self, k: &dyn Kernel, data: &mut FaceGraph, n: Id) -> bool {
        let Some(t) = self.template.first_node() else {
            return false;
        };
        TemplateElements::new(k).node_test(&mut self.template, t, data, n)
    }

    /// Marks data node `n` visited.
    fn visit(&mut self, data: &mut FaceGraph, n: Id) {
        if let Some(node) = data.nodes.get_mut(&n) {
            node.flag = true;
        }
        self.visited.push(n);
    }

    /// Finds a revolve match: mode 0 tries each data node not yet visited as a
    /// start, mode 1 grows from the last axis face. Other modes find nothing.
    pub fn find(&mut self, k: &dyn Kernel, data: &mut FaceGraph, mode: i32) -> Option<FaceGraph> {
        if self.kind == RevolveKind::Angle {
            self.side_planes.clear();
        }
        match (self.kind, mode) {
            (RevolveKind::Angle, 0) => self.angle_walk(k, data),
            (RevolveKind::Angle, 1) => self.angle_first(k, data),
            (RevolveKind::Full, 0) => self.full_walk(k, data),
            (RevolveKind::Full, 1) => self.full_first(k, data),
            _ => None,
        }
    }

    /// Grows a revolve by angle from data node `n` into match `m`; false when a
    /// turned face the template refuses is met.
    fn angle_grow(
        &mut self,
        k: &dyn Kernel,
        data: &mut FaceGraph,
        n: Id,
        m: &mut FaceGraph,
    ) -> bool {
        let face = face_of(data, n);
        let visited = data.nodes[&n].flag;
        if surface_type(k, face) == 0 {
            if is_valid_side_plane(k, face, self.axis) {
                if visited {
                    return true;
                }
                self.visit(data, n);
                self.side_planes.push(face);
            } else if is_valid_cap_face(k, face, self.axis) {
                if !self.accepts(k, data, n) {
                    return false;
                }
                if !is_valid_angle_revolve_face(k, face, self.axis) || visited {
                    return true;
                }
                self.visit(data, n);
                add_to_match(data, m, n);
            } else {
                if !visited {
                    self.visit(data, n);
                }
                return true;
            }
        } else {
            if visited {
                return true;
            }
            self.visit(data, n);
            if !self.accepts(k, data, n) {
                return false;
            }
            if !is_valid_angle_revolve_face(k, face, self.axis) {
                return true;
            }
            add_to_match(data, m, n);
        }
        self.angle_grow_on(k, data, n, m)
    }

    /// Grows a revolve by angle across the arcs of `n`.
    fn angle_grow_on(
        &mut self,
        k: &dyn Kernel,
        data: &mut FaceGraph,
        n: Id,
        m: &mut FaceGraph,
    ) -> bool {
        for x in neighbours(k, data, n) {
            if !self.angle_grow(k, data, x, m) {
                return false;
            }
        }
        true
    }

    /// Starts a revolve by angle at data node `n`: `None` when the start fails,
    /// otherwise the match, possibly empty.
    fn angle_start(&mut self, k: &dyn Kernel, data: &mut FaceGraph, n: Id) -> Option<FaceGraph> {
        let face = face_of(data, n);
        let visited = data.nodes[&n].flag;
        let mut m = FaceGraph::default();
        if surface_type(k, face) == 0 {
            if is_valid_side_plane(k, face, self.axis) {
                if !visited {
                    self.visit(data, n);
                    self.side_planes.push(face);
                    if !self.angle_grow_on(k, data, n, &mut m) {
                        return None;
                    }
                }
            } else if is_valid_cap_face(k, face, self.axis) {
                if !self.accepts(k, data, n) {
                    return None;
                }
                if is_valid_angle_revolve_face(k, face, self.axis) && !visited {
                    self.visit(data, n);
                    add_to_match(data, &mut m, n);
                    if !self.angle_grow_on(k, data, n, &mut m) {
                        return None;
                    }
                }
            } else if !visited {
                self.visit(data, n);
            }
        } else if !visited {
            self.visit(data, n);
            if !self.accepts(k, data, n) {
                return None;
            }
            if is_valid_angle_revolve_face(k, face, self.axis) {
                add_to_match(data, &mut m, n);
                if !self.angle_grow_on(k, data, n, &mut m) {
                    return None;
                }
            }
        }
        Some(m)
    }

    /// Mode 0 of a revolve by angle: each data node not yet visited whose face has
    /// an axis and turns less than a full revolution starts a search; the first
    /// search that grows faces and sweeps short of a full turn is the match.
    fn angle_walk(&mut self, k: &dyn Kernel, data: &mut FaceGraph) -> Option<FaceGraph> {
        if data.nodes.is_empty() || self.template.nodes.len() != 1 {
            return None;
        }
        let ids: Vec<Id> = data.nodes.keys().copied().collect();
        for n in ids {
            if data.nodes[&n].flag {
                continue;
            }
            let face = face_of(data, n);
            self.seed_face = None;
            self.axis = None;
            self.edge = None;
            let Some(axis) = find_axis(k, face) else {
                continue;
            };
            self.axis = Some(axis);
            let mut sweep = self.sweep;
            let mut edge = self.edge;
            let measured = sweep_angle_from_revolve_face(k, face, self.axis, &mut sweep, &mut edge);
            self.sweep = sweep;
            self.edge = edge;
            if !measured || TAU - self.sweep <= 1e-6 {
                continue;
            }
            self.seed_face = Some(face);
            let Some(m) = self.angle_start(k, data, n) else {
                continue;
            };
            if !m.nodes.is_empty() && (TAU - self.sweep).abs() >= 1e-6 {
                self.visited.push(n);
                self.last = Some(m.clone());
                return Some(m);
            }
        }
        None
    }

    /// Mode 1 of a revolve by angle: grows from the last axis face; data nodes are
    /// tried in order until one grows faces.
    fn angle_first(&mut self, k: &dyn Kernel, data: &mut FaceGraph) -> Option<FaceGraph> {
        if data.nodes.is_empty() || self.template.nodes.len() != 1 {
            return None;
        }
        let (face, axis) = last_axis()?;
        self.seed_face = Some(face);
        self.axis = Some(axis);
        self.edge = None;
        let mut sweep = self.sweep;
        let mut edge = self.edge;
        let measured = sweep_angle_from_revolve_face(k, face, self.axis, &mut sweep, &mut edge);
        self.sweep = sweep;
        self.edge = edge;
        if !measured || TAU - self.sweep <= 1e-6 {
            return None;
        }
        let ids: Vec<Id> = data.nodes.keys().copied().collect();
        for n in ids {
            let m = self.angle_start(k, data, n)?;
            if !m.nodes.is_empty() {
                if (TAU - self.sweep).abs() >= 1e-6 {
                    self.last = Some(m.clone());
                    return Some(m);
                }
                return None;
            }
        }
        None
    }

    /// Grows a full revolve from data node `n` into match `m`; false when the
    /// template refuses a face.
    fn full_grow(
        &mut self,
        k: &dyn Kernel,
        data: &mut FaceGraph,
        n: Id,
        m: &mut FaceGraph,
    ) -> bool {
        let face = face_of(data, n);
        let planar = surface_type(k, face) == 0;
        if data.nodes[&n].flag && !planar {
            return true;
        }
        self.visited.push(n);
        if !self.accepts(k, data, n) {
            return false;
        }
        if (!planar || is_valid_cap_face(k, face, self.axis))
            && is_valid_full_revolve_face(k, face, self.axis)
        {
            self.sweep = TAU;
            if !data.nodes[&n].flag {
                if let Some(node) = data.nodes.get_mut(&n) {
                    node.flag = true;
                }
                add_to_match(data, m, n);
                for x in neighbours(k, data, n) {
                    if !self.full_grow(k, data, x, m) {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// Starts a full revolve at data node `n`: `None` when the template refuses
    /// the face or the growth fails, otherwise the match, possibly empty.
    fn full_start(&mut self, k: &dyn Kernel, data: &mut FaceGraph, n: Id) -> Option<FaceGraph> {
        let face = face_of(data, n);
        let planar = surface_type(k, face) == 0;
        let mut m = FaceGraph::default();
        if !data.nodes[&n].flag || planar {
            self.visited.push(n);
            if !self.accepts(k, data, n) {
                return None;
            }
            if (!planar || is_valid_cap_face(k, face, self.axis))
                && is_valid_full_revolve_face(k, face, self.axis)
            {
                self.sweep = TAU;
                if !data.nodes[&n].flag {
                    if let Some(node) = data.nodes.get_mut(&n) {
                        node.flag = true;
                    }
                    add_to_match(data, &mut m, n);
                    for x in neighbours(k, data, n) {
                        if !self.full_grow(k, data, x, &mut m) {
                            return None;
                        }
                    }
                }
            }
        }
        Some(m)
    }

    /// Mode 0 of a full revolve: each data node whose face has an axis starts a
    /// search; the first that grows faces sweeping a full turn is the match.
    fn full_walk(&mut self, k: &dyn Kernel, data: &mut FaceGraph) -> Option<FaceGraph> {
        if data.nodes.is_empty() || self.template.nodes.len() != 1 {
            return None;
        }
        let ids: Vec<Id> = data.nodes.keys().copied().collect();
        for n in ids {
            let face = face_of(data, n);
            self.seed_face = None;
            self.axis = None;
            let Some(axis) = find_axis(k, face) else {
                continue;
            };
            self.axis = Some(axis);
            self.seed_face = Some(face);
            let Some(m) = self.full_start(k, data, n) else {
                continue;
            };
            if !m.nodes.is_empty() && (TAU - self.sweep).abs() <= 1e-6 {
                self.visited.push(n);
                self.last = Some(m.clone());
                return Some(m);
            }
        }
        None
    }

    /// Mode 1 of a full revolve: grows from the last axis face; data nodes are
    /// tried in order until one grows faces.
    fn full_first(&mut self, k: &dyn Kernel, data: &mut FaceGraph) -> Option<FaceGraph> {
        if data.nodes.is_empty() || self.template.nodes.len() != 1 {
            return None;
        }
        self.seed_face = None;
        self.axis = None;
        let (face, axis) = last_axis()?;
        self.seed_face = Some(face);
        self.axis = Some(axis);
        let ids: Vec<Id> = data.nodes.keys().copied().collect();
        for n in ids {
            let m = self.full_start(k, data, n)?;
            if !m.nodes.is_empty() {
                if (TAU - self.sweep).abs() <= 1e-6 {
                    self.last = Some(m.clone());
                    return Some(m);
                }
                return None;
            }
        }
        None
    }

    /// Gathers the faces of match `m` and measures their axis and sweep; the last
    /// curved face, or `None` when the faces do not measure as a revolve.
    fn prepare(&mut self, k: &dyn Kernel, m: &FaceGraph) -> Option<usize> {
        let mut planes = 0;
        let mut curved = None;
        for n in m.nodes.values() {
            let face = n.data.face.unwrap_or(usize::MAX);
            self.faces.push(face);
            if surface_type(k, face) == 0 {
                planes += 1;
            } else {
                curved = Some(face);
            }
        }
        let curved = curved?;
        if planes == m.nodes.len() {
            return None;
        }
        self.axis = create_axis_line(k, curved);
        self.axis?;
        if self.too_many_tangent_edges(k) {
            return None;
        }
        let mut sweep = self.sweep;
        let mut edge = self.edge;
        let measured = sweep_angle_from_faces(k, &self.faces, self.axis, &mut sweep, &mut edge);
        self.sweep = sweep;
        self.edge = edge;
        if !measured {
            return None;
        }
        self.on_curved_face = self
            .faces
            .iter()
            .any(|f| k.face_edges(*f).into_iter().any(|e| curve_type(k, e) == 6));
        Some(curved)
    }

    /// Whether a gathered face has more than one tangent edge of a known curve that
    /// is not a revolve edge.
    fn too_many_tangent_edges(&self, k: &dyn Kernel) -> bool {
        self.faces.iter().any(|f| {
            k.face_edges(*f)
                .into_iter()
                .filter(|e| {
                    curve_type(k, *e) != 7
                        && !is_revolve_edge(k, *e, self.axis)
                        && k.is_edge_tangent(*e)
                })
                .count()
                > 1
        })
    }

    /// Whether planar face `face` counts as exterior: every concave circular edge
    /// leads to an exterior face, through planes in turn.
    fn plane_exterior(k: &dyn Kernel, face: usize) -> bool {
        for e in k.face_edges(face) {
            let c = curve_type(k, e);
            if !(c == 2 || c == 3) || !k.is_edge_concave(e) {
                continue;
            }
            let exterior = next_face(k, e, face).is_some_and(|f| {
                if surface_type(k, f) == 0 {
                    Self::plane_exterior(k, f)
                } else {
                    is_exterior_face(k, f)
                }
            });
            if !exterior {
                return false;
            }
        }
        true
    }

    /// The operation the gathered faces give: with one curved face, a cut when it
    /// is interior; otherwise a join when any curved face is exterior, else a cut.
    fn measure_operation(&self, k: &dyn Kernel) -> i32 {
        let curved: Vec<usize> = self
            .faces
            .iter()
            .copied()
            .filter(|f| surface_type(k, *f) != 0)
            .collect();
        if curved.len() == 1 {
            let f = curved[0];
            let exterior = if surface_type(k, f) == 0 {
                Self::plane_exterior(k, f)
            } else {
                is_exterior_face(k, f)
            };
            return i32::from(!exterior);
        }
        if curved.iter().any(|f| is_exterior_face(k, *f)) {
            0
        } else {
            1
        }
    }

    /// Sets the operation of `f` from the gathered faces and the role of the
    /// match's first node: a role-0 node takes the measured operation, a join role
    /// needs a join and a cut role a cut.
    fn set_operation(&mut self, k: &dyn Kernel, m: &FaceGraph, f: &mut FeatureRevolve) -> bool {
        let Some(first) = m.nodes.values().next() else {
            return false;
        };
        self.operation = self.measure_operation(k);
        match first.data.role {
            0 => {
                f.operation = self.operation;
                true
            }
            seed_roles::JOIN if self.operation == 0 => {
                f.operation = 0;
                true
            }
            seed_roles::CUT if self.operation == 1 => {
                f.operation = 1;
                true
            }
            _ => false,
        }
    }

    /// Drops the gathered cap planes whose outer loops meet a face outside the
    /// gathered faces.
    fn prune_caps(&mut self, k: &dyn Kernel) {
        let mut kept = Vec::new();
        'faces: for &f in &self.faces {
            if is_cap_plane(k, f, self.axis) {
                for lp in k.face_loops(f) {
                    if !k.loop_is_external(lp) {
                        continue;
                    }
                    for e in k.loop_edges(lp) {
                        let faces = k.edge_faces(e);
                        let other = if faces.first() == Some(&f) {
                            faces.get(1)
                        } else {
                            faces.first()
                        };
                        if !other.is_some_and(|o| self.faces.contains(o)) {
                            continue 'faces;
                        }
                    }
                }
            }
            kept.push(f);
        }
        self.faces = kept;
    }

    /// For a cut, drops the side planes next to the first gathered face across a
    /// curved neighbour; false when a side-plane edge of a known curve is not
    /// two-sided.
    fn prune_sides(&mut self, k: &dyn Kernel) -> bool {
        if self.operation != 1 {
            return true;
        }
        let mut kept = Vec::new();
        'planes: for &p in &self.side_planes {
            for e in k.face_edges(p) {
                if curve_type(k, e) == 7 {
                    continue;
                }
                if k.edge_faces(e).len() != 2 {
                    return false;
                }
                let Some(n) = next_face(k, e, p) else {
                    continue;
                };
                if surface_type(k, n) == 0 {
                    continue;
                }
                if self
                    .faces
                    .iter()
                    .position(|f| *f == n)
                    .unwrap_or(self.faces.len())
                    == 0
                {
                    continue 'planes;
                }
            }
            kept.push(p);
        }
        self.side_planes = kept;
        true
    }

    /// Measures match `m` as a revolve.
    pub fn build(&mut self, k: &dyn Kernel, m: &FaceGraph) -> Option<FeatureRevolve> {
        if m.nodes.is_empty() {
            return None;
        }
        self.prepare(k, m)?;
        let mut f = FeatureRevolve::new();
        f.sweep_angle = self.sweep;
        f.axis = self.axis;
        if !self.set_operation(k, m, &mut f) {
            return None;
        }
        self.prune_caps(k);
        if self.kind == RevolveKind::Angle {
            if !self.prune_sides(k) {
                return None;
            }
        } else {
            f.full_revolution = true;
        }
        let role = 203 + i32::from(self.operation == 1);
        for face in &self.faces {
            f.base.add_face(*face, role);
        }
        if self.kind == RevolveKind::Angle {
            for face in &self.side_planes {
                f.base.add_face(*face, 201);
            }
        }
        f.on_curved_face = self.on_curved_face;
        Some(f)
    }
}

/// Sets the visited flag of the data nodes whose ids are in `ids`.
fn set_flags(data: &mut FaceGraph, ids: &[Id], flag: bool) {
    for n in data.nodes.values_mut() {
        if ids.contains(&n.id) {
            n.flag = flag;
        }
    }
}

/// The revolve finder.
#[derive(Clone, Debug, PartialEq)]
pub struct FeatureRevolveFinder {
    /// The role the seed growth looks for.
    pub role: i32,
    /// The axis of the seed face, found once.
    pub axis: Option<Line>,
    /// The faces the seed growth reached.
    pub visited: Vec<usize>,
}

impl Default for FeatureRevolveFinder {
    fn default() -> Self {
        Self::new()
    }
}

/// The face across a two-sided edge from `face`: the first face unless it is
/// `face`, else the second.
fn across(faces: &[usize], face: usize) -> Option<usize> {
    match faces.first() {
        Some(f) if *f != face => Some(*f),
        _ => faces.get(1).copied(),
    }
}

impl FeatureRevolveFinder {
    /// A finder looking for a join, with no axis.
    #[must_use]
    pub fn new() -> Self {
        Self {
            role: seed_roles::JOIN,
            axis: None,
            visited: Vec::new(),
        }
    }

    /// Adds the faces a revolve search starts from: `face`, then the faces reached
    /// across its two-sided edges of known curves that turn about the axis. False
    /// when there is no axis or a protected face is reached.
    pub fn seed(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        face: usize,
        out: &mut Vec<usize>,
    ) -> bool {
        self.visited.clear();
        if self.axis.is_none() {
            match find_axis(k, face) {
                Some(axis) => self.axis = Some(axis),
                None => return false,
            }
        }
        out.push(face);
        self.visited.push(face);
        for e in k.face_edges(face) {
            let faces = k.edge_faces(e);
            if faces.len() == 2
                && curve_type(k, e) < 4
                && !self.grow(k, m, across(&faces, face), out)
            {
                return false;
            }
        }
        true
    }

    /// Grows the seed over `face` and on across its edges: coaxial cylinders,
    /// cones, tori and spheres, and cap or side planes that may join. False for a
    /// missing or protected face; a cut search passes over exterior curved faces.
    fn grow(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        face: Option<usize>,
        out: &mut Vec<usize>,
    ) -> bool {
        let Some(face) = face else {
            return false;
        };
        if self.visited.contains(&face) {
            return true;
        }
        self.visited.push(face);
        if m.is_in_non_removed_faces(face) {
            return false;
        }
        let s = surface_type(k, face);
        if s == 7 || (self.role == seed_roles::CUT && s != 0 && is_exterior_face(k, face)) {
            return true;
        }
        let circles_only = match s {
            1 | 3 => false,
            5 | 6 => true,
            0 => {
                let cap = is_cap_plane(k, face, self.axis);
                let side = is_valid_side_plane(k, face, self.axis);
                if (!cap && !side) || !plane_may_join(k, face, self.axis) {
                    return true;
                }
                out.push(face);
                return self.grow_across(k, m, face, false, out);
            }
            _ => return true,
        };
        let Some(axis) = create_axis_line(k, face) else {
            return true;
        };
        if !two_lines_coaxis(Some(axis), self.axis) {
            return true;
        }
        out.push(face);
        self.grow_across(k, m, face, circles_only, out)
    }

    /// Grows on across the two-sided edges of `face`: circles and arcs only, or any
    /// straight or circular edge.
    fn grow_across(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        face: usize,
        circles_only: bool,
        out: &mut Vec<usize>,
    ) -> bool {
        for e in k.face_edges(face) {
            let faces = k.edge_faces(e);
            if faces.len() != 2 {
                continue;
            }
            let c = curve_type(k, e);
            let follows = if circles_only {
                c == 2 || c == 3
            } else {
                c <= 3
            };
            if follows && !self.grow(k, m, across(&faces, face), out) {
                return false;
            }
        }
        true
    }

    /// One search with a fresh pattern of `kind` in `mode`; a measured match is
    /// added to `out`. In mode 0 a match that does not measure is held while the
    /// search runs again for another. A full revolve reports only a match it
    /// measured itself.
    fn run(
        k: &dyn Kernel,
        kind: RevolveKind,
        data: &mut FaceGraph,
        mode: i32,
        out: &mut Vec<FeatureRevolve>,
    ) -> bool {
        let mut p = PatternRevolve::new(kind);
        let found = p.find(k, data, mode);
        let mut held = false;
        if let Some(m) = &found {
            if mode == 0 {
                set_flags(data, &p.visited, false);
                let ids: Vec<Id> = m.nodes.keys().copied().collect();
                set_flags(data, &ids, true);
            }
            if let Some(f) = p.build(k, m) {
                out.push(f);
                return true;
            }
            held = true;
        }
        if mode != 0 {
            return false;
        }
        set_flags(data, &p.visited, false);
        let mut result = false;
        if held && let Some(m) = found {
            let ids: Vec<Id> = m.nodes.keys().copied().collect();
            set_flags(data, &ids, true);
            let again = Self::run(k, kind, data, 0, out);
            if kind == RevolveKind::Angle {
                result = again;
            }
            set_flags(data, &ids, false);
        }
        result
    }

    /// Finds one revolve in `data`. Mode 0 tries a revolve by angle, then a full
    /// revolve, and reports whether `out` holds any feature; mode 1 does the same
    /// from the last axis face, clearing the data's marks before the full search.
    pub fn find(
        &self,
        k: &dyn Kernel,
        data: &mut FaceGraph,
        mode: i32,
        out: &mut Vec<FeatureRevolve>,
    ) -> bool {
        match mode {
            0 => {
                if !Self::run(k, RevolveKind::Angle, data, 0, out) {
                    Self::run(k, RevolveKind::Full, data, 0, out);
                }
                !out.is_empty()
            }
            1 => {
                if Self::run(k, RevolveKind::Angle, data, 1, out) {
                    return true;
                }
                data.reset();
                Self::run(k, RevolveKind::Full, data, 1, out)
            }
            _ => false,
        }
    }

    /// The revolve that stands in for a feature with `faces`: the seed grown from
    /// its first face, as a join and then as a cut, must reach more faces than the
    /// feature has, and must measure as exactly one revolve with more faces too.
    pub fn substitute(
        &mut self,
        k: &dyn Kernel,
        m: &FrFeatureManager,
        faces: &[usize],
    ) -> Option<FeatureRevolve> {
        let first = *faces.first()?;
        let mut seeds = Vec::new();
        self.role = seed_roles::JOIN;
        if !self.seed(k, m, first, &mut seeds) {
            self.role = seed_roles::CUT;
            if !self.seed(k, m, first, &mut seeds) {
                return None;
            }
        }
        if seeds.len() <= faces.len() {
            return None;
        }
        let mut g = load(k, &seeds)?;
        let mut out = Vec::new();
        if !self.find(k, &mut g, 1, &mut out) || out.len() != 1 {
            return None;
        }
        let f = out.pop()?;
        (f.base.faces.len() > faces.len()).then_some(f)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::recognition_geometry::{ConeInfo, EllipseParameters};
    use crate::recognition_testkit::{TEdge, TableKernel};

    /// A circle of radius 0.5 at height `z` on the z axis.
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

    /// A round pin of radius 0.5 standing 2 high on a plate: the plate's top, the
    /// pin's wall and the pin's top.
    fn pin() -> (TableKernel, usize, usize, usize) {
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
        let foot = circle(&mut k, 0.0, false);
        let crown = circle(&mut k, 2.0, true);
        let plate = k.face(0, &sides);
        let inner = k.add_loop(plate, false, &[foot]);
        k.faces[plate].loops.push(inner);
        k.faces[plate].normal = [0.0, 0.0, 1.0];
        let wall = k.face(1, &[foot, crown]);
        k.faces[wall].cone = Some(ConeInfo {
            base: [0.0, 0.0, 0.0],
            axis: [0.0, 0.0, 1.0],
            major_axis: [0.5, 0.0, 0.0],
            cosine: 1.0,
            ratio: 1.0,
            ..ConeInfo::default()
        });
        k.faces[wall].point = [0.5, 0.0, 1.0];
        k.faces[wall].normal = [1.0, 0.0, 0.0];
        let top = k.face(0, &[crown]);
        k.faces[top].normal = [0.0, 0.0, 1.0];
        k.faces[top].point = [0.0, 0.0, 2.0];
        (k, plate, wall, top)
    }

    #[test]
    fn a_pin_is_found_as_a_full_join_revolve() {
        let (k, _, wall, top) = pin();
        let mut data = load(&k, &[wall, top]).expect("graph");
        let mut out = Vec::new();
        assert!(FeatureRevolveFinder::new().find(&k, &mut data, 0, &mut out));
        assert_eq!(out.len(), 1);
        let f = &out[0];
        assert!(f.full_revolution);
        assert_eq!(f.operation, 0);
        assert_eq!(f.base.faces, vec![wall, top]);
        assert_eq!(f.base.face_roles[&wall], 203);
        assert_eq!(f.base.face_roles[&top], 203);
    }

    #[test]
    fn the_seed_takes_cap_planes_and_stops_at_a_protected_face() {
        let (k, plate, wall, top) = pin();
        let mut m = FrFeatureManager::default();
        let mut seeds = Vec::new();
        assert!(FeatureRevolveFinder::new().seed(&k, &m, wall, &mut seeds));
        assert_eq!(seeds, vec![wall, plate, top]);
        m.add_non_removed_face(top);
        let mut seeds = Vec::new();
        assert!(!FeatureRevolveFinder::new().seed(&k, &m, wall, &mut seeds));
    }

    #[test]
    fn a_feature_on_the_pin_wall_gives_way_to_the_pin_revolve() {
        let (k, _, wall, top) = pin();
        let m = FrFeatureManager::default();
        let f = FeatureRevolveFinder::new()
            .substitute(&k, &m, &[wall])
            .expect("a revolve");
        assert!(f.base.faces.contains(&wall) && f.base.faces.contains(&top));
        assert!(
            FeatureRevolveFinder::new()
                .substitute(&k, &m, &[wall, top, 0])
                .is_none()
        );
    }
}
