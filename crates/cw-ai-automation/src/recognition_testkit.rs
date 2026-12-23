//! A table-driven kernel for the recogniser's tests.

use std::collections::HashMap;

use crate::recognition_geometry::{ConeInfo, EllipseParameters, Kernel, TorusInfo, V3};

/// A face of the table kernel.
#[derive(Clone, Debug, Default)]
pub struct TFace {
    pub surface: i32,
    pub loops: Vec<usize>,
    pub normal: V3,
    pub point: V3,
    pub area: f64,
    pub cone: Option<ConeInfo>,
    pub torus: Option<TorusInfo>,
    pub sphere: (V3, f64),
    /// The box the face fills, for position tests; none means every point is on it.
    pub extent: Option<(V3, V3)>,
}

/// A loop of the table kernel.
#[derive(Clone, Debug, Default)]
pub struct TLoop {
    pub face: usize,
    pub external: bool,
    pub edges: Vec<usize>,
}

/// An edge of the table kernel: curve kind 0 line, 1 circle, 2 ellipse, 3 intcurve,
/// 4 other.
#[derive(Clone, Debug, Default)]
pub struct TEdge {
    pub curve: i32,
    pub closed: bool,
    pub concave: bool,
    pub convex: bool,
    pub tangent: bool,
    pub start: V3,
    pub end: V3,
    pub length: f64,
    pub ellipse: EllipseParameters,
    pub sweep: f64,
    pub coedge_loop: Option<usize>,
    pub partner_loop: Option<usize>,
}

/// The table kernel.
#[derive(Clone, Debug, Default)]
pub struct TableKernel {
    pub faces: Vec<TFace>,
    pub loops: Vec<TLoop>,
    pub edges: Vec<TEdge>,
    pub normals_at: HashMap<usize, V3>,
    pub fillet_radii: HashMap<usize, f64>,
}

impl TableKernel {
    /// The edge `step` places from `edge` around the partner loop of `edge`.
    fn partner_neighbour(&self, edge: usize, step: isize) -> Option<usize> {
        let lp = self.edges.get(edge)?.partner_loop?;
        let edges = &self.loops[lp].edges;
        let i = edges.iter().position(|e| *e == edge)?;
        let n = isize::try_from(edges.len()).ok()?;
        let j = (isize::try_from(i).ok()? + step).rem_euclid(n);
        edges.get(usize::try_from(j).ok()?).copied()
    }

    /// Adds a face with one outer loop over `edges` and returns its index; the edges
    /// get the loop as coedge loop, or as partner loop when they already have one.
    pub fn face(&mut self, surface: i32, edges: &[usize]) -> usize {
        let f = self.faces.len();
        let l = self.add_loop(f, true, edges);
        self.faces.push(TFace {
            surface,
            loops: vec![l],
            ..TFace::default()
        });
        f
    }

    /// Adds a loop to face `f` (pushed later or now) and links its edges.
    pub fn add_loop(&mut self, f: usize, external: bool, edges: &[usize]) -> usize {
        let l = self.loops.len();
        self.loops.push(TLoop {
            face: f,
            external,
            edges: edges.to_vec(),
        });
        for e in edges {
            let edge = &mut self.edges[*e];
            if edge.coedge_loop.is_none() {
                edge.coedge_loop = Some(l);
            } else {
                edge.partner_loop = Some(l);
            }
        }
        l
    }

    /// Adds an edge and returns its index.
    pub fn edge(&mut self, edge: TEdge) -> usize {
        self.edges.push(edge);
        self.edges.len() - 1
    }

    /// A straight edge between two points.
    pub fn line(&mut self, start: V3, end: V3) -> usize {
        let d = [end[0] - start[0], end[1] - start[1], end[2] - start[2]];
        self.edge(TEdge {
            curve: 0,
            start,
            end,
            length: (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt(),
            ..TEdge::default()
        })
    }
}

impl TableKernel {
    /// The vertices: the distinct edge end positions, in edge order.
    fn vertex_table(&self) -> Vec<V3> {
        let mut out: Vec<V3> = Vec::new();
        for e in &self.edges {
            for p in [e.start, e.end] {
                if !out.iter().any(|q| same_point(*q, p)) {
                    out.push(p);
                }
            }
        }
        out
    }

    /// The vertex at a position.
    fn vertex_at(&self, p: V3) -> usize {
        self.vertex_table()
            .iter()
            .position(|q| same_point(*q, p))
            .unwrap_or(usize::MAX)
    }
}

/// Whether two table positions are the same vertex.
fn same_point(a: V3, b: V3) -> bool {
    (0..3).all(|i| (a[i] - b[i]).abs() <= 1e-9)
}

impl Kernel for TableKernel {
    fn face_edges(&self, face: usize) -> Vec<usize> {
        self.faces[face]
            .loops
            .iter()
            .flat_map(|l| self.loops[*l].edges.clone())
            .collect()
    }
    fn face_loops(&self, face: usize) -> Vec<usize> {
        self.faces[face].loops.clone()
    }
    fn loop_is_external(&self, lp: usize) -> bool {
        self.loops[lp].external
    }
    fn loop_edges(&self, lp: usize) -> Vec<usize> {
        self.loops[lp].edges.clone()
    }
    fn loop_face(&self, lp: usize) -> usize {
        self.loops[lp].face
    }
    fn edge_coedge_loop(&self, edge: usize) -> Option<usize> {
        self.edges[edge].coedge_loop
    }
    fn edge_partner_loop(&self, edge: usize) -> Option<usize> {
        self.edges[edge].partner_loop
    }
    fn edge_faces(&self, edge: usize) -> Vec<usize> {
        let e = &self.edges[edge];
        [e.coedge_loop, e.partner_loop]
            .into_iter()
            .flatten()
            .map(|l| self.loops[l].face)
            .collect()
    }
    fn is_face_planar(&self, face: usize) -> bool {
        self.faces[face].surface == 0
    }
    fn is_face_cylindrical(&self, face: usize) -> bool {
        self.faces[face].surface == 1
    }
    fn is_face_elliptical_cylindrical(&self, face: usize) -> bool {
        self.faces[face].surface == 2
    }
    fn is_face_conical(&self, face: usize) -> bool {
        matches!(self.faces[face].surface, 1 | 3)
    }
    fn is_face_strongly_conical(&self, face: usize) -> bool {
        self.faces[face].surface == 3
    }
    fn is_face_strongly_elliptical_conical(&self, face: usize) -> bool {
        self.faces[face].surface == 4
    }
    fn is_face_spherical(&self, face: usize) -> bool {
        self.faces[face].surface == 6
    }
    fn is_face_toroidal(&self, face: usize) -> bool {
        self.faces[face].surface == 5
    }
    fn is_face_spline(&self, face: usize) -> bool {
        self.faces[face].surface == 7
    }
    fn is_edge_linear(&self, edge: usize) -> bool {
        self.edges[edge].curve == 0
    }
    fn is_edge_circular(&self, edge: usize) -> bool {
        self.edges[edge].curve == 1
    }
    fn is_edge_elliptical(&self, edge: usize) -> bool {
        self.edges[edge].curve == 2
    }
    fn is_edge_intcurve(&self, edge: usize) -> bool {
        self.edges[edge].curve == 3
    }
    fn is_edge_closed_curve(&self, edge: usize) -> bool {
        self.edges[edge].closed
    }
    fn is_edge_concave(&self, edge: usize) -> bool {
        self.edges[edge].concave
    }
    fn is_edge_convex(&self, edge: usize) -> bool {
        self.edges[edge].convex
    }
    fn is_edge_tangent(&self, edge: usize) -> bool {
        self.edges[edge].tangent
    }
    fn edge_start(&self, edge: usize) -> V3 {
        self.edges[edge].start
    }
    fn edge_end(&self, edge: usize) -> V3 {
        self.edges[edge].end
    }
    fn edge_length(&self, edge: usize) -> f64 {
        self.edges[edge].length
    }
    fn edge_middle_position(&self, edge: usize) -> Option<V3> {
        let e = &self.edges[edge];
        Some([
            (e.start[0] + e.end[0]) / 2.0,
            (e.start[1] + e.end[1]) / 2.0,
            (e.start[2] + e.end[2]) / 2.0,
        ])
    }
    fn ellipse_parameters(&self, edge: usize) -> EllipseParameters {
        self.edges[edge].ellipse
    }
    fn ellipse_arc_sweep_angle(&self, edge: usize) -> f64 {
        self.edges[edge].sweep
    }
    fn face_area(&self, face: usize, _tolerance: f64) -> f64 {
        self.faces[face].area
    }
    fn face_normal(&self, face: usize) -> V3 {
        self.faces[face].normal
    }
    fn face_normal_at(&self, face: usize, _point: V3) -> V3 {
        self.normals_at
            .get(&face)
            .copied()
            .unwrap_or(self.faces[face].normal)
    }
    fn face_point(&self, face: usize) -> V3 {
        self.faces[face].point
    }
    fn cone_info(&self, face: usize) -> Option<ConeInfo> {
        self.faces[face].cone
    }
    fn torus_info(&self, face: usize) -> Option<TorusInfo> {
        self.faces[face].torus
    }
    fn sphere_info(&self, face: usize) -> (V3, f64) {
        self.faces[face].sphere
    }
    fn check_position_on_face(&self, point: V3, face: usize) -> bool {
        self.face_point_distance(face, point) < 1e-6
    }
    fn face_vertices(&self, face: usize) -> Vec<usize> {
        let mut out = Vec::new();
        for e in self.face_edges(face) {
            for v in self.edge_vertices(e) {
                if !out.contains(&v) {
                    out.push(v);
                }
            }
        }
        out
    }
    fn edge_vertices(&self, edge: usize) -> Vec<usize> {
        let e = &self.edges[edge];
        let s = self.vertex_at(e.start);
        let t = self.vertex_at(e.end);
        if s == t { vec![s] } else { vec![s, t] }
    }
    fn vertex_position(&self, vertex: usize) -> V3 {
        self.vertex_table()[vertex]
    }
    fn vertex_faces(&self, vertex: usize) -> Vec<usize> {
        (0..self.faces.len())
            .filter(|f| {
                self.face_edges(*f)
                    .into_iter()
                    .any(|e| self.edge_vertices(e).contains(&vertex))
            })
            .collect()
    }
    fn edge_partner_next_edge(&self, edge: usize) -> Option<usize> {
        self.partner_neighbour(edge, 1)
    }
    fn edge_partner_previous_edge(&self, edge: usize) -> Option<usize> {
        self.partner_neighbour(edge, -1)
    }
    fn fillet_radius(&self, faces: &[usize]) -> HashMap<usize, f64> {
        faces
            .iter()
            .filter_map(|f| self.fillet_radii.get(f).map(|r| (*f, *r)))
            .collect()
    }
    fn vertex_edges(&self, vertex: usize) -> Vec<usize> {
        (0..self.edges.len())
            .filter(|e| self.edge_vertices(*e).contains(&vertex))
            .collect()
    }
    fn edge_face_distance(&self, edge: usize, face: usize) -> f64 {
        let e = &self.edges[edge];
        let mid = [
            (e.start[0] + e.end[0]) / 2.0,
            (e.start[1] + e.end[1]) / 2.0,
            (e.start[2] + e.end[2]) / 2.0,
        ];
        [e.start, e.end, mid]
            .iter()
            .map(|p| self.face_point_distance(face, *p))
            .fold(f64::INFINITY, f64::min)
    }
    fn face_point_distance(&self, face: usize, point: V3) -> f64 {
        let Some((lo, hi)) = self.faces[face].extent else {
            return 0.0;
        };
        let mut sq = 0.0;
        for i in 0..3 {
            let d = (lo[i] - point[i]).max(point[i] - hi[i]).max(0.0);
            sq += d * d;
        }
        f64::sqrt(sq)
    }
    fn edge_point_distance(&self, edge: usize, point: V3) -> f64 {
        let e = &self.edges[edge];
        let d = [
            e.end[0] - e.start[0],
            e.end[1] - e.start[1],
            e.end[2] - e.start[2],
        ];
        let w = [
            point[0] - e.start[0],
            point[1] - e.start[1],
            point[2] - e.start[2],
        ];
        let dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        let t = if dd > 0.0 {
            ((w[0] * d[0] + w[1] * d[1] + w[2] * d[2]) / dd).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let q = [w[0] - t * d[0], w[1] - t * d[1], w[2] - t * d[2]];
        (q[0] * q[0] + q[1] * q[1] + q[2] * q[2]).sqrt()
    }
    fn entity_extrema(&self, edge: usize, direction: V3) -> V3 {
        let e = &self.edges[edge];
        let d = |p: V3| p[0] * direction[0] + p[1] * direction[1] + p[2] * direction[2];
        if e.curve == 1 {
            let p = e.ellipse;
            let n = p.normal;
            let along = d(n);
            let inplane = [
                direction[0] - along * n[0],
                direction[1] - along * n[1],
                direction[2] - along * n[2],
            ];
            let l = d(inplane).sqrt();
            let r = (p.major_axis[0].powi(2) + p.major_axis[1].powi(2) + p.major_axis[2].powi(2))
                .sqrt();
            if l <= 1e-12 {
                return p.centre;
            }
            return [
                p.centre[0] + r * inplane[0] / l,
                p.centre[1] + r * inplane[1] / l,
                p.centre[2] + r * inplane[2] / l,
            ];
        }
        if d(e.end) > d(e.start) {
            e.end
        } else {
            e.start
        }
    }
}
