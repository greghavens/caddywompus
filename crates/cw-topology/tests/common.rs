//! Shared helpers for the cw-topology integration tests.
#![allow(dead_code)] // each test file uses a subset of the helpers

use cw_geom::{Circle3D, Curve3D, Cylinder, Line3D, Plane, Sphere, Surface};
use cw_math::{Point3, Vector3};
use cw_topology::{
    Body, BodyId, CoEdge, CoEdgeId, Edge, EdgeId, Face, FaceId, Loop, LoopId, Lump, LumpId, Shell,
    ShellId, Topology, TopologyParts, Vertex, VertexId,
};

pub fn p3(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

pub fn v3(x: f64, y: f64, z: f64) -> Vector3 {
    Vector3::new(x, y, z)
}

/// A line segment curve between two distinct points.
pub fn line(a: Point3, b: Point3) -> Curve3D {
    Curve3D::Line(Line3D::create(a, b).unwrap())
}

/// The z = 0 plane.
pub fn unit_z_plane() -> Surface {
    Surface::Plane(Plane::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0)).unwrap())
}

/// The unit cylinder about the z axis through the origin.
pub fn unit_cylinder() -> Surface {
    Surface::Cylinder(Cylinder::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap())
}

/// The unit sphere at the origin.
pub fn unit_sphere() -> Surface {
    Surface::Sphere(Sphere::create(p3(0.0, 0.0, 0.0), 1.0).unwrap())
}

/// A closed circular edge curve of radius 1 in the z = 0 plane about the z axis.
pub fn unit_circle() -> Curve3D {
    Curve3D::Circle(Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap())
}

/// The unit box `[0, 1]³` built through the validating constructors: 8 vertices,
/// 12 edges, 6 planar faces with consistently oriented loops, one closed shell.
///
/// Edge order: e0..e3 the bottom square (v0→v1→v2→v3→v0), e4..e7 the top square
/// (v4→v5→v6→v7→v4), e8..e11 the verticals v0→v4, v1→v5, v2→v6, v3→v7.
/// Face order: bottom, front, right, top, back, left. The loops traverse the
/// edges so that every shared edge runs in opposite directions on its two
/// faces (a consistently oriented closed shell). Every plane normal points
/// into the box, so each loop runs anticlockwise about its face normal and
/// classifies as the face's outer loop.
#[derive(Debug)]
pub struct BoxModel {
    /// The topology.
    pub topo: Topology,
    /// The body.
    pub body: BodyId,
    /// The edges, in the order above.
    pub edges: Vec<EdgeId>,
    /// The faces, in the order above.
    pub faces: Vec<FaceId>,
}

pub fn build_box() -> BoxModel {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();

    let pts = [
        p3(0.0, 0.0, 0.0),
        p3(1.0, 0.0, 0.0),
        p3(1.0, 1.0, 0.0),
        p3(0.0, 1.0, 0.0),
        p3(0.0, 0.0, 1.0),
        p3(1.0, 0.0, 1.0),
        p3(1.0, 1.0, 1.0),
        p3(0.0, 1.0, 1.0),
    ];
    let v: Vec<VertexId> = pts.iter().map(|p| topo.add_vertex(*p)).collect();

    let segments = [
        (0, 1),
        (1, 2),
        (2, 3),
        (3, 0),
        (4, 5),
        (5, 6),
        (6, 7),
        (7, 4),
        (0, 4),
        (1, 5),
        (2, 6),
        (3, 7),
    ];
    let mut edges = Vec::new();
    for &(a, b) in &segments {
        edges.push(topo.add_edge(line(pts[a], pts[b]), v[a], v[b]).unwrap());
    }

    // (plane origin, plane axis, loop spec: edge index and whether the
    // co-edge is forward). Each origin places its plane on the face: the
    // bottom/front/left faces lie on planes through the origin, the
    // right/top/back faces on the planes through (1,0,0), (0,0,1) and
    // (0,1,0).
    type FaceSpec = (Point3, Vector3, &'static [(usize, bool)]);
    let x = v3(1.0, 0.0, 0.0);
    let y = v3(0.0, 1.0, 0.0);
    let z = v3(0.0, 0.0, 1.0);
    let face_specs: [FaceSpec; 6] = [
        (
            p3(0.0, 0.0, 0.0),
            z,
            &[(0, true), (1, true), (2, true), (3, true)],
        ), // bottom
        (
            p3(0.0, 0.0, 0.0),
            y,
            &[(0, false), (8, true), (4, true), (9, false)],
        ), // front
        (
            p3(1.0, 0.0, 0.0),
            -x,
            &[(9, true), (5, true), (10, false), (1, false)],
        ), // right
        (
            p3(0.0, 0.0, 1.0),
            -z,
            &[(5, false), (4, false), (7, false), (6, false)],
        ), // top
        (
            p3(0.0, 1.0, 0.0),
            -y,
            &[(2, false), (10, true), (6, true), (11, false)],
        ), // back
        (
            p3(0.0, 0.0, 0.0),
            x,
            &[(3, false), (11, true), (7, true), (8, false)],
        ), // left
    ];
    let mut faces = Vec::new();
    for (origin, axis, spec) in face_specs {
        let surface = Surface::Plane(Plane::create(origin, axis).unwrap());
        let face = topo.add_face(surface, shell).unwrap();
        let loop_id = topo.add_loop(face).unwrap();
        for &(e, forward) in spec {
            topo.add_coedge(edges[e], loop_id, forward).unwrap();
        }
        faces.push(face);
    }

    BoxModel {
        topo,
        body,
        edges,
        faces,
    }
}

/// An empty single-face plate on the z = 0 plane with an outer square loop
/// (0,0)-(4,0)-(4,4)-(0,4), counter-clockwise seen from +Z, and one inner loop
/// built from the given segments, each co-edge forward. Returns the topology
/// and the two loop ids.
pub fn plate_with_hole(inner_segments: &[[Point3; 2]]) -> (Topology, LoopId, LoopId) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_z_plane(), shell).unwrap();
    let outer_loop = topo.add_loop(face).unwrap();
    let inner_loop = topo.add_loop(face).unwrap();

    let o = [
        p3(0.0, 0.0, 0.0),
        p3(4.0, 0.0, 0.0),
        p3(4.0, 4.0, 0.0),
        p3(0.0, 4.0, 0.0),
    ];
    let mut ov = Vec::new();
    for pt in o {
        ov.push(topo.add_vertex(pt));
    }
    for i in 0..4 {
        let e = topo
            .add_edge(line(o[i], o[(i + 1) % 4]), ov[i], ov[(i + 1) % 4])
            .unwrap();
        topo.add_coedge(e, outer_loop, true).unwrap();
    }

    let mut inner_edges = Vec::new();
    // Junctions must share vertex IDs: reuse a vertex for coincident segment
    // endpoints so the inner loop is a proper chain.
    let mut inner_vertices: Vec<(Point3, VertexId)> = Vec::new();
    for seg in inner_segments {
        let va = vertex_at(&mut inner_vertices, &mut topo, seg[0]);
        let vb = vertex_at(&mut inner_vertices, &mut topo, seg[1]);
        let e = topo.add_edge(line(seg[0], seg[1]), va, vb).unwrap();
        inner_edges.push(e);
    }
    for e in inner_edges {
        topo.add_coedge(e, inner_loop, true).unwrap();
    }

    (topo, outer_loop, inner_loop)
}

/// The vertex at `point`, adding one when no earlier inner vertex sits at the
/// same point (exact coordinate equality).
fn vertex_at(
    existing: &mut Vec<(Point3, VertexId)>,
    topo: &mut Topology,
    point: Point3,
) -> VertexId {
    if let Some(&(_, id)) = existing.iter().find(|&&(p, _)| p == point) {
        return id;
    }
    let id = topo.add_vertex(point);
    existing.push((point, id));
    id
}

/// Builds `TopologyParts` directly (the shape a file reader produces), with
/// every collection filled from the given raw data. Indices are used as given,
/// so dangling references are possible.
#[allow(clippy::type_complexity, clippy::too_many_arguments)]
pub fn parts_from(
    vertices: &[Point3],
    edges: &[Curve3D],
    coedges: &[(u32, u32, bool)],
    loops: &[(u32, Vec<u32>)],
    faces: &[(u32, Surface, Vec<u32>)],
    shells: &[(Vec<u32>, u32, bool)],
    lumps: &[(Vec<u32>, u32)],
    bodies: &[Vec<u32>],
) -> TopologyParts {
    TopologyParts {
        vertices: vertices.iter().map(|p| Vertex::new(*p)).collect(),
        edges: edges
            .iter()
            .map(|c| Edge {
                curve: Some(c.clone()),
                start: VertexId::new(0),
                end: VertexId::new(0),
                reversed: false,
                range: None,
                coedge: None,
                convexity: cw_topology::convexity::EdgeConvexity::Unknown,
                tolerance: None,
                stored_parameters: None,
                stored_discontinuities: None,
            })
            .collect(),
        coedges: coedges
            .iter()
            .map(|(e, l, f)| CoEdge::in_loop_of(EdgeId::new(*e), LoopId::new(*l), *f))
            .collect(),
        loops: loops
            .iter()
            .map(|(f, cs)| Loop {
                face: FaceId::new(*f),
                coedges: cs.iter().map(|c| CoEdgeId::new(*c)).collect(),
            })
            .collect(),
        faces: faces
            .iter()
            .map(|(s, surf, ls)| Face {
                surface: surf.clone(),
                shell: ShellId::new(*s),
                loops: ls.iter().map(|l| LoopId::new(*l)).collect(),
                stored_loop_order: Vec::new(),
                reversed: false,
                sides: if shells.get(*s as usize).is_some_and(|sh| sh.2) {
                    cw_topology::FaceSides::Single
                } else {
                    cw_topology::FaceSides::Sheet
                },
                stored_blend: None,
            })
            .collect(),
        shells: shells
            .iter()
            .map(|(fs, l, closed)| Shell {
                faces: fs.iter().map(|f| FaceId::new(*f)).collect(),
                wires: Vec::new(),
                lump: LumpId::new(*l),
                closed: *closed,
                void: false,
            })
            .collect(),
        lumps: lumps
            .iter()
            .map(|(ss, b)| Lump {
                shells: ss.iter().map(|s| ShellId::new(*s)).collect(),
                body: BodyId::new(*b),
            })
            .collect(),
        wires: Vec::new(),
        bodies: bodies
            .iter()
            .map(|ls| Body {
                lumps: ls.iter().map(|l| LumpId::new(*l)).collect(),
                wires: Vec::new(),
            })
            .collect(),
    }
}

/// Planar faces fanned around the edge (0,0,0)→(1,0,0): one face per entry,
/// in insertion order, each the unit square between the x axis and the
/// direction (0, cos a, sin a) for its angle `a`. The face uses the shared
/// edge forward or opposed as given; its plane normal is chosen so its loop
/// runs anticlockwise about it, so every face's direction into its face at
/// the edge is (0, cos a, sin a). The shell is open and every face
/// single-sided. Returns the topology, the shared edge and the shared
/// edge's co-edges in insertion order.
pub fn half_plane_fan(faces: &[(f64, bool)]) -> (Topology, EdgeId, Vec<CoEdgeId>) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let a = p3(0.0, 0.0, 0.0);
    let b = p3(1.0, 0.0, 0.0);
    let va = topo.add_vertex(a);
    let vb = topo.add_vertex(b);
    let shared = topo.add_edge(line(a, b), va, vb).unwrap();
    let mut uses = Vec::new();
    for &(angle, forward) in faces {
        let d = v3(0.0, angle.cos(), angle.sin());
        let (c, e) = (b + d, a + d);
        let vc = topo.add_vertex(c);
        let ve = topo.add_vertex(e);
        let bc = topo.add_edge(line(b, c), vb, vc).unwrap();
        let ce = topo.add_edge(line(c, e), vc, ve).unwrap();
        let ea = topo.add_edge(line(e, a), ve, va).unwrap();
        // forward: a→b→c→e, anticlockwise about x × d; opposed: the same
        // square run b→a→e→c, anticlockwise about d × x
        let normal = if forward {
            v3(1.0, 0.0, 0.0).cross(d)
        } else {
            d.cross(v3(1.0, 0.0, 0.0))
        };
        let face = topo
            .add_face(Surface::Plane(Plane::create(a, normal).unwrap()), shell)
            .unwrap();
        topo.set_face_sides(face, cw_topology::FaceSides::Single)
            .unwrap();
        let loop_id = topo.add_loop(face).unwrap();
        if forward {
            uses.push(topo.add_coedge(shared, loop_id, true).unwrap());
            topo.add_coedge(bc, loop_id, true).unwrap();
            topo.add_coedge(ce, loop_id, true).unwrap();
            topo.add_coedge(ea, loop_id, true).unwrap();
        } else {
            uses.push(topo.add_coedge(shared, loop_id, false).unwrap());
            topo.add_coedge(ea, loop_id, false).unwrap();
            topo.add_coedge(ce, loop_id, false).unwrap();
            topo.add_coedge(bc, loop_id, false).unwrap();
        }
    }
    (topo, shared, uses)
}
