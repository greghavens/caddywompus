//! Periodic faces and degenerate (pole) edges.
//!
//! The crate's seam model: a face on a periodic
//! surface carries one loop that runs the seam edge twice in opposite
//! directions, plus the closed rim circles (see `UNCERTAIN.md`).

mod common;

use common::{line, p3, unit_cylinder, unit_sphere, unit_z_plane, v3};
use cw_geom::{Circle3D, Curve3D, NurbsSurface, NurbsSurfaceProperties, Plane, Surface, Torus};
use cw_topology::{EdgeId, Topology, TopologyError, VertexId, validity};

/// A cylindrical face with a seam, built through the constructors: the seam
/// edge (1,0,0)→(1,0,1) on the unit cylinder about z, two closed rim circles
/// at z = 0 and z = 1, and one loop running the seam twice (forward, rim,
/// backward, rim). The shell is open: a seam face need not close a shell.
fn cylinder_with_seam(surface: Surface) -> Topology {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();

    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), v0, v1)
        .unwrap();

    // the rims: full circles sharing the seam's vertices (the circle curves
    // lie in the z = 0 and z = 1 planes)
    let rim0 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v0,
            v0,
        )
        .unwrap();
    let rim1 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 1.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v1,
            v1,
        )
        .unwrap();

    let face = topo.add_face(surface, shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(rim1, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    topo.add_coedge(rim0, loop_id, true).unwrap();
    topo
}

/// The seam fixture with a planar cap added on each rim: a disk face bounded
/// by the rim circle, each rim used in the opposite direction on its cap.
/// The shell stays open; the point is the fan structure at the rim vertices,
/// where the side's circular co-edge, the two seam uses and the cap's rim
/// use meet at one vertex. Returns the topology and the two rim vertices.
fn capped_cylinder() -> (Topology, VertexId, VertexId) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();

    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), v0, v1)
        .unwrap();
    let rim0 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v0,
            v0,
        )
        .unwrap();
    let rim1 = topo
        .add_edge(
            Curve3D::Circle(
                Circle3D::create_by_center(p3(0.0, 0.0, 1.0), v3(0.0, 0.0, 1.0), 1.0).unwrap(),
            ),
            v1,
            v1,
        )
        .unwrap();

    // the side face, with the seam loop
    let side = topo.add_face(unit_cylinder(), shell).unwrap();
    let side_loop = topo.add_loop(side).unwrap();
    topo.add_coedge(seam, side_loop, true).unwrap();
    topo.add_coedge(rim1, side_loop, true).unwrap();
    topo.add_coedge(seam, side_loop, false).unwrap();
    topo.add_coedge(rim0, side_loop, true).unwrap();

    // the caps: each rim circle used backward on its planar disk face
    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0)).unwrap()),
            shell,
        )
        .unwrap();
    let bottom_loop = topo.add_loop(bottom).unwrap();
    topo.add_coedge(rim0, bottom_loop, false).unwrap();

    let top = topo
        .add_face(
            Surface::Plane(Plane::create(p3(0.0, 0.0, 1.0), v3(0.0, 0.0, 1.0)).unwrap()),
            shell,
        )
        .unwrap();
    let top_loop = topo.add_loop(top).unwrap();
    topo.add_coedge(rim1, top_loop, false).unwrap();

    (topo, v0, v1)
}

#[test]
fn capped_cylinder_is_manifold() {
    // Review finding (High): the fan graph treated the two ends of a
    // self-loop co-edge as one node, so at a rim vertex the side's circular
    // co-edge counted a single neighbour where the capped cylinder has
    // three (the two seam uses and the cap's rim use), and the rim
    // vertices were reported non-manifold. The link is now built on
    // directed edge-end occurrences, which keeps both ends of a self-loop
    // distinct and classifies the rim vertex as one six-node cycle.
    let (topo, v_bottom, v_top) = capped_cylinder();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    for rim in [v_bottom, v_top] {
        assert!(
            validity::vertex_fan_is_manifold(&topo, rim.index() as usize),
            "rim vertex {} should be manifold",
            rim.index()
        );
    }
    assert!(topo.is_manifold());
}

#[test]
fn cylinder_seam_is_valid() {
    let topo = cylinder_with_seam(unit_cylinder());
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    // the seam edge is used twice by the same loop
    let seam = EdgeId::new(0);
    assert_eq!(topo.edge_coedges(seam).len(), 2);
}

#[test]
fn seam_on_non_periodic_surface_is_rejected() {
    // the same topology on a plane: the seam is inconsistent co-edges, and
    // the rim circles project onto the plane as full circles the seam loop
    // revisits, so the loop also crosses itself in projection
    let topo = cylinder_with_seam(unit_z_plane());
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![
            TopologyError::BrokenCoedgeStructure { index: 0 },
            TopologyError::SelfIntersectingLoop { index: 0 },
        ]
    );
}

#[test]
fn seam_coedges_must_be_opposed() {
    // two seam co-edges running the same way on a cylinder: inconsistent
    // orientation even though the surface is periodic
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), v0, v1)
        .unwrap();
    let face = topo.add_face(unit_cylinder(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::MisorientedFaces { index: 0 }),
        "{problems:?}"
    );
}

/// A topology with one degenerate edge (the same vertex at both ends) on a
/// face with the given surface, with `both_ends` co-edges (opposite
/// directions when true). Returns the topology and the edge index.
fn degenerate_edge_topology(surface: Surface, both_ends: bool) -> (Topology, u32) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
    // a zero-length edge: the same vertex at both ends. The curve is a stand-in
    // (cw-geom factories reject coincident points, so no real curve exists;
    // the curve-versus-vertex agreement check, outcome code 37, is deferred).
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 1.0), p3(1.0, 0.0, 1.0)), pole, pole)
        .unwrap();
    let face = topo.add_face(surface, shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    if both_ends {
        topo.add_coedge(edge, loop_id, false).unwrap();
    }
    (topo, edge.index())
}

#[test]
fn degenerate_pole_on_sphere_is_valid() {
    let (topo, _) = degenerate_edge_topology(unit_sphere(), false);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn degenerate_edge_used_both_ways_is_rejected() {
    let (topo, edge) = degenerate_edge_topology(unit_sphere(), true);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::DegenerateEdgeUsedBothWays { index: edge }),
        "{problems:?}"
    );
}

#[test]
fn degenerate_edge_on_plane_is_rejected() {
    let (topo, edge) = degenerate_edge_topology(unit_z_plane(), false);
    let problems = validity::check(&topo);
    assert!(
        problems.iter().any(|p| matches!(
            p,
            TopologyError::DegenerateEdgeOnRegularSurface { edge: e, .. } if *e == edge
        )),
        "{problems:?}"
    );
}

#[test]
fn degenerate_edge_at_equator_is_rejected() {
    // (1,0,0) is a regular point of the unit sphere: the poles are at
    // (0,0,±1), so a collapsed edge there is off the singular locus even
    // though the surface has singularities elsewhere
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let equator = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let edge = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(2.0, 0.0, 0.0)), equator, equator)
        .unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::DegenerateEdgeOnRegularSurface {
            edge: edge.index(),
            face: face.index()
        }]
    );
}

#[test]
fn degenerate_edge_checked_on_every_owning_face() {
    // the edge is used by a sphere face (the vertex is a genuine pole, so
    // that use is fine) and by a plane face: the plane carries no singular
    // locus, so the second use is reported — every face, not just the first
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let sphere_face = topo.add_face(unit_sphere(), shell).unwrap();
    let plane_face = topo.add_face(unit_z_plane(), shell).unwrap();
    let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 1.0), p3(1.0, 0.0, 1.0)), pole, pole)
        .unwrap();
    let loop_sphere = topo.add_loop(sphere_face).unwrap();
    let loop_plane = topo.add_loop(plane_face).unwrap();
    topo.add_coedge(edge, loop_sphere, true).unwrap();
    topo.add_coedge(edge, loop_plane, true).unwrap();
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::DegenerateEdgeOnRegularSurface {
            edge: edge.index(),
            face: plane_face.index()
        }]
    );
}

#[test]
fn closed_shell_with_pole_edge_stays_closed() {
    // a collapsed trim does not leave an open boundary segment: a single use
    // of a degenerate pole edge in a closed shell does not break closure
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
    let edge = topo
        .add_edge(line(p3(0.0, 0.0, 1.0), p3(1.0, 0.0, 1.0)), pole, pole)
        .unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn seam_on_doubly_periodic_surface_is_valid() {
    // A torus is periodic in U and V; a seam along either direction is a
    // valid seam model (the check consults both periodic directions). The
    // seam here is the tube circle at u = 0 (the cut in the y = 0 half-plane
    // at x > 0): centre (2,0,0), normal (0,1,0), radius 0.5 — a closed curve
    // lying on the surface, carried twice in opposite directions in one loop.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let torus = Torus::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 2.0, 0.5).unwrap();
    let face = topo.add_face(Surface::Torus(torus), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    // the tube circle passes through (1.5,0,0) at parameter 0
    let seam_v = topo.add_vertex(p3(1.5, 0.0, 0.0));
    let seam_curve = Curve3D::Circle(
        Circle3D::create_by_center(p3(2.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), 0.5).unwrap(),
    );
    let seam = topo.add_edge(seam_curve, seam_v, seam_v).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn seam_on_a_v_only_periodic_surface_is_valid() {
    // Review finding 13: the seam rule required periodicity in U, so a
    // valid V seam on a surface periodic only in V was rejected. Clamped
    // cubic in V over [0, 3] whose first and last rows coincide with
    // parallel end tangents, which makes V periodic; linear in U:
    // period_u() is None, period_v() is Some(3.0). Which direction
    // the seam runs and whether the paired trims straddle it need the UV
    // trim data (UNCERTAIN item 8); periodicity alone must accept the
    // opposed pair.
    let row = [
        (1.0, 0.0),
        (1.0, 1.0),
        (-1.0, 1.0),
        (-1.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let mut pts = Vec::new();
    for i in 0..2 {
        for &(x, y) in &row {
            pts.push(p3(x, y, i as f64));
        }
    }
    let kv = [0.0, 0.0, 0.0, 0.0, 1.0, 2.0, 3.0, 3.0, 3.0, 3.0];
    let nurbs = NurbsSurface::create(
        1,
        3,
        2,
        6,
        &pts,
        &[0.0, 0.0, 1.0, 1.0],
        &kv,
        &[],
        NurbsSurfaceProperties::OPEN,
        NurbsSurfaceProperties::PERIODIC,
    )
    .unwrap();
    assert_eq!(nurbs.period_u(), None);
    assert_eq!(nurbs.period_v(), Some(3.0));

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(Surface::Nurbs(nurbs), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    // the seam: a cut line carried twice in opposite directions in one
    // loop (the cylinder pattern minus the rims, which the check does
    // not require)
    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let seam = topo
        .add_edge(line(p3(1.0, 0.0, 0.0), p3(1.0, 0.0, 1.0)), v0, v1)
        .unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}
