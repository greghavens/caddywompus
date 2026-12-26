//! Periodic faces, seams and degenerate edges.
//!
//! A full cylinder side is two loops, one closed rim circle each, both outer
//! (separating) loops; the seam form — one loop running a seam edge twice in
//! opposite directions plus the rims — is valid as well. A degenerate edge
//! has no curve; a cone apex is a loop of one degenerate edge.

mod common;

use common::{line, p3, unit_cylinder, unit_sphere, unit_z_plane, v3};
use cw_geom::{
    Circle3D, Cone, Curve3D, NurbsSurface, NurbsSurfaceProperties, Plane, Surface, Torus,
};
use cw_math::Point2;
use cw_math::eval::SurfaceEvaluator;
use cw_topology::{
    Edge, EdgeId, FaceSides, LoopType, Topology, TopologyError, TopologyParts, VertexId, loops,
    validity,
};

/// A circle about the z axis at height `z`, radius `r`, normal `+z` (it
/// runs anticlockwise seen from above and starts at `(r, 0, z)`).
fn circle_at(z: f64, r: f64) -> Curve3D {
    Curve3D::Circle(Circle3D::create_by_center(p3(0.0, 0.0, z), v3(0.0, 0.0, 1.0), r).unwrap())
}

/// The full side of the unit cylinder between z = 0 and z = 1 in the
/// two-loop layout: the bottom rim run anticlockwise seen from above
/// (`bottom_forward`) and the top rim clockwise (`top_forward` false), which
/// puts the side's material on the left of both, seen from outside.
fn cylinder_side(bottom_forward: bool, top_forward: bool) -> (Topology, [cw_topology::LoopId; 2]) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let v0 = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
    let rim0 = topo.add_edge(circle_at(0.0, 1.0), v0, v0).unwrap();
    let rim1 = topo.add_edge(circle_at(1.0, 1.0), v1, v1).unwrap();
    let face = topo.add_face(unit_cylinder(), shell).unwrap();
    let bottom = topo.add_loop(face).unwrap();
    topo.add_coedge(rim0, bottom, bottom_forward).unwrap();
    let top = topo.add_loop(face).unwrap();
    topo.add_coedge(rim1, top, top_forward).unwrap();
    (topo, [bottom, top])
}

#[test]
fn full_cylinder_side_is_two_outer_rim_loops() {
    let (topo, [bottom, top]) = cylinder_side(true, false);
    assert_eq!(topo.face_loops(topo.loop_(bottom).unwrap().face).len(), 2);
    // each rim crosses the periodic seam once: both loops separate the face
    // and both report outer, whatever their position in the face's list
    for id in [bottom, top] {
        assert_eq!(loops::loop_type(&topo, id), LoopType::SeparationV);
        assert!(loops::loop_is_outer(&topo, id));
    }
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

/// The two-loop cylinder side with a third loop: a patch between angles 1
/// and 2 and heights 0.25 and 0.75, bounded by two lines along the cylinder
/// and two arcs about its axis. `clockwise` winds it clockwise in the
/// face's (angle, height) parameters, as a hole; otherwise it runs
/// anticlockwise, like an outer loop. Returns the topology and the patch.
fn cylinder_side_with_patch(clockwise: bool) -> (Topology, cw_topology::LoopId) {
    let (mut topo, [bottom, _]) = cylinder_side(true, false);
    let face = topo.loop_(bottom).unwrap().face;
    let at = |angle: f64, z: f64| p3(angle.cos(), angle.sin(), z);
    let corners = [at(1.0, 0.25), at(1.0, 0.75), at(2.0, 0.75), at(2.0, 0.25)];
    let v: Vec<VertexId> = corners.iter().map(|&p| topo.add_vertex(p)).collect();
    let arc = |z: f64| {
        Curve3D::Arc(
            cw_geom::Arc3D::create_by_center(
                p3(0.0, 0.0, z),
                v3(0.0, 0.0, 1.0),
                v3(1.0, 0.0, 0.0),
                1.0,
                1.0,
                2.0,
            )
            .unwrap(),
        )
    };
    // up at angle 1, along the top arc, down at angle 2, back along the
    // bottom arc: clockwise in (angle, height)
    let edges = [
        (
            topo.add_edge(line(corners[0], corners[1]), v[0], v[1])
                .unwrap(),
            true,
        ),
        (topo.add_edge(arc(0.75), v[1], v[2]).unwrap(), true),
        (
            topo.add_edge(line(corners[2], corners[3]), v[2], v[3])
                .unwrap(),
            true,
        ),
        (topo.add_edge(arc(0.25), v[0], v[3]).unwrap(), false),
    ];
    let patch = topo.add_loop(face).unwrap();
    if clockwise {
        for (edge, forward) in edges {
            topo.add_coedge(edge, patch, forward).unwrap();
        }
    } else {
        for (edge, forward) in edges.into_iter().rev() {
            topo.add_coedge(edge, patch, !forward).unwrap();
        }
    }
    (topo, patch)
}

#[test]
fn clockwise_hole_in_a_cylinder_side_is_valid() {
    let (topo, patch) = cylinder_side_with_patch(true);
    assert_eq!(loops::loop_type(&topo, patch), LoopType::Hole);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

/// A cylinder stored with its normals toward its axis reads its face's sense
/// over again: a forward face on it is parameter-reversed, the loops wound
/// as a hole about the outward cylinder read as an outer loop, and turning
/// the face over brings the hole back.
#[test]
fn an_inward_cylinder_turns_the_face_over() {
    let (mut topo, patch) = cylinder_side_with_patch(true);
    let face = topo.loop_(patch).unwrap().face;
    let Surface::Cylinder(mut c) = unit_cylinder() else {
        unreachable!()
    };
    c.set_inward(true);
    topo.parts_mut().faces[face.index() as usize].surface = Surface::Cylinder(c);
    assert!(topo.face(face).unwrap().is_param_reversed());
    assert_eq!(loops::loop_type(&topo, patch), LoopType::Outer);
    topo.set_face_reversed(face, true).unwrap();
    assert!(!topo.face(face).unwrap().is_param_reversed());
    assert_eq!(loops::loop_type(&topo, patch), LoopType::Hole);
}

#[test]
fn anticlockwise_patch_beside_the_rims_is_rejected() {
    // an outer loop cannot sit beside loops that separate the face: the
    // face fails with that reason alone, and no loop is named
    let (topo, patch) = cylinder_side_with_patch(false);
    assert_eq!(loops::loop_type(&topo, patch), LoopType::Outer);
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::FaceLoopError {
            face: 0,
            problem: cw_topology::FaceLoopProblem::OuterWithSeparation,
        }]
    );
}

#[test]
fn anticlockwise_patch_beside_one_rim_is_rejected_the_same_way() {
    let (mut topo, patch) = cylinder_side_with_patch(false);
    let face = topo.loop_(patch).unwrap().face;
    let parts = topo.parts_mut();
    let top = parts.faces[face.index() as usize].loops.remove(1);
    parts.loops[top.index() as usize].coedges.clear();
    parts.loops[top.index() as usize].face = cw_topology::FaceId::new(9);
    topo.rebuild_index();
    assert_eq!(topo.face_loops(face).len(), 2);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::FaceLoopError {
            face: 0,
            problem: cw_topology::FaceLoopProblem::OuterWithSeparation,
        }),
        "{problems:?}"
    );
}

#[test]
fn rims_must_each_contain_the_other() {
    // both rims anticlockwise: the top rim's material lies above it, away
    // from the bottom rim, so the two separating loops do not enclose one
    // region
    let (topo, _) = cylinder_side(true, true);
    let problems = validity::check(&topo);
    assert_eq!(
        problems,
        vec![TopologyError::FaceLoopError {
            face: 0,
            problem: cw_topology::FaceLoopProblem::SeparationContainment,
        }]
    );
}

/// A cylindrical face in the seam form, built through the constructors: the
/// seam edge (1,0,0)→(1,0,1) on the unit cylinder about z, two closed rim
/// circles at z = 0 and z = 1, and one loop running up the seam, clockwise
/// (seen from above) along the top rim, down the seam and anticlockwise
/// along the bottom rim. The shell is open.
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
    let rim0 = topo.add_edge(circle_at(0.0, 1.0), v0, v0).unwrap();
    let rim1 = topo.add_edge(circle_at(1.0, 1.0), v1, v1).unwrap();

    let face = topo.add_face(surface, shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(rim1, loop_id, false).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    topo.add_coedge(rim0, loop_id, true).unwrap();
    topo
}

#[test]
fn seam_form_is_one_outer_loop() {
    let topo = cylinder_with_seam(unit_cylinder());
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    // the seam edge is used twice by the same loop, which crosses the seam
    // an even number of times and winds anticlockwise: an outer loop
    assert_eq!(topo.edge_coedges(EdgeId::new(0)).len(), 2);
    let loop_id = topo.face_loops(cw_topology::FaceId::new(0))[0];
    assert_eq!(loops::loop_type(&topo, loop_id), LoopType::Outer);
}

/// The seam fixture with a planar cap on each rim: a disk face bounded by
/// the rim circle, the rim used in the opposite direction on its cap, each
/// cap's plane normal pointing away from the side so its loop is its outer
/// loop. The point is the fan structure at the rim vertices, where the
/// side's circular co-edge, the two seam uses and the cap's rim use meet at
/// one vertex. Returns the topology and the two rim vertices.
fn capped_cylinder() -> (Topology, VertexId, VertexId) {
    let mut topo = cylinder_with_seam(unit_cylinder());
    let shell = cw_topology::ShellId::new(0);
    let (v0, v1) = (VertexId::new(0), VertexId::new(1));
    let (rim0, rim1) = (EdgeId::new(1), EdgeId::new(2));
    let bottom = topo
        .add_face(
            Surface::Plane(Plane::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, -1.0)).unwrap()),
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
    topo.add_coedge(rim1, top_loop, true).unwrap();
    (topo, v0, v1)
}

#[test]
fn capped_cylinder_is_manifold() {
    // The fan graph is built on directed edge-end occurrences, which keeps
    // both ends of a self-loop distinct: at a rim vertex the side's circular
    // co-edge has three neighbours (the two seam uses and the cap's rim
    // use), and the rim vertex is one six-node cycle.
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
fn seam_off_a_plane_is_rejected_by_the_on_face_checks() {
    // the seam topology on the z = 0 plane: no periodicity rule exists, but
    // the seam and the top rim leave the plane, and so does the top vertex,
    // which its tolerance cannot cover
    let topo = cylinder_with_seam(unit_z_plane());
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::VertexToleranceTooSmall { vertex: 1 }),
        "{problems:?}"
    );
    for coedge in [0, 1, 2] {
        assert!(
            problems.iter().any(|p| matches!(
                p,
                TopologyError::CoEdgeOffFace { coedge: c, face: 0, .. } if *c == coedge
            )),
            "co-edge {coedge}: {problems:?}"
        );
    }
    // the bottom rim lies in the plane
    assert!(
        !problems
            .iter()
            .any(|p| matches!(p, TopologyError::CoEdgeOffFace { coedge: 3, .. })),
        "{problems:?}"
    );
}

#[test]
fn seam_edge_off_the_surface_is_rejected() {
    // an opposed pair on the unit sphere whose edge is a radius-3 circle in
    // the z = 0 plane, about 2 cm off the surface: both co-edges leave the
    // face, and their vertex lies beyond its tolerance of the surface
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let seam_v = topo.add_vertex(p3(3.0, 0.0, 0.0));
    let seam = topo.add_edge(circle_at(0.0, 3.0), seam_v, seam_v).unwrap();
    let a = topo.add_coedge(seam, loop_id, true).unwrap();
    let b = topo.add_coedge(seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::VertexToleranceTooSmall {
            vertex: seam_v.index(),
        }),
        "{problems:?}"
    );
    for coedge in [a, b] {
        assert!(
            problems.iter().any(|p| matches!(
                p,
                TopologyError::CoEdgeOffFace { coedge: c, distance, .. }
                    if *c == coedge.index() && (*distance - 2.0).abs() < 1e-9
            )),
            "{problems:?}"
        );
    }
}

#[test]
fn coedge_within_the_resolution_of_the_surface_passes() {
    // a rim circle of radius 1 + 0.5e-6 on the unit cylinder lies within the
    // 1e-6 cm resolution; radius 1 + 2e-6 does not
    for (radius, expect_off) in [(1.0 + 0.5e-6, false), (1.0 + 2e-6, true)] {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).unwrap();
        let shell = topo.add_shell(lump, false).unwrap();
        let v0 = topo.add_vertex(p3(radius, 0.0, 0.0));
        let v1 = topo.add_vertex(p3(1.0, 0.0, 1.0));
        let rim0 = topo.add_edge(circle_at(0.0, radius), v0, v0).unwrap();
        let rim1 = topo.add_edge(circle_at(1.0, 1.0), v1, v1).unwrap();
        let face = topo.add_face(unit_cylinder(), shell).unwrap();
        let bottom = topo.add_loop(face).unwrap();
        topo.add_coedge(rim0, bottom, true).unwrap();
        let top = topo.add_loop(face).unwrap();
        topo.add_coedge(rim1, top, false).unwrap();
        let problems = validity::check(&topo);
        let off = problems
            .iter()
            .any(|p| matches!(p, TopologyError::CoEdgeOffFace { coedge: 0, .. }));
        assert_eq!(off, expect_off, "radius {radius}: {problems:?}");
    }
}

#[test]
fn seam_coedges_must_be_opposed_on_a_single_sided_face() {
    // two seam co-edges running the same way: on a single-sided face the
    // co-edges around the seam edge do not alternate; on a sheet face (the
    // default in an open shell) both carry fixed side flags and pass, and on
    // an embedded face likewise.
    for (sides, expect) in [
        (FaceSides::Single, true),
        (FaceSides::Sheet, false),
        (FaceSides::Embedded, false),
    ] {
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
        topo.set_face_sides(face, sides).unwrap();
        let loop_id = topo.add_loop(face).unwrap();
        topo.add_coedge(seam, loop_id, true).unwrap();
        topo.add_coedge(seam, loop_id, true).unwrap();
        let problems = validity::check(&topo);
        assert_eq!(
            problems.contains(&TopologyError::MisorientedFaces { index: 0 }),
            expect,
            "{problems:?}"
        );
    }
}

#[test]
fn one_seam_used_both_ways_on_a_torus_doubles_back() {
    // A torus face whose one loop runs the tube circle at u = 0 forward and
    // straight back: the co-edge after the first uses the same edge at the
    // same vertex, which doubles back.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let torus = Torus::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 2.0, 0.5).unwrap();
    let face = topo.add_face(Surface::Torus(torus), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(1.5, 0.0, 0.0));
    let tube = Curve3D::Circle(
        Circle3D::create_by_center(p3(2.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), 0.5).unwrap(),
    );
    let seam = topo.add_edge(tube, v, v).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::FaceLoopError {
            face: face.index(),
            problem: cw_topology::FaceLoopProblem::DoublesBack,
        }),
        "{problems:?}"
    );
}

#[test]
fn two_seams_on_a_torus_are_valid() {
    // The seam form of a doubly periodic face: the tube circle at u = 0 and
    // the inner equator meet at one vertex, and one loop runs each forward
    // then each back. No co-edge is followed by one on its own edge, and
    // the four quarter turns at the vertex make one full turn.
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let torus = Torus::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 2.0, 0.5).unwrap();
    let face = topo.add_face(Surface::Torus(torus), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let v = topo.add_vertex(p3(1.5, 0.0, 0.0));
    let tube = Curve3D::Circle(
        Circle3D::create_by_center(p3(2.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), 0.5).unwrap(),
    );
    let equator = Curve3D::Circle(
        Circle3D::create_by_center(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 1.5).unwrap(),
    );
    let u_seam = topo.add_edge(tube, v, v).unwrap();
    let v_seam = topo.add_edge(equator, v, v).unwrap();
    topo.add_coedge(u_seam, loop_id, true).unwrap();
    topo.add_coedge(v_seam, loop_id, true).unwrap();
    topo.add_coedge(u_seam, loop_id, false).unwrap();
    topo.add_coedge(v_seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn seam_on_a_v_only_periodic_surface_is_valid() {
    // Clamped cubic in V over [0, 3] whose first and last rows coincide with
    // parallel end tangents, which makes V periodic; linear in U:
    // period_u() is None, period_v() is Some(3.0). The seam is a line of the
    // surface (constant v), carried twice in opposite directions.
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
    let a = nurbs.point_at(Point2::new(0.0, 3.0)).unwrap();
    let b = nurbs.point_at(Point2::new(1.0, 3.0)).unwrap();

    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(Surface::Nurbs(nurbs), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let v0 = topo.add_vertex(a);
    let v1 = topo.add_vertex(b);
    let seam = topo.add_edge(line(a, b), v0, v1).unwrap();
    topo.add_coedge(seam, loop_id, true).unwrap();
    topo.add_coedge(seam, loop_id, false).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

/// The unit cone narrowing along +z from radius 1 at z = 0 to its apex at
/// (0,0,1).
fn unit_cone() -> Surface {
    Surface::Cone(
        Cone::create(
            p3(0.0, 0.0, 0.0),
            v3(0.0, 0.0, 1.0),
            1.0,
            -std::f64::consts::FRAC_PI_4,
        )
        .unwrap(),
    )
}

/// A pointed cone side: the rim loop (anticlockwise seen from above, the
/// side's material on its left seen from outside) and, when `apex`, a loop
/// of one degenerate edge at the apex.
fn cone_side(apex: bool) -> (Topology, EdgeId) {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_cone(), shell).unwrap();
    let v_rim = topo.add_vertex(p3(1.0, 0.0, 0.0));
    let rim = topo.add_edge(circle_at(0.0, 1.0), v_rim, v_rim).unwrap();
    let rim_loop = topo.add_loop(face).unwrap();
    topo.add_coedge(rim, rim_loop, true).unwrap();
    let v_apex = topo.add_vertex(p3(0.0, 0.0, 1.0));
    let pole = topo.add_degenerate_edge(v_apex).unwrap();
    if apex {
        let apex_loop = topo.add_loop(face).unwrap();
        topo.add_coedge(pole, apex_loop, true).unwrap();
    }
    (topo, pole)
}

#[test]
fn cone_apex_is_a_curve_less_edge_in_its_own_loop() {
    let (topo, pole) = cone_side(true);
    let edge = topo.edge(pole).unwrap();
    assert!(edge.is_degenerate());
    assert!(edge.geometry().is_none());
    assert!(edge.parameter_range().is_none());
    let apex_loop = topo.face_loops(cw_topology::FaceId::new(0))[1];
    assert_eq!(loops::loop_type(&topo, apex_loop), LoopType::SeparationV);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn cone_face_enclosing_its_apex_needs_an_apex_edge() {
    let (topo, _) = cone_side(false);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::ConeApexMissing { face: 0 }),
        "{problems:?}"
    );
}

#[test]
fn curve_less_edge_with_two_vertices_is_rejected() {
    let topo = Topology::from_parts(TopologyParts {
        vertices: vec![
            cw_topology::Vertex::new(p3(0.0, 0.0, 0.0)),
            cw_topology::Vertex::new(p3(1.0, 0.0, 0.0)),
        ],
        edges: vec![Edge {
            curve: None,
            start: VertexId::new(0),
            end: VertexId::new(1),
            reversed: false,
            range: None,
            coedge: None,
            convexity: cw_topology::convexity::EdgeConvexity::Unknown,
            tolerance: None,
            stored_parameters: None,
            stored_discontinuities: None,
        }],
        ..TopologyParts::default()
    });
    assert_eq!(
        validity::check(&topo),
        vec![TopologyError::EdgeWithoutGeometry { index: 0 }]
    );
}

#[test]
fn degenerate_edge_vertex_must_lie_on_the_face() {
    // a degenerate edge 1 cm above the unit sphere's north pole: the vertex
    // lies beyond its tolerance of the face's surface
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let above = topo.add_vertex(p3(0.0, 0.0, 2.0));
    let edge = topo.add_degenerate_edge(above).unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    assert_eq!(
        validity::check(&topo),
        vec![TopologyError::VertexToleranceTooSmall {
            vertex: above.index(),
        }]
    );
}

#[test]
fn degenerate_pole_on_sphere_is_valid_and_of_unknown_role() {
    // a pole loop on a sphere is not a separating loop (only a cone apex
    // is); it has no area, so its role is unknown, and the face is valid
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
    let edge = topo.add_degenerate_edge(pole).unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    assert_eq!(loops::loop_type(&topo, loop_id), LoopType::Unknown);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn degenerate_edge_uses_alternate_on_single_sided_faces() {
    // a pole edge shared by two single-sided sphere faces: its two uses must
    // run opposite ways, like any edge's
    for (second_forward, expect) in [(true, true), (false, false)] {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).unwrap();
        let shell = topo.add_shell(lump, false).unwrap();
        let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
        let edge = topo.add_degenerate_edge(pole).unwrap();
        for forward in [true, second_forward] {
            let face = topo.add_face(unit_sphere(), shell).unwrap();
            topo.set_face_sides(face, cw_topology::FaceSides::Single)
                .unwrap();
            let loop_id = topo.add_loop(face).unwrap();
            topo.add_coedge(edge, loop_id, forward).unwrap();
        }
        let problems = validity::check(&topo);
        assert_eq!(
            problems.contains(&TopologyError::MisorientedFaces {
                index: edge.index()
            }),
            expect,
            "{problems:?}"
        );
    }
}

#[test]
fn closed_shell_with_pole_edge_stays_closed() {
    // a degenerate edge bounds nothing: its single use in a closed shell
    // does not open the shell
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, true).unwrap();
    let face = topo.add_face(unit_sphere(), shell).unwrap();
    let loop_id = topo.add_loop(face).unwrap();
    let pole = topo.add_vertex(p3(0.0, 0.0, 1.0));
    let edge = topo.add_degenerate_edge(pole).unwrap();
    topo.add_coedge(edge, loop_id, true).unwrap();
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
    assert!(validity::shell_is_closed(&topo, shell.index() as usize));
}

#[test]
fn full_sphere_and_torus_faces_need_no_loops() {
    // a full sphere or torus face has no loops and closes its shell; any
    // other surface without loops is outcome code 33
    let torus =
        Surface::Torus(Torus::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 2.0, 0.5).unwrap());
    for (surface, valid) in [
        (unit_sphere(), true),
        (torus, true),
        (unit_z_plane(), false),
    ] {
        let mut topo = Topology::new();
        let body = topo.add_body();
        let lump = topo.add_lump(body).unwrap();
        let shell = topo.add_shell(lump, true).unwrap();
        topo.add_face(surface, shell).unwrap();
        let problems = validity::check(&topo);
        if valid {
            assert!(problems.is_empty(), "{problems:?}");
            assert_eq!(topo.is_solid(body), Ok(true));
        } else {
            assert_eq!(problems, vec![TopologyError::FaceWithoutLoops { index: 0 }]);
        }
    }
}

/// A face on `surface` in an open shell whose loops are each one closed
/// edge: the curve and whether its co-edge runs along it.
fn face_of_closed_edges(
    surface: Surface,
    loops: &[(Curve3D, bool)],
) -> (Topology, Vec<cw_topology::LoopId>) {
    use cw_math::eval::CurveEvaluator;
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let face = topo.add_face(surface, shell).unwrap();
    let mut ids = Vec::new();
    for (curve, forward) in loops {
        let start = curve.point_at(curve.parameter_range().start).unwrap();
        let v = topo.add_vertex(start);
        let e = topo.add_edge(curve.clone(), v, v).unwrap();
        let l = topo.add_loop(face).unwrap();
        topo.add_coedge(e, l, *forward).unwrap();
        ids.push(l);
    }
    (topo, ids)
}

#[test]
fn cylinder_with_one_rim_lacks_its_apex() {
    // a cylinder side bounded by a single rim cannot close: it is reported
    // as a face missing its apex
    let (topo, _) = face_of_closed_edges(unit_cylinder(), &[(circle_at(0.0, 1.0), true)]);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::ConeApexMissing { face: 0 }),
        "{problems:?}"
    );
}

#[test]
fn torus_bounded_by_one_tube_circle_is_rejected() {
    let torus = Torus::create(p3(0.0, 0.0, 0.0), v3(0.0, 0.0, 1.0), 2.0, 0.5).unwrap();
    let tube = Curve3D::Circle(
        Circle3D::create_by_center(p3(2.0, 0.0, 0.0), v3(0.0, 1.0, 0.0), 0.5).unwrap(),
    );
    let (topo, loops_) = face_of_closed_edges(Surface::Torus(torus), &[(tube, true)]);
    assert_eq!(loops::loop_type(&topo, loops_[0]), LoopType::SeparationU);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::FaceLoopError {
            face: 0,
            problem: cw_topology::FaceLoopProblem::LoneSeparation,
        }),
        "{problems:?}"
    );
}

/// The unit sphere's northern cap: the equator run anticlockwise seen from
/// above (material to the north), plus a small hole around the point on the
/// sphere in direction (0, 1, ±1), clockwise seen from outside.
fn sphere_cap_with_hole(north: bool) -> (Topology, Vec<cw_topology::LoopId>) {
    let s = if north { 1.0 } else { -1.0 };
    let d = v3(0.0, 1.0, s) * std::f64::consts::FRAC_1_SQRT_2;
    let centre = p3(0.0, 0.0, 0.0) + d * 0.9;
    let radius = (1.0_f64 - 0.81).sqrt();
    let hole = Curve3D::Circle(Circle3D::create_by_center(centre, -d, radius).unwrap());
    face_of_closed_edges(unit_sphere(), &[(circle_at(0.0, 1.0), true), (hole, true)])
}

#[test]
fn sphere_cap_holds_its_hole() {
    let (topo, loops_) = sphere_cap_with_hole(true);
    assert_eq!(loops::loop_type(&topo, loops_[0]), LoopType::SeparationV);
    assert_eq!(loops::loop_type(&topo, loops_[1]), LoopType::Hole);
    let problems = validity::check(&topo);
    assert!(problems.is_empty(), "{problems:?}");
}

#[test]
fn sphere_cap_hole_beyond_its_rim_is_rejected() {
    // a single rim must hold every hole on its material side
    let (topo, loops_) = sphere_cap_with_hole(false);
    assert_eq!(loops::loop_type(&topo, loops_[1]), LoopType::Hole);
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::FaceLoopError {
            face: 0,
            problem: cw_topology::FaceLoopProblem::SeparationContainment,
        }),
        "{problems:?}"
    );
}

#[test]
fn separating_loops_on_a_spline_are_rejected() {
    // a spline tube, periodic in v and linear in u, bounded by its two rims
    // (the iso curves at u = 0 and u = 1)
    // A clamped cubic in v over [0, 3] whose first and last rows coincide
    // with parallel end tangents, so v is periodic.
    let base = [
        (1.0, 0.0),
        (1.0, 1.0),
        (-1.0, 1.0),
        (-1.0, -1.0),
        (1.0, -1.0),
        (1.0, 0.0),
    ];
    let row = |z: f64| -> Vec<cw_math::Point3> { base.iter().map(|&(x, y)| p3(x, y, z)).collect() };
    let pts: Vec<_> = row(0.0).into_iter().chain(row(1.0)).collect();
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
    let rim = |z: f64| {
        Curve3D::Nurbs(cw_geom::NurbsCurve3::create_non_rational(&row(z), 3, &kv, false).unwrap())
    };
    let (topo, loops_) = face_of_closed_edges(
        Surface::Nurbs(nurbs),
        &[(rim(0.0), true), (rim(1.0), false)],
    );
    assert!(loops::loop_type(&topo, loops_[0]).is_separation());
    let problems = validity::check(&topo);
    assert!(
        problems.contains(&TopologyError::FaceLoopError {
            face: 0,
            problem: cw_topology::FaceLoopProblem::SeparationOnSpline,
        }),
        "{problems:?}"
    );
}

#[test]
fn stored_edge_and_vertex_radii_apply_independently() {
    let mut topo = Topology::new();
    let body = topo.add_body();
    let lump = topo.add_lump(body).unwrap();
    let shell = topo.add_shell(lump, false).unwrap();
    let radius = 1. + 2e-6;
    let v = topo.add_vertex(p3(radius, 0., 0.));
    let rim = topo.add_edge(circle_at(0., radius), v, v).unwrap();
    let face = topo.add_face(unit_cylinder(), shell).unwrap();
    let bottom = topo.add_loop(face).unwrap();
    topo.add_coedge(rim, bottom, true).unwrap();
    for (vertex, edge, vertex_error, edge_error) in [
        (None, None, true, true),
        (Some(3e-6), None, false, true),
        (None, Some(3e-6), true, false),
        (Some(3e-6), Some(3e-6), false, false),
        (Some(f64::INFINITY), Some(f64::NAN), true, true),
    ] {
        topo.parts_mut().vertices[v.index() as usize].tolerance = vertex;
        topo.parts_mut().edges[rim.index() as usize].tolerance = edge;
        let errors = validity::check(&topo);
        assert_eq!(
            errors.contains(&TopologyError::VertexToleranceTooSmall { vertex: v.index() }),
            vertex_error
        );
        assert_eq!(
            errors
                .iter()
                .any(|e| matches!(e, TopologyError::CoEdgeOffFace { .. })),
            edge_error
        );
    }
}
