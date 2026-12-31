//! Booleans of solids with curved faces: exact volumes where a formula gives them, the
//! balance of the three operations otherwise, and a valid closed body every time.

use std::f64::consts::PI;

use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_geom::{Curve3D, Surface};
use cw_math::{Matrix4, Point3, Vector3};

fn p(x: f64, y: f64, z: f64) -> Point3 {
    Point3::new(x, y, z)
}

fn block(c: Point3, l: f64, w: f64, h: f64) -> BRepBody {
    let obb = OrientedBoundingBox3D::create(c, Vector3::X, Vector3::Y, l, w, h).expect("a box");
    TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("the box builds")
}

fn ball(c: Point3, r: f64) -> BRepBody {
    TemporaryBRepManager::get()
        .create_sphere(c, r)
        .expect("the sphere builds")
}

fn cone(a: Point3, ra: f64, b: Point3, rb: f64) -> BRepBody {
    TemporaryBRepManager::get()
        .create_cylinder_or_cone(a, ra, b, rb)
        .expect("the cone builds")
}

fn ring(c: Point3, axis: Vector3, major: f64, minor: f64) -> BRepBody {
    TemporaryBRepManager::get()
        .create_torus(c, axis, major, minor)
        .expect("the torus builds")
}

fn apply(a: &BRepBody, b: &BRepBody, op: i32) -> BRepBody {
    let mut out = a.clone();
    TemporaryBRepManager::get()
        .boolean_operation(Some(&mut out), Some(b), op)
        .unwrap_or_else(|e| panic!("operation {op}: {e:?}"));
    out
}

fn run(a: &BRepBody, b: &BRepBody, op: i32) -> BRepBody {
    let out = apply(a, b, op);
    if out.faces().is_empty() {
        return out;
    }
    let problems = out.validate();
    assert!(problems.is_empty(), "operation {op}: {problems:?}");
    out
}

/// The body's volume measured twice: by its mass properties, and under its facets. The first
/// does not cover a sphere face bounded through a pole or a torus face bounded along its
/// seam, the second a cone face with its apex or a torus face with only a hole; no result
/// here has both.
fn volumes(b: &BRepBody) -> Vec<f64> {
    if b.faces().is_empty() {
        return vec![0.0];
    }
    let mut out: Vec<f64> = b.volume(1e-6).into_iter().collect();
    let fine = FaceSettings {
        surface_tol: 1e-4,
        normal_tol: 0.0,
        max_edge_length: 0.0,
        grid_aspect_ratio: 0.0,
    };
    if let Ok(faces) = facet_body(b, &fine) {
        // A tetrahedron from the origin to each triangle.
        let mut six = 0.0;
        for f in &faces {
            for t in &f.triangles {
                let [a, b, c] = t.map(|i| f.positions[i as usize] - Point3::ORIGIN);
                six += a.dot(b.cross(c));
            }
        }
        out.push(six / 6.0);
    }
    out
}

/// Whether a measured volume is `want`.
fn is_volume(b: &BRepBody, want: f64, slack: f64) -> bool {
    volumes(b).iter().any(|v| (v - want).abs() <= slack)
}

/// All three operations both ways round: valid bodies, each of the volume `shared` leaves
/// it. Returns the union.
fn balance(a: &BRepBody, b: &BRepBody, shared: f64) -> BRepBody {
    let volume = |b: &BRepBody| b.volume(1e-6).expect("a primitive's volume");
    let (va, vb) = (volume(a), volume(b));
    let slack = 5e-4 * (va + vb);
    let check = |x: &BRepBody, y: &BRepBody, op: i32, want: f64| {
        let out = run(x, y, op);
        assert!(
            is_volume(&out, want, slack),
            "operation {op}: {:?} against {want}",
            volumes(&out)
        );
        out
    };
    check(a, b, 1, shared);
    check(b, a, 1, shared);
    check(a, b, 0, va - shared);
    check(b, a, 0, vb - shared);
    check(b, a, 2, va + vb - shared);
    check(a, b, 2, va + vb - shared)
}

/// [`balance`] for a pair whose shared volume no formula gives: the intersection's own.
fn balances(a: &BRepBody, b: &BRepBody) -> f64 {
    let shared = volumes(&run(a, b, 1))[0];
    balance(a, b, shared);
    shared
}

/// The volume of a ball's cap of height `h`.
fn cap(r: f64, h: f64) -> f64 {
    PI * h * h * (3.0 * r - h) / 3.0
}

#[test]
fn a_ball_joined_to_a_plate_it_hangs_over() {
    // the plate 40 x 40 x 2 mm; the ball of 8 mm radius centred 6 mm above its top and 6 mm
    // in from its edge
    let plate = block(p(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
    let sphere = ball(p(-1.4, 0.0, 0.8), 0.8);
    // the ball rests on the plate's bottom plane from within: the shared part is its cap
    let union = balance(&plate, &sphere, cap(0.8, 0.2));
    assert_eq!(union.faces().len(), 7);
    let balls: Vec<_> = union
        .faces()
        .into_iter()
        .filter(|&f| matches!(union.face(f).expect("a face").surface, Surface::Sphere(_)))
        .collect();
    assert_eq!(balls.len(), 1);
    // one new edge: the circle on the plate's top
    assert_eq!(union.edges().len(), 13);
    let b = union.bounding_box();
    assert!(
        (b.min.x + 2.2).abs() < 1e-9 && (b.max.z - 1.6).abs() < 1e-9,
        "{b:?}"
    );
}

#[test]
fn a_ball_across_the_corner_edge_and_sides_of_a_block() {
    let cube = block(Point3::ORIGIN, 2.0, 2.0, 2.0);
    let whole = |r: f64| 4.0 / 3.0 * PI * r.powi(3);
    // at a corner an eighth of the ball is shared, at an edge a quarter, at a side a half
    for (c, part) in [
        (p(1.0, 1.0, 1.0), 0.125),
        (p(1.0, 1.0, 0.0), 0.25),
        (p(1.0, 0.0, 0.0), 0.5),
        (p(0.0, 0.0, 0.0), 1.0),
    ] {
        balance(&cube, &ball(c, 0.7), part * whole(0.7));
    }
    // through all six sides
    let union = balance(
        &cube,
        &ball(Point3::ORIGIN, 1.2),
        whole(1.2) - 6.0 * cap(1.2, 0.2),
    );
    assert_eq!(union.faces().len(), 12);
    // off every plane of symmetry
    balances(&cube, &ball(p(0.83, 0.71, 0.64), 0.55));
}

#[test]
fn a_ball_that_misses_stays_apart() {
    let cube = block(Point3::ORIGIN, 2.0, 2.0, 2.0);
    let union = balance(&cube, &ball(p(3.0, 0.0, 0.0), 0.7), 0.0);
    assert_eq!(union.topology().parts().lumps.len(), 2);
    // a hollow is a void of its block's lump
    let hollow = run(&cube, &ball(Point3::ORIGIN, 0.5), 0);
    assert_eq!(hollow.topology().parts().lumps.len(), 1);
    assert_eq!(hollow.topology().parts().shells.len(), 2);
    assert!(!hollow.topology().parts().shells[0].void);
    assert!(hollow.topology().parts().shells[1].void);
}

#[test]
fn balls_meet_balls() {
    let c = p(0.6, 0.5, 0.4);
    let d = c.distance_to(Point3::ORIGIN);
    let along = (1.0 - 0.81 + d * d) / (2.0 * d);
    let union = balance(
        &ball(Point3::ORIGIN, 1.0),
        &ball(c, 0.9),
        cap(1.0, 1.0 - along) + cap(0.9, 0.9 - (d - along)),
    );
    assert_eq!(union.faces().len(), 2);
    assert_eq!(union.edges().len(), 1);
}

#[test]
fn crossing_cylinders_and_cones() {
    let post = cone(p(0.0, 0.0, -2.0), 1.0, p(0.0, 0.0, 2.0), 1.0);
    // equal ones share 16 r^3 / 3, bounded by halves of two ellipses
    let equal = cone(p(-2.0, 0.0, 0.0), 1.0, p(2.0, 0.0, 0.0), 1.0);
    let union = balance(&post, &equal, 16.0 / 3.0);
    let arcs = union
        .edges()
        .iter()
        .filter(|&&e| {
            matches!(
                union.edge(e).expect("an edge").curve,
                Some(Curve3D::EllipticalArc(_))
            )
        })
        .count();
    assert_eq!(arcs, 4);
    // unequal ones, straight and slanted
    balances(&post, &cone(p(-2.0, 0.0, 0.0), 0.6, p(2.0, 0.0, 0.0), 0.6));
    balances(&post, &cone(p(-2.0, 0.2, -0.3), 0.5, p(2.0, 0.1, 0.9), 0.5));
    // a branch that ends inside
    balances(&post, &cone(p(0.0, 0.0, 0.0), 0.5, p(2.5, 0.0, 0.0), 0.5));
    // tapered and pointed ones
    balances(&post, &cone(p(-2.0, 0.0, 0.1), 0.8, p(2.0, 0.0, 0.0), 0.4));
    balances(&post, &cone(p(-2.0, 0.0, 0.1), 0.9, p(2.0, 0.0, 0.0), 0.0));
    // a spike whose tip stays inside, and one standing on the axis
    balances(&post, &cone(p(-2.0, 0.0, 0.1), 0.9, p(0.2, 0.0, 0.0), 0.0));
    balances(&post, &cone(p(0.0, 0.0, 1.0), 1.5, p(0.0, 0.0, 3.0), 0.0));
}

#[test]
fn a_cone_cut_by_a_block() {
    let spike = cone(p(0.0, 0.0, 0.0), 1.0, p(0.0, 0.0, 3.0), 0.0);
    // half of it, through the apex
    balance(&spike, &block(p(1.0, 0.0, 1.5), 2.0, 4.0, 4.0), PI / 2.0);
    // aside of the apex, a hyperbola
    balances(&spike, &block(p(1.3, 0.0, 1.5), 2.0, 4.0, 4.0));
    // the tip off, its apex on the block's top
    let union = balance(&spike, &block(p(0.0, 0.0, 2.5), 2.0, 2.0, 1.0), PI / 27.0);
    assert_eq!(union.faces().len(), 8);
}

#[test]
fn rings_meet_other_solids() {
    let torus = ring(Point3::ORIGIN, Vector3::Z, 2.0, 0.5);
    let half = PI * PI * 2.0 * 0.25;
    balance(&torus, &block(p(0.0, 0.0, 0.5), 6.0, 6.0, 1.0), half);
    balance(&torus, &block(p(2.0, 0.0, 0.0), 4.0, 6.0, 2.0), half);
    balances(&torus, &block(p(2.0, 0.3, 0.1), 1.5, 1.1, 0.4));
    balances(&torus, &ball(p(2.1, 0.2, 0.3), 0.6));
    balances(&torus, &cone(p(0.0, 0.0, 0.1), 0.3, p(4.0, 0.0, 0.0), 0.3));
}

#[test]
fn a_slanted_block_cuts_a_cylinder() {
    let post = cone(p(0.0, 0.0, -2.0), 1.0, p(0.0, 0.0, 2.0), 1.0);
    let mut slab = block(Point3::ORIGIN, 4.0, 4.0, 1.0);
    let turn = Matrix4::rotation(0.4, Vector3::new(1.0, 0.3, 0.0), Point3::ORIGIN);
    TemporaryBRepManager::get()
        .transform(Some(&mut slab), Some(turn))
        .expect("the turn");
    // a slab of thickness 1 crosses the axis over 1 / cos of its tilt
    balance(&post, &slab, PI / 0.4_f64.cos());
}

#[test]
fn a_ball_already_joined_takes_further_cuts() {
    // the result of one operation is an operand of the next
    let plate = block(p(0.0, 0.0, 0.1), 4.0, 4.0, 0.2);
    let joined = run(&plate, &ball(p(-1.4, 0.0, 0.8), 0.8), 2);
    let bored = balances(
        &joined,
        &cone(p(-1.3, 0.1, -1.0), 0.3, p(-1.3, 0.1, 3.0), 0.3),
    );
    assert!(bored > 0.3);
    balances(&joined, &block(p(-1.4, 0.4, 0.9), 0.9, 0.9, 0.9));
    let twice = run(&joined, &ball(p(1.4, 0.0, 0.8), 0.8), 2);
    assert_eq!(twice.faces().len(), 8);
    // the same ball again adds nothing
    let same = run(&joined, &ball(p(-1.4, 0.0, 0.8), 0.8), 2);
    assert!(is_volume(&same, volumes(&joined)[0], 1e-9));
    assert_eq!(same.faces().len(), 7);
}

#[test]
fn faces_that_touch_join() {
    // a half ball standing on a block
    let half = run(
        &ball(p(0.0, 0.0, 1.0), 0.5),
        &block(p(0.0, 0.0, 2.0), 4.0, 4.0, 2.0),
        1,
    );
    assert!(is_volume(&half, 2.0 / 3.0 * PI * 0.125, 1e-3));
    let cube = block(Point3::ORIGIN, 2.0, 2.0, 2.0);
    let union = balance(&cube, &half, 0.0);
    assert_eq!(union.faces().len(), 7);
    assert!(union.edges().iter().any(|&e| matches!(
        union.edge(e).expect("an edge").curve,
        Some(Curve3D::Circle(_))
    )));
}

#[test]
fn spline_faces_take_part() {
    // a ball drawn out along x is a spline of revolution, closed on itself without a seam
    // edge (which the topology check asks of a spline, in the operand as in the result)
    let mut egg = ball(Point3::ORIGIN, 1.0);
    let mut stretch = Matrix4::IDENTITY;
    stretch.set_cell(0, 0, 1.5).expect("a cell");
    TemporaryBRepManager::get()
        .transform(Some(&mut egg), Some(stretch))
        .expect("the stretch");
    let whole = 1.5 * 4.0 / 3.0 * PI;
    let shared = apply(&egg, &block(p(1.0, 0.0, 0.0), 2.0, 4.0, 4.0), 1);
    assert!(
        is_volume(&shared, 0.5 * whole, 5e-3),
        "{:?}",
        volumes(&shared)
    );
    let union = apply(&egg, &block(p(1.0, 0.0, 0.0), 2.0, 4.0, 4.0), 2);
    assert!(
        is_volume(&union, 32.0 + 0.5 * whole, 5e-3),
        "{:?}",
        volumes(&union)
    );
}
