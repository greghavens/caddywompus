//! Results checked point by point: a point is in the result of an operation exactly when
//! the operation's rule puts it there from its place in the two operands.

use std::f64::consts::FRAC_PI_2;

use cw_math::{Matrix4, Point3, Vector3};

use super::boolean;
use super::model::Solid;
use crate::body::BRepBody;
use crate::prism::Op;
use crate::{OrientedBoundingBox3D, TemporaryBRepManager};

/// A small fixed stream of numbers in `[0, 1)`.
struct Stream(u64);

impl Stream {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }

    fn point(&mut self, h: f64) -> Point3 {
        Point3::new(self.range(-h, h), self.range(-h, h), self.range(-h, h))
    }
}

/// A block, ball, cylinder, cone (pointed or not) or ring; half of them in steps of a
/// quarter along the axes, where faces and edges coincide.
fn solid(r: &mut Stream) -> BRepBody {
    let m = TemporaryBRepManager::get();
    let steps = r.next() < 0.5;
    let kind = (r.next() * 5.0) as u32;
    let mut size = |a: f64, b: f64| {
        let x = r.range(a, b);
        if steps { (x * 4.0).ceil() / 4.0 } else { x }
    };
    let end = |h: f64| Point3::new(0.0, 0.0, h);
    let mut body = match kind {
        0 => {
            let (l, w, h) = (size(0.5, 2.0), size(0.5, 2.0), size(0.5, 2.0));
            let obb =
                OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, l, w, h)
                    .expect("a box");
            m.create_box(&obb)
        }
        1 => m.create_sphere(Point3::ORIGIN, size(0.4, 1.2)),
        2 => {
            let (h, q) = (size(0.4, 1.5), size(0.3, 1.0));
            m.create_cylinder_or_cone(end(-h), q, end(h), q)
        }
        3 => {
            let (h, a, b) = (size(0.4, 1.5), size(0.5, 1.2), size(-0.4, 0.4));
            m.create_cylinder_or_cone(end(-h), a, end(h), b.max(0.0))
        }
        _ => m.create_torus(Point3::ORIGIN, Vector3::Z, size(0.7, 1.2), size(0.15, 0.5)),
    }
    .expect("a solid");
    let (axis, angle) = if steps {
        let axis = [Vector3::X, Vector3::Y, Vector3::Z][(r.next() * 3.0) as usize];
        (axis, FRAC_PI_2 * (r.next() * 4.0).floor())
    } else {
        (r.point(1.0) - Point3::ORIGIN, r.range(0.0, 6.0))
    };
    let mut at = r.point(0.8) - Point3::ORIGIN;
    if steps {
        let q = |x: f64| (x * 4.0).round() / 4.0;
        at = Vector3::new(q(at.x), q(at.y), q(at.z));
    }
    let mut move_by = Matrix4::IDENTITY;
    move_by.set_translation(at);
    for t in [Matrix4::rotation(angle, axis, Point3::ORIGIN), move_by] {
        m.transform(Some(&mut body), Some(t)).expect("a move");
    }
    body
}

fn body_of(out: crate::prism::Outcome) -> BRepBody {
    let mut body = BRepBody::from_built_topology(out.topology);
    for f in out.reversed {
        body.mark_param_reversed(f);
    }
    body
}

/// Checks all three operations on one pair; a message for each that is wrong.
fn check(seed: u64, points: usize) -> Vec<String> {
    let mut r = Stream(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    for _ in 0..5 {
        r.next();
    }
    let (a, b) = (solid(&mut r), solid(&mut r));
    check_pair(&seed.to_string(), &a, &b, &mut r, points)
}

/// As [`check`], for a given pair.
fn check_pair(
    name: &str,
    a: &BRepBody,
    b: &BRepBody,
    r: &mut Stream,
    points: usize,
) -> Vec<String> {
    let operands = [a, b].map(|x| Solid::of(x).expect("an operand"));
    let holds = |s: &Solid, p: Point3| {
        let all: Vec<usize> = (0..s.faces.len()).collect();
        // A point within a rounding of a surface tells nothing.
        let near = s.faces.iter().any(|f| {
            f.sheet
                .surface
                .offset_of(p)
                .is_none_or(|o| o.distance.abs() < 1e-4)
        });
        if near { None } else { s.holds(p, &all).ok() }
    };
    let mut wrong = Vec::new();
    for op in [Op::Union, Op::Intersect, Op::Subtract] {
        let out = match boolean(a, b, op).and_then(|out| Solid::of(&body_of(out))) {
            Ok(out) => out,
            Err(e) => {
                wrong.push(format!("{name} {op:?}: {e:?}"));
                continue;
            }
        };
        let mut told = 0;
        for _ in 0..points {
            let p = r.point(2.0);
            let (Some(x), Some(y)) = (holds(&operands[0], p), holds(&operands[1], p)) else {
                continue;
            };
            let want = match op {
                Op::Union => x || y,
                Op::Intersect => x && y,
                Op::Subtract => x && !y,
            };
            if let Some(got) = holds(&out, p) {
                told += 1;
                if got != want {
                    wrong.push(format!("{name} {op:?}: {p:?} is {got}, not {want}"));
                    break;
                }
            }
        }
        if told < points / 2 {
            wrong.push(format!("{name} {op:?}: only {told} points told"));
        }
    }
    wrong
}

#[test]
fn every_point_is_where_its_operands_put_it() {
    let read = |name: &str, or: u64| {
        std::env::var(name)
            .ok()
            .and_then(|v| v.parse().ok())
            .unwrap_or(or)
    };
    let (from, count) = (read("SOLID_FROM", 1), read("SOLID_COUNT", 40));
    let wrong: Vec<String> = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..8)
            .map(|w| {
                scope.spawn(move || {
                    (from..from + count)
                        .filter(|s| s % 8 == w)
                        .flat_map(|s| check(s, 60))
                        .collect::<Vec<_>>()
                })
            })
            .collect();
        workers
            .into_iter()
            .flat_map(|w| w.join().expect("a worker"))
            .collect()
    });
    assert!(
        wrong.is_empty(),
        "{} wrong:\n{}",
        wrong.len(),
        wrong.join("\n")
    );
}

#[test]
fn spline_surfaces_divide_and_are_divided() {
    let m = TemporaryBRepManager::get();
    let mut egg = m.create_sphere(Point3::ORIGIN, 1.0).expect("a ball");
    let mut stretch = Matrix4::IDENTITY;
    stretch.set_cell(0, 0, 1.5).expect("a cell");
    m.transform(Some(&mut egg), Some(stretch))
        .expect("the stretch");
    let at = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let ball = m.create_sphere(at(1.2, 0.1, 0.2), 0.6).expect("a ball");
    let rod = m
        .create_cylinder_or_cone(at(0.3, 0.1, -2.0), 0.4, at(0.1, 0.0, 2.0), 0.3)
        .expect("a rod");
    let mut r = Stream(77);
    let mut wrong = check_pair("ball", &egg, &ball, &mut r, 60);
    wrong.extend(check_pair("rod", &rod, &egg, &mut r, 60));
    assert!(wrong.is_empty(), "{}", wrong.join("\n"));
}

/// A 480 x 480 x 50 mm block with its top face on the given spline.
fn block_under(top: cw_geom::NurbsSurface) -> BRepBody {
    use cw_geom::Surface;
    let h = 24.0;
    let obb = OrientedBoundingBox3D::create(
        Point3::new(0.0, 0.0, -2.5),
        Vector3::X,
        Vector3::Y,
        2.0 * h,
        2.0 * h,
        5.0,
    )
    .expect("a box");
    let body = TemporaryBRepManager::get()
        .create_box(&obb)
        .expect("a block");
    let mut topo = body.topology().clone();
    let face = topo
        .parts_mut()
        .faces
        .iter_mut()
        .find(|f| matches!(&f.surface, Surface::Plane(p) if p.unit_normal().z > 0.5))
        .expect("the top");
    face.surface = Surface::Nurbs(top);
    BRepBody::from_built_topology(topo)
}

/// A 480 x 480 x 50 mm block whose top is one spline, flat but for a bump 1 mm high and
/// 0.3 mm to either side of `(x, y)`, the only place its knots are close.
fn block_with_a_bump(x: f64, y: f64) -> BRepBody {
    use cw_geom::{NurbsSurface, NurbsSurfaceProperties as Flags};
    let h = 24.0;
    let knots = |c: f64| {
        let mut k = vec![-h; 4];
        k.extend([-0.03, -0.015, 0.0, 0.015, 0.03].map(|d| c + d));
        k.extend([h; 4]);
        k
    };
    let (ku, kv) = (knots(x), knots(y));
    // Control points over the averages of their knots keep the parameters x and y.
    let mean = |k: &[f64], i: usize| (k[i + 1] + k[i + 2] + k[i + 3]) / 3.0;
    let mut net = Vec::new();
    for i in 0..9 {
        for j in 0..9 {
            let up = if (i, j) == (4, 4) { 0.225 } else { 0.0 };
            net.push(Point3::new(mean(&ku, i), mean(&kv, j), up));
        }
    }
    let top = NurbsSurface::create(3, 3, 9, 9, &net, &ku, &kv, &[], Flags::OPEN, Flags::OPEN)
        .expect("a spline");
    block_under(top)
}

#[test]
fn a_bump_between_close_knots_is_cut_off() {
    let m = TemporaryBRepManager::get();
    let (x, y) = (20.2, 20.35);
    let block = block_with_a_bump(x, y);
    let slab = |bottom: f64| {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, bottom + 1.0),
            Vector3::X,
            Vector3::Y,
            60.0,
            60.0,
            2.0,
        )
        .expect("a box");
        m.create_box(&obb).expect("a slab")
    };
    let cut = body_of(boolean(&block, &slab(0.05), Op::Subtract).expect("the cut"));
    assert_eq!(cut.faces().len(), 7);
    let edge = cut
        .edges()
        .into_iter()
        .filter_map(|e| cut.edge(e))
        .find(|e| e.start == e.end)
        .expect("the closed edge of the cut");
    let at = edge.curve.as_ref().expect("a curve");
    let r = edge.parameter_range().expect("a range");
    for k in 0..=100 {
        use cw_math::eval::CurveEvaluator;
        let t = r.start + r.length() * f64::from(k) / 100.0;
        let p = at.point_at(t).expect("a point");
        assert!((p.z - 0.05).abs() < 1e-6);
        assert!((p.x - x).hypot(p.y - y) < 0.03, "{p:?}");
    }
    // Above the bump there is nothing to cut.
    let whole = body_of(boolean(&block, &slab(0.101), Op::Subtract).expect("no cut"));
    assert_eq!(whole.faces().len(), 6);
    // A spline tool finds it too.
    let mut egg = m.create_sphere(Point3::ORIGIN, 2.0).expect("a ball");
    let mut stretch = Matrix4::IDENTITY;
    stretch.set_cell(0, 0, 1.5).expect("a cell");
    stretch.set_translation(Vector3::new(x + 0.3, y, 2.04));
    m.transform(Some(&mut egg), Some(stretch))
        .expect("the stretch");
    let cut = body_of(boolean(&block, &egg, Op::Subtract).expect("the cut"));
    assert_eq!(cut.faces().len(), 7);
}

/// A 480 x 480 x 50 mm block whose top is one spline, flat but for a ridge at x = 202 mm
/// falling straight to nothing 0.1 mm to either side. Along the ridge the top is quadratic,
/// one span from y = 201.5 to 205.5 mm with the given control heights (cm).
fn block_with_a_ridge(heights: [f64; 3]) -> BRepBody {
    use cw_geom::{NurbsSurface, NurbsSurfaceProperties as Flags};
    let xs = [-24.0, 20.19, 20.2, 20.21, 24.0];
    let ku = [-24.0, -24.0, 20.19, 20.2, 20.21, 24.0, 24.0];
    // Rows flat at the block's sides, falling to nothing over a span beside the ridge's.
    let ys = [-24.0, 0.0, 20.15, 20.35, 20.55, 22.0, 24.0];
    let kv = [
        -24.0, -24.0, -24.0, 20.15, 20.15, 20.55, 20.55, 24.0, 24.0, 24.0,
    ];
    let mut net = Vec::new();
    for (i, &x) in xs.iter().enumerate() {
        for (j, &y) in ys.iter().enumerate() {
            let up = if i == 2 && (2..5).contains(&j) {
                heights[j - 2]
            } else {
                0.0
            };
            net.push(Point3::new(x, y, up));
        }
    }
    let top = NurbsSurface::create(1, 2, 5, 7, &net, &ku, &kv, &[], Flags::OPEN, Flags::OPEN)
        .expect("a spline");
    block_under(top)
}

#[test]
fn a_ridge_crossed_twice_between_two_patches_is_cut_off() {
    let m = TemporaryBRepManager::get();
    let block = block_with_a_ridge([0.04, 0.16, 0.04]);
    let slab = |bottom: f64| {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, bottom + 1.0),
            Vector3::X,
            Vector3::Y,
            60.0,
            60.0,
            2.0,
        )
        .expect("a box");
        m.create_box(&obb).expect("a slab")
    };
    // the ridge is 0.1 cm high at its middle
    let whole = body_of(boolean(&block, &slab(0.1001), Op::Subtract).expect("no cut"));
    assert_eq!(whole.faces().len(), 6);
    let cut = body_of(boolean(&block, &slab(0.07), Op::Subtract).expect("the cut"));
    assert_eq!(cut.faces().len(), 7);
    let level: Vec<Point3> = cut
        .topology()
        .parts()
        .vertices
        .iter()
        .map(|v| v.point)
        .filter(|p| p.z > 0.01)
        .collect();
    // the cut's outline turns where it crosses the ridge: 0.04 + 0.24 t (1 - t) = 0.07
    assert_eq!(level.len(), 2, "{level:?}");
    let half = 0.4 * (0.25_f64 - 0.125).sqrt();
    for p in level {
        assert!(
            (p.z - 0.07).abs() < 1e-6 && (p.x - 20.2).abs() < 1e-6,
            "{p:?}"
        );
        assert!(((p.y - 20.35).abs() - half).abs() < 1e-6, "{p:?}");
    }
    // a round tool, and a spline one
    let ball = m
        .create_sphere(Point3::new(20.2, 20.35, 5.07), 5.0)
        .expect("a ball");
    let cut = body_of(boolean(&block, &ball, Op::Subtract).expect("the cut"));
    assert_eq!(cut.faces().len(), 7);
}

#[test]
fn rings_that_touch_at_a_point_do_not_cut_one_another() {
    // rings of 12.5 and 5 mm, and 10 and 2.5 mm: the lower one's top circle touches the upper
    // one's bottom circle from within
    let m = TemporaryBRepManager::get();
    let ring = |x: f64, z: f64, major: f64, minor: f64| {
        m.create_torus(Point3::new(x, 0.0, z), Vector3::Z, major, minor)
            .expect("a ring")
    };
    let (large, small) = (ring(0.0, 0.0, 1.25, 0.5), ring(0.25, 0.75, 1.0, 0.25));
    for (a, b) in [(&large, &small), (&small, &large)] {
        let cut = body_of(boolean(a, b, Op::Subtract).expect("nothing to cut"));
        assert_eq!((cut.faces().len(), cut.edges().len()), (1, 0));
        assert_eq!(
            cut.face(cut.faces()[0]).expect("a face").surface,
            a.face(a.faces()[0]).expect("a face").surface
        );
        let shared = body_of(boolean(a, b, Op::Intersect).expect("nothing shared"));
        assert!(shared.faces().is_empty());
        let both = body_of(boolean(a, b, Op::Union).expect("both"));
        assert_eq!((both.faces().len(), both.edges().len()), (2, 0));
    }
    // a thousandth of a millimetre nearer they cross
    let small = ring(0.25, 0.7499, 1.0, 0.25);
    let shared = body_of(boolean(&large, &small, Op::Intersect).expect("a sliver"));
    assert_eq!(shared.faces().len(), 2);
    // and as far apart they do not
    let small = ring(0.25, 0.7501, 1.0, 0.25);
    let shared = body_of(boolean(&large, &small, Op::Intersect).expect("nothing"));
    assert!(shared.faces().is_empty());
}

#[test]
fn a_small_ball_on_the_side_of_a_large_body_is_found() {
    let m = TemporaryBRepManager::get();
    let at = |x: f64, y: f64, z: f64| Point3::new(x, y, z);
    let (c, s) = (0.731_f64.cos(), 0.731_f64.sin());
    let drum = m
        .create_cylinder_or_cone(at(0.0, 0.0, -30.0), 20.0, at(0.0, 0.0, 30.0), 20.0)
        .expect("a drum");
    let horn = m
        .create_cylinder_or_cone(at(0.0, 0.0, -30.0), 26.0, at(0.0, 0.0, 30.0), 14.0)
        .expect("a horn");
    let globe = m.create_sphere(Point3::ORIGIN, 20.0).expect("a globe");
    let ring = m
        .create_torus(Point3::ORIGIN, Vector3::Z, 15.0, 5.0)
        .expect("a ring");
    for (k, body) in [drum, horn, globe, ring].iter().enumerate() {
        let ball = m
            .create_sphere(at(20.005 * c, 20.005 * s, 0.013), 0.02)
            .expect("a ball");
        let union = body_of(boolean(body, &ball, Op::Union).expect("the union"));
        assert_eq!(union.faces().len(), body.faces().len() + 1, "{k}");
        let cut = body_of(boolean(body, &ball, Op::Subtract).expect("the cut"));
        assert_eq!(cut.faces().len(), body.faces().len() + 1, "{k}");
    }
}

#[test]
fn a_shadow_ends_at_a_wall_seen_along_it() {
    // round and oval walls from 1 mm to 20 m across, upright and aslant, a hair to either side
    let m = TemporaryBRepManager::get();
    let started = std::time::Instant::now();
    for r in [0.05, 1.0, 1000.0] {
        for axis in [Vector3::Z, Vector3::new(0.3, -0.5, 0.8).normalized()] {
            let side = axis.cross(Vector3::X).normalized();
            let (a, b) = (Point3::ORIGIN, Point3::ORIGIN + axis * 0.5);
            let round = m.create_cylinder_or_cone(a, r, b, r).expect("a disc");
            let oval = m
                .create_elliptical_cylinder_or_cone(a, r, 0.6 * r, b, r, side)
                .expect("an oval");
            for (body, across) in [(&round, side), (&oval, side), (&oval, axis.cross(side))] {
                let far = if std::ptr::eq(body, &oval) && across != side {
                    0.6 * r
                } else {
                    r
                };
                let shadow = body.shadow(axis).expect("a shadow");
                for (by, covered) in [(-1e-6, true), (1e-6, false), (-0.5 * far, true)] {
                    let p = a + across * (far + by);
                    assert_eq!(shadow.covers(p).expect("an answer"), covered, "{r} {by}");
                }
            }
        }
    }
    // Following the wall in short steps took seconds for the largest.
    assert!(started.elapsed().as_secs_f64() < 5.0);
}
