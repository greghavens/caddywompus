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
