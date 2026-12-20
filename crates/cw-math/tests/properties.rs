//! Property tests for invariants of the value types.

use std::f64::consts::PI;

use cw_math::{BoundingBox3, Matrix3, Matrix4, OrientedBoundingBox3, Point2, Point3, Tolerance, Vector2, Vector3};
use proptest::prelude::*;

fn coord() -> impl Strategy<Value = f64> {
    -1e3..1e3f64
}

fn vec3() -> impl Strategy<Value = Vector3> {
    (coord(), coord(), coord()).prop_map(|(x, y, z)| Vector3::new(x, y, z))
}

fn vec2() -> impl Strategy<Value = Vector2> {
    (coord(), coord()).prop_map(|(x, y)| Vector2::new(x, y))
}

fn pt3() -> impl Strategy<Value = Point3> {
    (coord(), coord(), coord()).prop_map(|(x, y, z)| Point3::new(x, y, z))
}

fn unit3() -> impl Strategy<Value = Vector3> {
    vec3().prop_filter_map("non-zero", |v| (v.length() > 1e-3).then(|| v.normalized()))
}

fn angle() -> impl Strategy<Value = f64> {
    -10.0..10.0f64
}

fn rigid() -> impl Strategy<Value = Matrix4> {
    (angle(), unit3(), pt3(), vec3()).prop_map(|(a, axis, o, t)| {
        let mut m = Matrix4::rotation(a, axis, o).unwrap();
        m.transform_by(&Matrix4::from_translation(t));
        m
    })
}

proptest! {
    #[test]
    fn normalize_gives_unit_or_leaves_unchanged(v in vec3(), s in -30i32..3) {
        let v = v * 10f64.powi(s);
        let n = v.normalized();
        if v.length() > 1e-12 {
            prop_assert!((n.length() - 1.0).abs() < 1e-15);
            prop_assert!(n.is_parallel_to(v).unwrap());
        } else {
            prop_assert_eq!(n, v);
        }
    }

    #[test]
    fn angle_is_in_range_and_symmetric(a in vec3(), b in vec3()) {
        let x = a.angle_to(b);
        prop_assert!((0.0..=PI).contains(&x));
        prop_assert_eq!(x, b.angle_to(a));
        let y = Vector2::new(a.x, a.y).angle_to(Vector2::new(b.x, b.y));
        prop_assert!((0.0..=PI).contains(&y));
    }

    #[test]
    fn cross_is_perpendicular_and_lagrange(a in vec3(), b in vec3()) {
        let c = a.cross(b);
        let scale = a.length() * b.length();
        prop_assert!(c.dot(a).abs() <= 1e-9 * scale * a.length().max(1.0));
        prop_assert!(c.dot(b).abs() <= 1e-9 * scale * b.length().max(1.0));
        let lhs = c.length_squared() + a.dot(b).powi(2);
        let rhs = a.length_squared() * b.length_squared();
        prop_assert!((lhs - rhs).abs() <= 1e-12 * rhs.max(1.0));
        prop_assert_eq!(b.cross(a), -c);
    }

    #[test]
    fn point_equality_is_symmetric(p in pt3(), d in vec3(), tol in -10.0..10.0f64) {
        let q = p + d * 1e-3;
        prop_assert_eq!(p.is_equal_to_by_tolerance(q, tol), q.is_equal_to_by_tolerance(p, tol));
        prop_assert_eq!(p.is_equal_to_by_tolerance(q, tol), p.is_equal_to_by_tolerance(q, -tol));
        prop_assert!(p.is_equal_to(p));
    }

    #[test]
    fn rigid_inverse_round_trips(m in rigid(), p in pt3()) {
        let inv = m.inverse().unwrap();
        let back = inv.transform_point(m.transform_point(p));
        prop_assert!(back.is_equal_to_by_tolerance(p, 1e-9));
        prop_assert!((m.determinant() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn transform_by_composes_in_order(a in rigid(), b in rigid(), p in pt3()) {
        let mut ab = a;
        ab.transform_by(&b);
        let direct = b.transform_point(a.transform_point(p));
        prop_assert!(ab.transform_point(p).is_equal_to_by_tolerance(direct, 1e-8));
    }

    #[test]
    fn rotation_preserves_lengths(m in rigid(), v in vec3()) {
        let w = m.transform_vector(v);
        prop_assert!((w.length() - v.length()).abs() <= 1e-12 * v.length().max(1.0));
    }

    #[test]
    fn rotate_to_maps_direction(from in unit3(), to in unit3(), s in 0.1..10.0f64) {
        let r = Matrix4::rotate_to(from * s, to, None).unwrap();
        let mapped = r.transform_vector(from);
        prop_assert!((mapped - to).length() < 1e-9, "{:?} -> {:?}", mapped, to);
        prop_assert_eq!(r.translation(), Vector3::ZERO);
        prop_assert!((r.determinant() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn rotate_to_2d_maps_direction(from in vec2(), to in vec2()) {
        prop_assume!(from.length() > 1e-3 && to.length() > 1e-3);
        let r = Matrix3::rotate_to(from, to);
        let mapped = r.transform_vector(from.normalized());
        prop_assert!((mapped - to.normalized()).length() < 1e-9);
    }

    #[test]
    fn align_maps_frames(fo in pt3(), to in pt3(), a in rigid()) {
        let (_, x, y, z) = a.get_as_coordinate_system();
        let m = Matrix4::align_coordinate_systems(fo, Vector3::X, Vector3::Y, Vector3::Z, to, x, y, z).unwrap();
        prop_assert!(m.transform_point(fo).is_equal_to_by_tolerance(to, 1e-9));
        prop_assert!(m.transform_vector(Vector3::X).is_equal_to_with(x, Tolerance::new(0.0, 1e-12)));
    }

    #[test]
    fn array_round_trip(cells in proptest::array::uniform16(coord())) {
        let m = Matrix4::from_array(&cells).unwrap();
        prop_assert_eq!(m.as_array(), cells);
        let mut n = Matrix4::IDENTITY;
        n.set_with_array(&cells).unwrap();
        prop_assert_eq!(n, m);
    }

    #[test]
    fn bbox_invariants(pts in proptest::collection::vec(pt3(), 1..20), q in pt3()) {
        let b = BoundingBox3::from_points(&pts).unwrap();
        for &p in &pts {
            prop_assert!(b.contains(p));
        }
        let mut c = b;
        c.expand(q);
        prop_assert!(c.contains(q));
        prop_assert!(c.intersects(&b) && b.intersects(&c));
        let single = BoundingBox3::new(q, q);
        prop_assert_eq!(b.intersects(&single), b.contains(q));
    }

    #[test]
    fn obb_contains_center_and_corners(c in pt3(), l in unit3(), w in unit3(), sizes in (0.0..100.0f64, 0.0..100.0f64, 0.0..100.0f64)) {
        let w = l.cross(w);
        prop_assume!(w.length() > 1e-3);
        let w = (w - l * l.dot(w)).normalized();
        prop_assume!(l.is_perpendicular_to(w).unwrap());
        let b = OrientedBoundingBox3::new(c, l, w, sizes.0, sizes.1, sizes.2).unwrap();
        prop_assert!(b.contains(c));
        let aabb = b.axis_aligned();
        let slack = Vector3::new(1e-9, 1e-9, 1e-9);
        let grown = BoundingBox3::new(aabb.min - slack, aabb.max + slack);
        for corner in b.corners() {
            prop_assert!(grown.contains(corner));
        }
    }

    #[test]
    fn matrix3_inverse_round_trip(a in angle(), o in (coord(), coord()), t in vec2(), p in (coord(), coord())) {
        let m = Matrix3::rotation(a, Point2::new(o.0, o.1)) * Matrix3::from_translation(t);
        let p = Point2::new(p.0, p.1);
        let back = m.inverse().unwrap().transform_point(m.transform_point(p));
        prop_assert!(back.is_equal_to_by_tolerance(p, 1e-9));
    }
}
