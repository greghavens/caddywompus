//! One test per behaviour rule of the value types and evaluators, each asserting the exact
//! outcomes the rule defines: tolerances and equality, transforms and matrices, bounding
//! boxes, curve parameter validity, tangents and curvature, lengths, strokes, and surface
//! curvature, normals, iso curves and anomaly arrays.

mod common;

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use common::{Arc2, Arc3, Circle2, Cylinder, Helix3, PlaneXY, Segment2, Segment3, Sphere};
use cw_math::eval::{
    CurveEvaluator, EvalError, IsoDirection, NOT_PERIODIC_ARRAY_LEN, Periodicity,
    SurfaceDerivatives, SurfaceEvaluator, iso_direction_from_flag, surface_normal,
};
use cw_math::{
    BoundingBox2, BoundingBox3, MathError, Matrix3, Matrix4, OrientedBoundingBox3, Point2, Point3,
    Tolerance, Vector2, Vector3,
};

fn close(a: f64, b: f64, eps: f64) -> bool {
    (a - b).abs() <= eps
}

#[test]
fn global_tolerance_and_equality() {
    assert_eq!(
        Tolerance::GLOBAL.equal_point.to_bits(),
        0x3DDB_7CDF_D9D7_BDBB
    );
    assert_eq!(
        Tolerance::GLOBAL.equal_vector.to_bits(),
        0x3D71_9799_812D_EA11
    );
    assert!(Point3::ORIGIN.is_equal_to(Point3::new(0.9e-10, 0.0, 0.0)));
    assert!(!Point3::ORIGIN.is_equal_to(Point3::new(1.1e-10, 0.0, 0.0)));
    assert!(Vector3::ZERO.is_equal_to(Vector3::new(0.9e-12, 0.0, 0.0)));
    assert!(!Vector3::ZERO.is_equal_to(Vector3::new(1.1e-12, 0.0, 0.0)));
    // Vector equality compares the squared difference with 1e-24, with no square root.
    assert!(
        !Vector3::new(9.911_579_685_293_405e-13, 1.326_871_562_013_102_8e-13, 0.0)
            .is_equal_to(Vector3::ZERO)
    );
    assert!(
        !Vector3::new(7.842_847_828_486_446e-13, 6.204_009_827_458_806e-13, 0.0)
            .is_equal_to(Vector3::ZERO)
    );
}

#[test]
fn vector_transform_ignores_translation_and_bottom_row() {
    let mut v = Vector3::X;
    v.transform_by(&Matrix4::from_translation(Vector3::new(5.0, 6.0, 7.0)));
    assert_eq!(v, Vector3::X);
    let mut m = Matrix4::IDENTITY;
    m.m[3][0] = 5.0;
    m.m[3][3] = 7.0;
    assert_eq!(
        m.transform_vector(Vector3::new(1.0, 2.0, 3.0)),
        Vector3::new(1.0, 2.0, 3.0)
    );
    let mut w = Vector2::X;
    w.transform_by(&Matrix3::from_translation(Vector2::new(5.0, 6.0)));
    assert_eq!(w, Vector2::X);
}

#[test]
fn set_with_array_uses_the_first_values() {
    let mut p = Point3::ORIGIN;
    assert_eq!(p.set_with_array(&[1.0, 2.0, 3.0, 4.0]), Ok(()));
    assert_eq!(p, Point3::new(1.0, 2.0, 3.0));
    assert!(p.set_with_array(&[7.0, 8.0]).is_err());
    assert_eq!(p, Point3::new(1.0, 2.0, 3.0));
    let mut q = Point2::ORIGIN;
    assert_eq!(q.set_with_array(&[5.0, 6.0, 7.0]), Ok(()));
    assert_eq!(q, Point2::new(5.0, 6.0));
    let mut v = Vector2::ZERO;
    assert_eq!(
        v.set_with_array(&[1.0]),
        Err(MathError::InvalidArgument("coordinates"))
    );
    assert_eq!(v, Vector2::ZERO);
    let mut w = Vector3::ZERO;
    assert_eq!(w.set_with_array(&[1.0, 2.0, 3.0, 4.0]), Ok(()));
    assert_eq!(w, Vector3::new(1.0, 2.0, 3.0));

    let seventeen: Vec<f64> = (0..17).map(f64::from).collect();
    let m4 = Matrix4::from_array(&seventeen).unwrap();
    assert_eq!(m4.as_array().to_vec(), seventeen[..16].to_vec());
    assert!(Matrix4::from_array(&[0.0; 15]).is_err());
    let m3 = Matrix3::from_array(&seventeen[..10]).unwrap();
    assert_eq!(m3.as_array().to_vec(), seventeen[..9].to_vec());
    assert!(Matrix3::from_array(&seventeen[..8]).is_err());
    let mut n4 = Matrix4::IDENTITY;
    assert!(n4.set_with_array(&seventeen[..15]).is_err());
    assert_eq!(n4, Matrix4::IDENTITY);
}

#[test]
fn non_finite_values_are_stored_and_normalised_by_reciprocal() {
    let p = Point3::new(f64::NAN, f64::INFINITY, f64::NEG_INFINITY);
    assert!(p.x.is_nan());
    assert!(p.y.is_infinite() && p.y > 0.0);
    assert!(p.z.is_infinite() && p.z < 0.0);
    let mut v = Vector3::new(f64::NAN, 0.0, 0.0);
    v.normalize();
    assert!(v.x.is_nan());
    let n = Vector3::new(f64::INFINITY, 1.0, 0.0).normalized();
    assert!(n.x.is_nan() && n.y == 0.0 && n.z == 0.0);
    assert_eq!(
        Vector3::new(3.0, 4.0, 0.0).normalized(),
        Vector3::new(0.600_000_000_000_000_1, 0.8, 0.0)
    );
}

#[test]
fn transform_by_applies_self_first() {
    let mut m = Matrix4::from_translation(Vector3::X);
    m.transform_by(&Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN));
    assert!(
        m.transform_point(Point3::ORIGIN)
            .is_equal_to(Point3::new(0.0, 1.0, 0.0))
    );
    let rotation = Matrix3::rotation(FRAC_PI_2, Point2::ORIGIN);
    let mut t = Matrix3::from_translation(Vector2::X);
    t.transform_by(&rotation);
    assert_eq!(t, rotation * Matrix3::from_translation(Vector2::X));
}

#[test]
fn array_layout_and_coordinate_system_read_back() {
    let m = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0)).as_array();
    assert_eq!((m[3], m[7], m[11]), (1.0, 2.0, 3.0));
    let n = Matrix3::from_translation(Vector2::new(1.0, 2.0)).as_array();
    assert_eq!((n[2], n[5]), (1.0, 2.0));
    let c = Matrix3::from_array(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 0.0, 0.0, 1.0]).unwrap();
    assert_eq!(
        c.get_as_coordinate_system(),
        (
            Point2::new(3.0, 6.0),
            Vector2::new(1.0, 4.0),
            Vector2::new(2.0, 5.0)
        )
    );
}

#[test]
fn cells_are_addressed_by_flat_offset() {
    let cells: Vec<f64> = (0..16).map(f64::from).collect();
    let mut m = Matrix4::from_array(&cells).unwrap();
    assert_eq!(m.get_cell(0, 4), Ok(4.0));
    assert_eq!(m.get_cell(2, 6), Ok(14.0));
    assert_eq!(m.get_cell(3, 3), Ok(15.0));
    assert!(matches!(
        m.get_cell(4, 0),
        Err(MathError::IndexOutOfRange { .. })
    ));
    m.set_cell(0, 5, 9.0).unwrap();
    assert_eq!(m.m[1][1], 9.0);
    let n = Matrix3::from_array(&cells[..9]).unwrap();
    assert_eq!(n.get_cell(0, 3), Ok(3.0));
    assert_eq!(n.get_cell(1, 5), Ok(8.0));
    assert!(n.get_cell(3, 0).is_err());
}

#[test]
fn matrix_equality_compares_columns_above_the_bottom_row() {
    let with = |cells: &[(usize, usize, f64)]| {
        let mut m = Matrix4::IDENTITY;
        for &(r, c, v) in cells {
            m.m[r][c] = v;
        }
        m
    };
    let id = Matrix4::IDENTITY;
    assert!(id.is_equal_to(&with(&[(0, 1, 0.9e-12)])));
    assert!(!id.is_equal_to(&with(&[(0, 1, 1.1e-12)])));
    assert!(!id.is_equal_to(&with(&[(0, 1, 0.9e-12), (2, 1, -0.9e-12)])));
    assert!(id.is_equal_to(&with(&[(0, 1, 0.9e-12), (0, 2, 0.9e-12)])));
    assert!(id.is_equal_to(&with(&[(3, 2, 5e-12)])));
    assert!(id.is_equal_to(&with(&[(3, 0, 1e6)])));
    assert!(id.is_equal_to(&with(&[(3, 3, f64::NAN)])));
    assert!(!id.is_equal_to(&with(&[(0, 0, 1.0 + f64::NAN)])));
    let mut a = Matrix3::IDENTITY;
    a.m[2][0] = 1.0;
    assert!(Matrix3::IDENTITY.is_equal_to(&a));
    let mut b = Matrix3::IDENTITY;
    b.m[0][2] = 0.9e-12;
    b.m[1][2] = 0.9e-12;
    assert!(!Matrix3::IDENTITY.is_equal_to(&b));
}

#[test]
fn inversion_never_fails() {
    let diag = |s: f64| {
        let mut m = Matrix4::IDENTITY;
        (m.m[0][0], m.m[1][1], m.m[2][2]) = (s, s, s);
        m
    };
    let inv = diag(1e-4).inverse();
    assert_eq!((inv.m[0][0], inv.m[1][1], inv.m[2][2]), (1e4, 1e4, 1e4));
    assert_eq!(inv.m[3], [0.0, 0.0, 0.0, 1.0]);
    let mut singular = Matrix4::from_translation(Vector3::new(1.0, 2.0, 3.0));
    (singular.m[0][0], singular.m[1][1], singular.m[2][2]) = (0.0, 0.0, 0.0);
    let s = singular.inverse();
    assert!(s.m[..3].iter().flatten().all(|c| c.is_nan()));
    assert_eq!(s.m[3], [0.0, 0.0, 0.0, 1.0]);
    // General path: a small entry is not eliminated.
    let mut p = Matrix4::IDENTITY;
    p.m[1][0] = 1e-11;
    p.m[3][3] = 2.0;
    let pi = p.inverse();
    assert_eq!(pi.m[1][0], 0.0);
    assert_eq!(
        (pi.m[0][0], pi.m[1][1], pi.m[2][2], pi.m[3][3]),
        (1.0, 1.0, 1.0, 0.5)
    );
    // A bottom row within 1e-10 of (0, 0, 0, 1) is treated as exact.
    let mut snap = Matrix4::IDENTITY;
    snap.m[3][0] = 5e-11;
    assert_eq!(snap.inverse(), Matrix4::IDENTITY);
    let z = Matrix3::from_rows([[0.0; 3]; 3]).inverse();
    assert!(z.m.iter().flatten().all(|c| c.is_nan()));
    // Determinants of the upper-left blocks only.
    let mut d = Matrix4::IDENTITY;
    d.m[3][3] = 2.0;
    assert_eq!(d.determinant(), 1.0);
    let mut e = diag(1.0);
    (e.m[0][0], e.m[1][1], e.m[2][2], e.m[3][3]) = (2.0, 3.0, 4.0, 5.0);
    assert_eq!(e.determinant(), 24.0);
    let mut f = Matrix3::IDENTITY;
    f.m[2][2] = 7.0;
    assert_eq!(f.determinant(), 1.0);
}

#[test]
fn coordinate_systems_are_raw_and_alignment_checks_zero_axes() {
    let m = Matrix4::from_coordinate_system(
        Point3::ORIGIN,
        Vector3::X,
        Vector3::new(1.0, 1.0, 0.0),
        Vector3::Z * 2.0,
    );
    assert_eq!(m.get_as_coordinate_system().2, Vector3::new(1.0, 1.0, 0.0));
    let o = Point3::ORIGIN;
    let (x, y, z) = (Vector3::X, Vector3::Y, Vector3::Z);
    let a =
        Matrix4::align_coordinate_systems(o, x, Vector3::new(1.0, 1.0, 0.0), z * 2.0, o, x, y, z)
            .unwrap();
    assert!(
        a.transform_point(Point3::new(1.0, 1.0, 0.0))
            .is_equal_to(Point3::new(0.0, 1.0, 0.0))
    );
    // A coplanar from frame aligns to non-finite cells without an error.
    let flat = Matrix4::align_coordinate_systems(o, x, y, Vector3::new(1.0, 1.0, 0.0), o, x, y, z)
        .unwrap();
    assert!(flat.m.iter().flatten().all(|c| c.is_nan()));
    assert_eq!(
        Matrix4::align_coordinate_systems(o, x, Vector3::ZERO, z, o, x, y, z),
        Err(MathError::InvalidArgument("from_y"))
    );
    assert_eq!(
        Matrix4::align_coordinate_systems(o, x, Vector3::ZERO, z, o, Vector3::ZERO, y, z),
        Err(MathError::InvalidArgument("from_y"))
    );
    assert_eq!(
        Matrix4::align_coordinate_systems(o, x, y, Vector3::new(1e-13, 0.0, 0.0), o, x, y, z),
        Err(MathError::InvalidArgument("from_z"))
    );
}

#[test]
fn rotate_to_2d_signs_and_zero_vectors() {
    let m = Matrix3::rotate_to(Vector2::X, -Vector2::Y).unwrap();
    assert!(m.transform_vector(Vector2::X).is_equal_to(-Vector2::Y));
    assert_eq!(m.m[1][0], (-FRAC_PI_2).sin());
    assert_eq!(m.m[0][0], (-FRAC_PI_2).cos());
    assert_eq!(
        Matrix3::rotate_to(Vector2::ZERO, Vector2::X),
        Err(MathError::InvalidArgument("from"))
    );
    assert_eq!(
        Matrix3::rotate_to(Vector2::X, Vector2::ZERO),
        Err(MathError::InvalidArgument("to"))
    );
    assert_eq!(
        Matrix3::rotate_to(Vector2::ZERO, Vector2::ZERO),
        Err(MathError::InvalidArgument("from"))
    );
    assert_eq!(
        Matrix3::rotate_to(Vector2::new(1e-13, 0.0), Vector2::X),
        Err(MathError::InvalidArgument("from"))
    );
    let half = Matrix3::rotate_to(Vector2::X, -Vector2::X).unwrap();
    assert_eq!(half.m[0][0], -1.0);
    assert_eq!(half.m[1][0], 1.224_646_799_147_353_2e-16);
    assert_eq!(
        Matrix3::rotate_to(Vector2::new(f64::NAN, 0.0), Vector2::X),
        Ok(Matrix3::IDENTITY)
    );
}

#[test]
fn rotation_accepts_any_axis() {
    assert_eq!(
        Matrix4::rotation(1.0, Vector3::ZERO, Point3::new(1.0, 2.0, 3.0)),
        Matrix4::IDENTITY
    );
    let tiny = Matrix4::rotation(1.0, Vector3::new(1e-13, 0.0, 0.0), Point3::ORIGIN);
    assert_eq!(tiny.m[1][1], 1.0);
    assert_eq!(tiny.m[2][2], 1.0);
    assert_eq!(tiny.m[1][2], -8.414_709_848_078_966e-14);
    assert_eq!(tiny.m[2][1], 8.414_709_848_078_966e-14);
    let quarter = Matrix4::rotation(FRAC_PI_2, Vector3::Z, Point3::ORIGIN);
    assert_eq!(quarter.m[0][0], 2.220_446_049_250_313e-16);
    assert_eq!(quarter.m[0][1], -1.0);
    assert_eq!(quarter.m[1][0], 1.0);
    assert_eq!(quarter.m[2][2], 1.0);
    assert_eq!(quarter.translation(), Vector3::ZERO);
}

#[test]
fn rotate_to_antiparallel_axis_and_raw_cross_product() {
    let from = Vector3::new(0.01, 0.0, 0.1);
    let m = Matrix4::rotate_to(from, -from, None).unwrap();
    // Quaternion w = cos(π/2), vector part the normalised perpendicular itself (sin(π/2) = 1).
    let w = 6.123_233_995_736_766e-17;
    let a = Vector3::new(0.1, 0.0, -0.01).normalized();
    let (x, y, z) = (a.x, a.y, a.z);
    let (z2, y2, xw2, xx2) = (z + z, y + y, (x + x) * w, (x + x) * x);
    let expected = Matrix4::from_rows([
        [
            1.0 - (z2 * z + y2 * y),
            y2 * x - w * z2,
            z2 * x + w * y2,
            0.0,
        ],
        [w * z2 + y2 * x, 1.0 - (z2 * z + xx2), z2 * y - xw2, 0.0],
        [z2 * x - w * y2, z2 * y + xw2, 1.0 - (y2 * y + xx2), 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ]);
    assert_eq!(m, expected);
    let flip = Matrix4::rotate_to(Vector3::X, -Vector3::X, None).unwrap();
    assert!(flip.transform_vector(Vector3::Z).is_equal_to(-Vector3::Z));
    assert!(flip.transform_vector(Vector3::X).is_equal_to(-Vector3::X));
    let about_z = Matrix4::rotate_to(Vector3::X, -Vector3::X, Some(Vector3::Z)).unwrap();
    assert!(about_z.transform_vector(Vector3::Z).is_equal_to(Vector3::Z));
    assert!(
        about_z
            .transform_vector(Vector3::Y)
            .is_equal_to(-Vector3::Y)
    );
    assert_eq!(
        Matrix4::rotate_to(Vector3::X, -Vector3::X, Some(Vector3::new(1.0, 1.0, 0.0))),
        Ok(flip)
    );
    // The raw cross product (0, 0, 1e-14) is too short to normalise: a near-identity result.
    let small = Matrix4::rotate_to(
        Vector3::new(1e-7, 0.0, 0.0),
        Vector3::new(0.0, 1e-7, 0.0),
        None,
    )
    .unwrap();
    assert!(
        small
            .m
            .iter()
            .flatten()
            .zip(Matrix4::IDENTITY.m.iter().flatten())
            .all(|(a, b)| (a - b).abs() <= 2e-14)
    );
}

#[test]
fn point_transform_multiplies_by_the_reciprocal_of_w() {
    let mut m = Matrix4::IDENTITY;
    m.m[3][3] = 2.0;
    assert_eq!(
        m.transform_point(Point3::new(2.0, 4.0, 6.0)),
        Point3::new(1.0, 2.0, 3.0)
    );
    m.m[3][3] = 3.0;
    assert_eq!(
        m.transform_point(Point3::new(5.0, 7.0, 10.0)),
        Point3::new(
            1.666_666_666_666_666_5,
            2.333_333_333_333_333,
            3.333_333_333_333_333
        )
    );
    let mut n = Matrix3::IDENTITY;
    n.m[2][2] = 3.0;
    assert_eq!(
        n.transform_point(Point2::new(5.0, 7.0)),
        Point2::new(1.666_666_666_666_666_5, 2.333_333_333_333_333)
    );
}

#[test]
fn bounding_box_corners_and_setters() {
    let b = BoundingBox3::new(Point3::new(1.0, 0.0, 5.0), Point3::new(0.0, 1.0, 2.0));
    assert_eq!(
        (b.min, b.max),
        (Point3::new(0.0, 0.0, 2.0), Point3::new(1.0, 1.0, 5.0))
    );
    let mut c = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
    c.set_min_point(Point2::new(2.0, 0.0));
    assert_eq!(
        (c.min, c.max),
        (Point2::new(2.0, 0.0), Point2::new(2.0, 1.0))
    );
    let mut d = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
    d.set_max_point(Point2::new(-1.0, 0.5));
    assert_eq!(
        (d.min, d.max),
        (Point2::new(-1.0, 0.0), Point2::new(-1.0, 0.5))
    );
    let r = BoundingBox3::new(
        Point3::new(-4.122_175_063_618_756, 0.0, 0.0),
        Point3::new(5.375_837_745_546_892, 1.0, 1.0),
    );
    assert_eq!(r.max.x, 5.375_837_745_546_891_5);
    let s = BoundingBox2::new(Point2::new(-0.3, 0.0), Point2::new(0.1, 1.0));
    assert_eq!(s.max.x, 0.100_000_000_000_000_03);
    let nan_max = BoundingBox3::new(Point3::ORIGIN, Point3::new(f64::NAN, 1.0, 1.0));
    assert_eq!((nan_max.min.x, nan_max.max.x), (0.0, 0.0));
    let nan_min = BoundingBox3::new(Point3::new(f64::NAN, 0.0, 0.0), Point3::new(1.0, 1.0, 1.0));
    assert!(nan_min.min.x.is_nan() && nan_min.max.x.is_nan());
}

#[test]
fn bounding_box_containment_and_intersection() {
    let b = BoundingBox3::new(Point3::ORIGIN, Point3::new(1.0, 1.0, 1.0));
    assert!(b.contains(Point3::new(1.0, 1.0, 1.0)));
    assert!(b.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
    assert!(!b.contains(Point3::new(1.0 + 2e-10, 0.0, 0.0)));
    assert!(b.contains(Point3::new(-0.5e-10, 0.0, 0.0)));
    assert!(!b.contains(Point3::new(1.0 + 1e-10, 0.0, 0.0)));
    let big = BoundingBox3::new(Point3::ORIGIN, Point3::new(10.0, 10.0, 10.0));
    let px = 10.0 + 9e-11;
    assert_eq!(big.contains(Point3::new(px, 5.0, 5.0)), (px - 10.0) < 1e-10);
    let inverted = BoundingBox3 {
        min: Point3::new(2.0, 0.0, 0.0),
        max: Point3::new(1.0, 1.0, 1.0),
    };
    assert!(!inverted.contains(Point3::new(1.5, 0.5, 0.5)));
    let flat = BoundingBox2::new(Point2::ORIGIN, Point2::new(1.0, 1.0));
    assert!(!flat.contains(Point2::new(1.0 + 1e-12, 0.0)));
    assert!(b.intersects(&BoundingBox3::new(
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(2.0, 1.0, 1.0)
    )));
    assert!(!b.intersects(&BoundingBox3::new(
        Point3::new(1.0 + 1e-12, 0.0, 0.0),
        Point3::new(2.0, 1.0, 1.0)
    )));
}

#[test]
fn oriented_box_rules() {
    let c = Point3::ORIGIN;
    let make =
        |w: Vector3, l: f64, wi: f64, h: f64| OrientedBoundingBox3::new(c, Vector3::X, w, l, wi, h);
    assert!(make(Vector3::Y, 0.0, 1.0, 1.0).is_ok());
    assert_eq!(
        make(Vector3::Y, -1.0, 1.0, 1.0),
        Err(MathError::InvalidArgument("length"))
    );
    assert!(make(Vector3::Y, f64::INFINITY, 1.0, 1.0).is_ok());
    assert!(make(Vector3::Y, f64::NAN, 1.0, 1.0).is_ok());
    assert_eq!(
        make(Vector3::Y, 1.0, f64::NAN, 1.0),
        Err(MathError::InvalidArgument("width"))
    );
    assert_eq!(
        make(Vector3::Y, 1.0, 1.0, f64::NAN),
        Err(MathError::InvalidArgument("height"))
    );
    assert_eq!(
        make(Vector3::new(1e-11, 1.0, 0.0), 1.0, 1.0, 1.0),
        Err(MathError::InvalidArgument("width_direction"))
    );
    let skew = make(Vector3::new(1e-13, 1.0, 0.0), 1.0, 1.0, 1.0).unwrap();
    assert_eq!(
        skew.width_direction(),
        Vector3::new(1e-13, 1.0, 0.0).normalized()
    );
    assert!(!skew.contains(Point3::new(0.4, 0.5, 0.2)));
    let b = make(Vector3::Y, 2.0, 2.0, 2.0).unwrap();
    assert!(b.contains(Point3::new(1.0, 0.0, 0.0)));
    assert!(!b.contains(Point3::new(1.0 + 1e-12, 0.0, 0.0)));
    let long = make(Vector3::Y, f64::INFINITY, 1.0, 1.0).unwrap();
    assert!(long.contains(Point3::new(1e300, 0.0, 0.0)));
    let mut s = b;
    assert!(s.set_length(f64::NAN).is_err());
    assert_eq!(
        OrientedBoundingBox3::new(c, Vector3::ZERO, Vector3::ZERO, 1.0, 1.0, 1.0),
        Err(MathError::InvalidArgument("length_direction"))
    );
}

#[test]
fn curve_parameters_are_validated_by_distance_past_the_ends() {
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert_eq!(
        seg.point_at(1.0 + 5e-11),
        Ok(Point3::new(1.0 + 5e-11, 0.0, 0.0))
    );
    assert!(matches!(
        seg.point_at(1.0 + 2e-10),
        Err(EvalError::ParameterOutOfRange { .. })
    ));
    assert_eq!(seg.point_at(-5e-11), Ok(Point3::new(-5e-11, 0.0, 0.0)));
    let short = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1e-6, 0.0, 0.0),
    };
    assert!(short.point_at(1.0 + 1e-5).is_ok());
    assert!(short.point_at(1.0 + 1e-3).is_err());
    let nan = seg.point_at(f64::NAN).unwrap();
    assert!(nan.x.is_nan() && nan.y.is_nan() && nan.z.is_nan());

    // A failing batch element leaves every output untouched; an empty batch fails.
    let mut out = [Point3::new(11.0, -2.0, 3.0), Point3::new(-4.0, 7.0, 1.0)];
    assert!(seg.points_at(&[0.5, 2.0], &mut out).is_err());
    assert_eq!(
        out,
        [Point3::new(11.0, -2.0, 3.0), Point3::new(-4.0, 7.0, 1.0)]
    );
    assert_eq!(seg.points_at(&[], &mut []), Err(EvalError::EmptyInput));

    // Arcs accept parameters a whole number of turns from their range.
    let arc = Arc2 {
        center: Point2::ORIGIN,
        radius: 1.0,
        start: 0.0,
        end: FRAC_PI_2,
    };
    let p = arc.point_at(TAU + 0.1).unwrap();
    assert!(close(p.x, 0.1f64.cos(), 1e-15) && close(p.y, 0.1f64.sin(), 1e-15));
    assert!(arc.point_at(-0.1).is_err());
    let circle = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    assert!(
        circle
            .point_at(3.0 * PI)
            .unwrap()
            .is_equal_to(Point2::new(-1.0, 0.0))
    );

    // General curves: rejected far from both ends, accepted near an end.
    let h = Helix3 {
        radius: 1.0,
        rise_per_radian: 0.0,
        turns: 1.0,
    };
    assert!(h.point_at(TAU + 1.0).is_err());
    assert!(h.point_at(TAU + 1e-11).is_ok());
}

#[test]
fn tangent_is_the_raw_derivative_and_curvature_is_never_an_error() {
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 2.0,
    };
    assert_eq!(c.tangent(0.0), Ok(Vector2::new(0.0, 2.0)));
    assert_eq!(c.curvature(0.0), Ok((Vector2::new(-1.0, 0.0), 0.5)));
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    assert_eq!(seg.tangent(0.5), Ok(Vector3::X));
    assert_eq!(seg.curvature(0.5), Ok((Vector3::ZERO, 0.0)));
    let degenerate = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::ORIGIN,
    };
    assert_eq!(degenerate.tangent(0.5), Ok(Vector3::ZERO));
    let (dir, k) = degenerate.curvature(0.5).unwrap();
    assert!(k.is_nan() && dir.x.is_nan() && dir.y.is_nan() && dir.z.is_nan());
    // A curvature at or below 1e-12 keeps an unnormalised direction.
    let huge = Circle2 {
        center: Point2::ORIGIN,
        radius: 1e13,
    };
    let (dir, k) = huge.curvature(0.0).unwrap();
    assert!(close(k, 1e-13, 1e-28));
    assert!(close(dir.length(), 1e-13, 1e-28));
}

#[test]
fn length_sign_and_parameter_at_length_overrun() {
    let h = Helix3 {
        radius: 1.0,
        rise_per_radian: 0.0,
        turns: 1.0,
    };
    assert!(close(h.length_between(1.0, 0.0).unwrap(), -1.0, 1e-12));
    assert!(close(h.length_between(0.0, 1.0).unwrap(), 1.0, 1e-12));
    let end = h.parameter_at_length(0.0, 100.0).unwrap();
    assert!(end > TAU - 1e-9 && end <= TAU, "{end}");
    assert!(close(h.parameter_at_length(0.0, 1.0).unwrap(), 1.0, 1e-9));

    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(2.0, 0.0, 0.0),
    };
    assert_eq!(seg.parameter_at_length(0.0, 3.0), Ok(1.5));
    assert_eq!(seg.length_between(1.0, 0.0), Ok(2.0));

    let arc = Arc3 {
        radius: 1.0,
        start: 0.0,
        end: PI,
    };
    assert!(close(
        arc.length_between(FRAC_PI_2, 0.0).unwrap(),
        3.0 * FRAC_PI_2,
        1e-14
    ));

    let unit = Segment2 {
        p0: Point2::ORIGIN,
        p1: Point2::new(1.0, 0.0),
    };
    assert_eq!(unit.parameter_at_length(0.0, 5.0), Ok(1.0));
    assert_eq!(unit.parameter_at_length(0.0, -1.0), Ok(0.0));
    assert_eq!(unit.parameter_at_length(0.5, 0.1), Ok(0.0));
}

#[test]
fn strokes_point_counts() {
    let c = Circle2 {
        center: Point2::ORIGIN,
        radius: 1.0,
    };
    let mut pts = Vec::new();
    c.strokes(0.0, TAU, 0.1, &mut pts).unwrap();
    assert_eq!(pts.len(), 8);
    assert_eq!(pts[0], Point2::new(1.0, 0.0));
    assert!(pts[7].distance_to(Point2::new(1.0, 0.0)) <= 1e-14);
    c.strokes(0.0, TAU, 1e-4, &mut pts).unwrap();
    assert_eq!(pts.len(), 224);
    c.strokes(0.0, 1.0, 5.0, &mut pts).unwrap();
    assert_eq!(pts.len(), 2);
    c.strokes(1.0, 0.0, 0.1, &mut pts).unwrap();
    assert_eq!(pts.len(), 1501);
    let seg = Segment3 {
        p0: Point3::ORIGIN,
        p1: Point3::new(1.0, 0.0, 0.0),
    };
    let mut line = Vec::new();
    seg.strokes(0.0, 1.0, 0.01, &mut line).unwrap();
    assert_eq!(line, vec![Point3::ORIGIN, Point3::new(1.0, 0.0, 0.0)]);
    assert_eq!(
        seg.strokes(0.0, 1.0, 0.0, &mut line),
        Err(EvalError::InvalidTolerance)
    );
    assert_eq!(
        seg.strokes(0.0, 1.0, -1.0, &mut line),
        Err(EvalError::InvalidTolerance)
    );
}

#[test]
fn surface_curvature_formula_and_order() {
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 2.0,
    };
    let c = s.curvature(Point2::new(0.3, 0.4)).unwrap();
    assert!(close(c.max_curvature, 0.589_377_052_905_487_6, 1e-12));
    assert!(close(c.min_curvature, 0.589_377_052_905_487_6, 1e-12));
    assert!(
        (c.max_tangent - Vector3::new(0.955_336_489_125_606, 0.295_520_206_661_339_5, 0.0))
            .length()
            <= 1e-12
    );
    let plane = PlaneXY {
        origin: Point3::ORIGIN,
    };
    let p = plane.curvature(Point2::new(1.0, 2.0)).unwrap();
    assert_eq!((p.max_curvature, p.min_curvature), (-1e12, -1e12));
    assert_eq!(p.max_tangent, Vector3::ZERO);
    let cyl = Cylinder { radius: 3.0 };
    let k = cyl.curvature(Point2::new(0.5, 0.0)).unwrap();
    assert_eq!((k.max_curvature, k.min_curvature), (-1e12, -1e12));
    assert_eq!(k.max_tangent, Vector3::ZERO);
}

#[test]
fn geometry_evaluators_report_no_iso_curve() {
    assert_eq!(iso_direction_from_flag(true), IsoDirection::U);
    assert_eq!(iso_direction_from_flag(false), IsoDirection::V);
    let cyl = Cylinder { radius: 3.0 };
    let mut spans = Vec::new();
    cyl.iso_curve_spans(0.5, iso_direction_from_flag(true), &mut spans)
        .unwrap();
    assert!(spans.is_empty());
}

#[test]
fn parameter_anomaly_arrays_have_two_entries() {
    assert_eq!(NOT_PERIODIC_ARRAY_LEN, 2);
    assert_eq!(Periodicity::to_array(None), ([0.0, 0.0], 2));
    assert_eq!(
        Periodicity::to_array(Some(Periodicity {
            period: TAU,
            start: -PI
        })),
        ([TAU, -PI], 2)
    );
}

#[test]
fn area_needs_a_face() {
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    assert_eq!(s.area(), Err(EvalError::NotSupported));
}

#[test]
fn surface_normal_degeneracy() {
    let flat = |du: Vector3, dv: Vector3| SurfaceDerivatives {
        du,
        dv,
        ..SurfaceDerivatives::default()
    };
    assert_eq!(
        surface_normal(&flat(Vector3::X * 1e-7, Vector3::Y * 1e-7), false, false),
        Vector3::ZERO
    );
    assert_eq!(
        surface_normal(&flat(Vector3::X * 1e-5, Vector3::Y * 1e-5), false, false),
        Vector3::Z
    );
    assert_eq!(
        surface_normal(&flat(Vector3::ZERO, Vector3::ZERO), false, false),
        Vector3::ZERO
    );
    assert_eq!(
        surface_normal(&flat(Vector3::ZERO, Vector3::Y), false, false),
        Vector3::ZERO
    );
    let s = Sphere {
        center: Point3::ORIGIN,
        radius: 1.0,
    };
    let pole = s.normal_at_parameter(Point2::new(0.0, FRAC_PI_2)).unwrap();
    assert!(pole.is_equal_to_with(Vector3::Z, Tolerance::new(0.0, 1e-15)));
}

/// Parallel and perpendicular tests: only a genuinely zero-length vector (squared length at
/// most 1e-24) is an error; NaN or infinite components never count as zero length, carry NaN
/// into the final comparison and give `false`.
#[test]
fn parallel_and_perpendicular_with_non_finite_components() {
    let nan = f64::NAN;
    let inf = f64::INFINITY;
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    assert_eq!(Vector3::new(nan, 0.0, 0.0).is_parallel_to(x), Ok(false));
    assert_eq!(x.is_parallel_to(Vector3::new(nan, 0.0, 0.0)), Ok(false));
    assert_eq!(Vector3::new(inf, 0.0, 0.0).is_parallel_to(x), Ok(false));
    assert_eq!(x.is_parallel_to(Vector3::new(-inf, 0.0, 0.0)), Ok(false));
    assert_eq!(
        Vector3::new(inf, inf, 0.0).is_parallel_to(Vector3::new(1.0, 1.0, 0.0)),
        Ok(false)
    );
    assert_eq!(
        Vector3::new(nan, 0.0, 0.0).is_perpendicular_to(y),
        Ok(false)
    );
    assert_eq!(
        y.is_perpendicular_to(Vector3::new(nan, 0.0, 0.0)),
        Ok(false)
    );
    assert_eq!(
        Vector3::new(inf, 0.0, 0.0).is_perpendicular_to(y),
        Ok(false)
    );
    assert_eq!(
        x.is_perpendicular_to(Vector3::new(0.0, inf, 0.0)),
        Ok(false)
    );
    // A zero-length partner is still an error, whatever the other vector holds.
    assert_eq!(
        Vector3::new(nan, 0.0, 0.0).is_parallel_to(Vector3::ZERO),
        Err(MathError::ZeroLengthParallelTest)
    );
    assert_eq!(
        Vector3::ZERO.is_perpendicular_to(Vector3::new(nan, 0.0, 0.0)),
        Err(MathError::ZeroLengthPerpendicularTest)
    );
    assert_eq!(
        Vector3::new(1e-13, 0.0, 0.0).is_parallel_to(Vector3::new(nan, 0.0, 0.0)),
        Err(MathError::ZeroLengthParallelTest)
    );
    // Finite sanity cases.
    assert_eq!(x.is_parallel_to(Vector3::new(-2.0, 0.0, 0.0)), Ok(true));
    assert_eq!(x.is_perpendicular_to(Vector3::new(0.0, 3.0, 0.0)), Ok(true));
    assert_eq!(Vector3::new(1.0, 1e-13, 0.0).is_parallel_to(x), Ok(true));
    // 2D follows the same rules.
    let x2 = Vector2::new(1.0, 0.0);
    assert_eq!(Vector2::new(nan, 0.0).is_parallel_to(x2), Ok(false));
    assert_eq!(Vector2::new(nan, 0.0).is_perpendicular_to(x2), Ok(false));
    assert_eq!(Vector2::new(inf, 0.0).is_parallel_to(x2), Ok(false));
    assert_eq!(Vector2::new(inf, 0.0).is_perpendicular_to(x2), Ok(false));
    assert_eq!(x2.is_parallel_to(Vector2::new(nan, 0.0)), Ok(false));
    assert_eq!(x2.is_perpendicular_to(Vector2::new(nan, 0.0)), Ok(false));
}

/// The caller-tolerance point comparison: squared distance against `t²`, inclusive, so a
/// negative tolerance acts as its magnitude, NaN never compares equal, an infinite tolerance
/// accepts any finite pair, and the same infinite coordinate on both sides never compares
/// equal.
#[test]
fn point_equality_by_caller_tolerance_edge_cases() {
    let o = Point3::ORIGIN;
    let q = Point3::new(0.3, 0.4, 0.0);
    assert!(o.is_equal_to_by_tolerance(q, 0.5));
    assert!(!o.is_equal_to_by_tolerance(q, 0.4999));
    assert!(o.is_equal_to_by_tolerance(q, -0.5));
    assert!(!o.is_equal_to_by_tolerance(q, f64::NAN));
    assert!(o.is_equal_to_by_tolerance(q, f64::INFINITY));
    assert!(o.is_equal_to_by_tolerance(Point3::new(1e-170, 0.0, 0.0), 0.0));
    let inf = Point3::new(f64::INFINITY, 0.0, 0.0);
    assert!(inf.is_equal_to_by_tolerance(o, f64::INFINITY));
    assert!(!inf.is_equal_to_by_tolerance(inf, f64::INFINITY));
    assert!(!inf.is_equal_to_by_tolerance(inf, 1.0));
}

/// A rejected rotate-to leaves the matrix bit-identical; the `from` check comes first.
#[test]
fn rejected_rotate_to_leaves_the_matrix_unchanged() {
    let cells: Vec<f64> = (1..=16).map(f64::from).collect();
    let before = Matrix4::from_array(&cells).expect("16 values");
    let x = Vector3::new(1.0, 0.0, 0.0);
    let y = Vector3::new(0.0, 1.0, 0.0);
    let cases = [
        (Vector3::ZERO, y, None, "from"),
        (x, Vector3::ZERO, None, "to"),
        (Vector3::ZERO, Vector3::ZERO, None, "from"),
        (x, y, Some(Vector3::ZERO), "axis"),
    ];
    for (from, to, axis, name) in cases {
        let mut m = before;
        assert_eq!(
            m.set_to_rotate_to(from, to, axis),
            Err(MathError::InvalidArgument(name))
        );
        assert_eq!(
            m.as_array().map(f64::to_bits),
            before.as_array().map(f64::to_bits)
        );
    }
    let before2 = Matrix3::from_array(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0]).expect("9");
    let x2 = Vector2::new(1.0, 0.0);
    for (from, to, name) in [
        (Vector2::ZERO, x2, "from"),
        (x2, Vector2::ZERO, "to"),
        (Vector2::ZERO, Vector2::ZERO, "from"),
    ] {
        let mut m = before2;
        assert_eq!(
            m.set_to_rotate_to(from, to),
            Err(MathError::InvalidArgument(name))
        );
        assert_eq!(
            m.as_array().map(f64::to_bits),
            before2.as_array().map(f64::to_bits)
        );
    }
    // A NaN `from` is not zero-length: the 2D call succeeds with the identity.
    let mut m = before2;
    assert_eq!(m.set_to_rotate_to(Vector2::new(f64::NAN, 0.0), x2), Ok(()));
    assert_eq!(m, Matrix3::IDENTITY);
}
