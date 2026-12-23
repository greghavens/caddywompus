//! Mirrored cylinders and cones: points, normals and reported data, checked against values
//! recorded from the reference.

use cw_geom::{Cone, Cylinder, Surface};
use cw_math::eval::SurfaceEvaluator;
use cw_math::{Matrix4, Point2, Point3, Vector3};

/// Parses a C99 hexadecimal float (`-0x1.8p+1`).
fn f(s: &str) -> f64 {
    let (neg, t) = match s.strip_prefix('-') {
        Some(t) => (true, t),
        None => (false, s),
    };
    let t = t.strip_prefix("0x").unwrap();
    let (mant, exp) = t.split_once('p').unwrap();
    let (int, frac) = mant.split_once('.').unwrap_or((mant, ""));
    let mut bits: u64 = u64::from_str_radix(int, 16).unwrap();
    for c in frac.chars() {
        bits = (bits << 4) | u64::from(c.to_digit(16).unwrap());
    }
    let e: i32 = exp.parse().unwrap();
    let v = bits as f64 * 2f64.powi(e - 4 * frac.len() as i32);
    if neg { -v } else { v }
}

/// Distance in units in the last place (zeros of either sign are equal).
fn ulps(a: f64, b: f64) -> u64 {
    if a == b {
        return 0;
    }
    let key = |x: f64| {
        let i = x.to_bits() as i64;
        if i < 0 { i64::MIN - i } else { i }
    };
    key(a).abs_diff(key(b))
}

type V = [f64; 3];

/// The recorded values at `(0, 0)`, `(1.5, 0.5)` and `(−1, 2)` are matched to the bit, the
/// signs of zero components included. At
/// `(0.5, −2.5)` the recorded sine of the angle is one unit in the last place from the
/// correctly rounded value this build's runtime gives, so that sample is matched to two units
/// in the last place.
#[test]
fn mirrors_keep_points_and_normals_and_reverse_the_reported_axis() {
    let uvs = [(0.0, 0.0), (1.5, 0.5), (-1.0, 2.0), (0.5, -2.5)];
    #[allow(clippy::type_complexity)]
    let expect: Vec<(&str, &str, [V; 4], [V; 4], Option<(V, f64)>)> = vec![
        (
            "cyl",
            "before",
            [
                [f("0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.c1528065b7d50p+0"),
                    f("0x1.eaee8744b05f0p-1"),
                    f("0x1.8000000000000p+1"),
                ],
                [
                    f("-0x1.aa22657537205p-1"),
                    f("0x1.d18f6ead1b446p+0"),
                    f("-0x1.0000000000000p+1"),
                ],
                [
                    f("-0x1.9a2f7ef858b7dp+0"),
                    f("-0x1.326af0dcfcab0p+0"),
                    f("0x1.0000000000000p+0"),
                ],
            ],
            [
                [f("0x1.0000000000000p+0"), f("0x0.0p+0"), f("-0x0.0p+0")],
                [
                    f("0x1.c1528065b7d50p-1"),
                    f("0x1.eaee8744b05f0p-2"),
                    f("-0x0.0p+0"),
                ],
                [
                    f("-0x1.aa22657537205p-2"),
                    f("0x1.d18f6ead1b446p-1"),
                    f("-0x0.0p+0"),
                ],
                [
                    f("-0x1.9a2f7ef858b7ep-1"),
                    f("-0x1.326af0dcfcab1p-1"),
                    f("0x0.0p+0"),
                ],
            ],
            None,
        ),
        (
            "cyl",
            "mirror_y",
            [
                [f("0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.c1528065b7d50p+0"),
                    f("-0x1.eaee8744b05f0p-1"),
                    f("0x1.8000000000000p+1"),
                ],
                [
                    f("-0x1.aa22657537205p-1"),
                    f("-0x1.d18f6ead1b446p+0"),
                    f("-0x1.0000000000000p+1"),
                ],
                [
                    f("-0x1.9a2f7ef858b7dp+0"),
                    f("0x1.326af0dcfcab0p+0"),
                    f("0x1.0000000000000p+0"),
                ],
            ],
            [
                [f("0x1.0000000000000p+0"), f("0x0.0p+0"), f("-0x0.0p+0")],
                [
                    f("0x1.c1528065b7d50p-1"),
                    f("-0x1.eaee8744b05f0p-2"),
                    f("0x0.0p+0"),
                ],
                [
                    f("-0x1.aa22657537205p-2"),
                    f("-0x1.d18f6ead1b446p-1"),
                    f("0x0.0p+0"),
                ],
                [
                    f("-0x1.9a2f7ef858b7ep-1"),
                    f("0x1.326af0dcfcab1p-1"),
                    f("0x0.0p+0"),
                ],
            ],
            Some((
                [f("-0x0.0p+0"), f("-0x0.0p+0"), f("-0x1.0000000000000p+0")],
                f("0x0.0p+0"),
            )),
        ),
        (
            "cyl",
            "mirror_z",
            [
                [f("0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.c1528065b7d50p+0"),
                    f("0x1.eaee8744b05f0p-1"),
                    f("-0x1.8000000000000p+1"),
                ],
                [
                    f("-0x1.aa22657537205p-1"),
                    f("0x1.d18f6ead1b446p+0"),
                    f("0x1.0000000000000p+1"),
                ],
                [
                    f("-0x1.9a2f7ef858b7dp+0"),
                    f("-0x1.326af0dcfcab0p+0"),
                    f("-0x1.0000000000000p+0"),
                ],
            ],
            [
                [f("0x1.0000000000000p+0"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.c1528065b7d50p-1"),
                    f("0x1.eaee8744b05f0p-2"),
                    f("0x0.0p+0"),
                ],
                [
                    f("-0x1.aa22657537205p-2"),
                    f("0x1.d18f6ead1b446p-1"),
                    f("0x0.0p+0"),
                ],
                [
                    f("-0x1.9a2f7ef858b7ep-1"),
                    f("-0x1.326af0dcfcab1p-1"),
                    f("-0x0.0p+0"),
                ],
            ],
            Some((
                [f("-0x0.0p+0"), f("-0x0.0p+0"), f("0x1.0000000000000p+0")],
                f("0x0.0p+0"),
            )),
        ),
        (
            "cyl",
            "mirror_x",
            [
                [f("-0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("-0x1.c1528065b7d50p+0"),
                    f("0x1.eaee8744b05f0p-1"),
                    f("0x1.8000000000000p+1"),
                ],
                [
                    f("0x1.aa22657537205p-1"),
                    f("0x1.d18f6ead1b446p+0"),
                    f("-0x1.0000000000000p+1"),
                ],
                [
                    f("0x1.9a2f7ef858b7dp+0"),
                    f("-0x1.326af0dcfcab0p+0"),
                    f("0x1.0000000000000p+0"),
                ],
            ],
            [
                [f("-0x1.0000000000000p+0"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("-0x1.c1528065b7d50p-1"),
                    f("0x1.eaee8744b05f0p-2"),
                    f("0x0.0p+0"),
                ],
                [
                    f("0x1.aa22657537205p-2"),
                    f("0x1.d18f6ead1b446p-1"),
                    f("-0x0.0p+0"),
                ],
                [
                    f("0x1.9a2f7ef858b7ep-1"),
                    f("-0x1.326af0dcfcab1p-1"),
                    f("0x0.0p+0"),
                ],
            ],
            Some((
                [f("-0x0.0p+0"), f("-0x0.0p+0"), f("-0x1.0000000000000p+0")],
                f("0x0.0p+0"),
            )),
        ),
        (
            "cone",
            "before",
            [
                [f("0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.443fbe0e7f273p+1"),
                    f("0x1.6246ac369da87p+0"),
                    f("0x1.6ed965f23474cp+1"),
                ],
                [
                    f("-0x1.2c33fad7c0872p-1"),
                    f("0x1.47fa51dcde9e6p+0"),
                    f("-0x1.e921dd42f09bap+0"),
                ],
                [
                    f("-0x1.d6cb6a1848486p+0"),
                    f("-0x1.5fb1ad8c37b66p+0"),
                    f("0x1.e921dd42f09bap-1"),
                ],
            ],
            [
                [
                    f("0x1.e921dd42f09bap-1"),
                    f("0x0.0p+0"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("0x1.ad41039f47d70p-1"),
                    f("0x1.d50148b8f737bp-2"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("-0x1.971a09458cb06p-2"),
                    f("0x1.bcc448243e3eep-1"),
                    f("-0x1.2e9cd95baba34p-2"),
                ],
                [
                    f("-0x1.87dd7e1700edep-1"),
                    f("-0x1.24bb675ace4f6p-1"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
            ],
            None,
        ),
        (
            "cone",
            "mirror_y",
            [
                [f("0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.443fbe0e7f273p+1"),
                    f("-0x1.6246ac369da87p+0"),
                    f("0x1.6ed965f23474cp+1"),
                ],
                [
                    f("-0x1.2c33fad7c0872p-1"),
                    f("-0x1.47fa51dcde9e6p+0"),
                    f("-0x1.e921dd42f09bap+0"),
                ],
                [
                    f("-0x1.d6cb6a1848486p+0"),
                    f("0x1.5fb1ad8c37b66p+0"),
                    f("0x1.e921dd42f09bap-1"),
                ],
            ],
            [
                [
                    f("0x1.e921dd42f09bap-1"),
                    f("0x0.0p+0"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("0x1.ad41039f47d70p-1"),
                    f("-0x1.d50148b8f737bp-2"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("-0x1.971a09458cb06p-2"),
                    f("-0x1.bcc448243e3eep-1"),
                    f("-0x1.2e9cd95baba34p-2"),
                ],
                [
                    f("-0x1.87dd7e1700edep-1"),
                    f("0x1.24bb675ace4f6p-1"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
            ],
            Some((
                [f("-0x0.0p+0"), f("-0x0.0p+0"), f("-0x1.0000000000000p+0")],
                f("-0x1.3333333333333p-2"),
            )),
        ),
        (
            "cone",
            "mirror_z",
            [
                [f("0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.443fbe0e7f273p+1"),
                    f("0x1.6246ac369da87p+0"),
                    f("-0x1.6ed965f23474cp+1"),
                ],
                [
                    f("-0x1.2c33fad7c0872p-1"),
                    f("0x1.47fa51dcde9e6p+0"),
                    f("0x1.e921dd42f09bap+0"),
                ],
                [
                    f("-0x1.d6cb6a1848486p+0"),
                    f("-0x1.5fb1ad8c37b66p+0"),
                    f("-0x1.e921dd42f09bap-1"),
                ],
            ],
            [
                [
                    f("0x1.e921dd42f09bap-1"),
                    f("0x0.0p+0"),
                    f("0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("0x1.ad41039f47d70p-1"),
                    f("0x1.d50148b8f737bp-2"),
                    f("0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("-0x1.971a09458cb06p-2"),
                    f("0x1.bcc448243e3eep-1"),
                    f("0x1.2e9cd95baba34p-2"),
                ],
                [
                    f("-0x1.87dd7e1700edep-1"),
                    f("-0x1.24bb675ace4f6p-1"),
                    f("0x1.2e9cd95baba33p-2"),
                ],
            ],
            Some((
                [f("-0x0.0p+0"), f("-0x0.0p+0"), f("0x1.0000000000000p+0")],
                f("-0x1.3333333333333p-2"),
            )),
        ),
        (
            "cone",
            "mirror_x",
            [
                [f("-0x1.0000000000000p+1"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("-0x1.443fbe0e7f273p+1"),
                    f("0x1.6246ac369da87p+0"),
                    f("0x1.6ed965f23474cp+1"),
                ],
                [
                    f("0x1.2c33fad7c0872p-1"),
                    f("0x1.47fa51dcde9e6p+0"),
                    f("-0x1.e921dd42f09bap+0"),
                ],
                [
                    f("0x1.d6cb6a1848486p+0"),
                    f("-0x1.5fb1ad8c37b66p+0"),
                    f("0x1.e921dd42f09bap-1"),
                ],
            ],
            [
                [
                    f("-0x1.e921dd42f09bap-1"),
                    f("0x0.0p+0"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("-0x1.ad41039f47d70p-1"),
                    f("0x1.d50148b8f737bp-2"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
                [
                    f("0x1.971a09458cb06p-2"),
                    f("0x1.bcc448243e3eep-1"),
                    f("-0x1.2e9cd95baba34p-2"),
                ],
                [
                    f("0x1.87dd7e1700edep-1"),
                    f("-0x1.24bb675ace4f6p-1"),
                    f("-0x1.2e9cd95baba33p-2"),
                ],
            ],
            Some((
                [f("-0x0.0p+0"), f("-0x0.0p+0"), f("-0x1.0000000000000p+0")],
                f("-0x1.3333333333333p-2"),
            )),
        ),
    ];
    for (nm, mn, pts, normals, data) in expect {
        let mut s = if nm == "cyl" {
            Surface::Cylinder(Cylinder::create(Point3::ORIGIN, Vector3::Z, 2.0).unwrap())
        } else {
            Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 2.0, 0.3).unwrap())
        };
        let r = match mn {
            "before" => [1.0, 1.0, 1.0],
            "mirror_y" => [1.0, -1.0, 1.0],
            "mirror_z" => [1.0, 1.0, -1.0],
            _ => [-1.0, 1.0, 1.0],
        };
        let m = Matrix4::from_rows([
            [r[0], 0.0, 0.0, 0.0],
            [0.0, r[1], 0.0, 0.0],
            [0.0, 0.0, r[2], 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        if mn != "before" {
            s.transform_by(&m).unwrap();
        }
        for (i, (u, v)) in uvs.iter().enumerate() {
            let uv = Point2::new(*u, *v);
            let q = s.point_at(uv).unwrap();
            let n = s.normal_at_parameter(uv).unwrap();
            let limit = if i == 3 { 2 } else { 0 };
            for (got, want) in [([q.x, q.y, q.z], pts[i]), ([n.x, n.y, n.z], normals[i])] {
                for k in 0..3 {
                    let exact = got[k].to_bits() == want[k].to_bits();
                    assert!(
                        exact || (limit > 0 && ulps(got[k], want[k]) <= limit),
                        "{nm} {mn} sample {i}: {got:?} vs {want:?}"
                    );
                }
            }
        }
        if let Some((axis, half_angle)) = data {
            let (got_axis, got_half) = match &s {
                Surface::Cylinder(c) => (c.get_data().1, 0.0),
                Surface::Cone(c) => (c.get_data().1, c.get_data().3),
                _ => unreachable!(),
            };
            assert_eq!([got_axis.x, got_axis.y, got_axis.z], axis, "{nm} {mn}");
            assert_eq!(got_half, half_angle, "{nm} {mn}");
        }
    }
}
