//! Plane sections through the apex of a cone, checked bit for bit against values recorded
//! from the reference.

use std::f64::consts::PI;

use cw_geom::{Cone, Curve3D, Plane, Surface, SurfaceIntersection};
use cw_math::{Point3, Vector3};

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
        bits = (bits << 4) | c.to_digit(16).unwrap() as u64;
    }
    let e: i32 = exp.parse().unwrap();
    let v = bits as f64 * 2f64.powi(e - 4 * frac.len() as i32);
    if neg { -v } else { v }
}

type Line = ([f64; 3], [f64; 3]);

#[test]
fn apex_sections_match_the_reference() {
    let expect: Vec<(&str, Vec<Line>)> = vec![
        (
            "narrow_axis_oblique",
            vec![
                (
                    [
                        f("-0x1.c9f25c5bfeddap-1"),
                        f("0x1.c9f25c5bfeddap-2"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.0eaa3ebb9d993p-2"),
                        f("0x1.0eaa3ebb9d993p-3"),
                        f("0x1.e921dd42f09bap-1"),
                    ],
                ),
                (
                    [
                        f("0x1.c9f25c5bfeddap-1"),
                        f("-0x1.c9f25c5bfeddap-2"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.0eaa3ebb9d993p-2"),
                        f("0x1.0eaa3ebb9d993p-3"),
                        f("-0x1.e921dd42f09bap-1"),
                    ],
                ),
            ],
        ),
        (
            "narrow_axis_x",
            vec![
                (
                    [f("0x0.0p+0"), f("0x1.0000000000000p+0"), f("0x0.0p+0")],
                    [
                        f("0x0.0p+0"),
                        f("0x1.2e9cd95baba33p-2"),
                        f("0x1.e921dd42f09bap-1"),
                    ],
                ),
                (
                    [f("0x0.0p+0"), f("-0x1.0000000000000p+0"), f("0x0.0p+0")],
                    [
                        f("-0x0.0p+0"),
                        f("0x1.2e9cd95baba33p-2"),
                        f("-0x1.e921dd42f09bap-1"),
                    ],
                ),
            ],
        ),
        (
            "narrow_cut_two",
            vec![
                (
                    [
                        f("-0x1.3333333333333p-2"),
                        f("0x1.e86ab810ea912p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.6b229e6e012a4p-4"),
                        f("0x1.20ac926ebd395p-2"),
                        f("0x1.e921dd42f09bbp-1"),
                    ],
                ),
                (
                    [
                        f("-0x1.3333333333333p-2"),
                        f("-0x1.e86ab810ea912p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("0x1.6b229e6e012a4p-4"),
                        f("0x1.20ac926ebd395p-2"),
                        f("-0x1.e921dd42f09bbp-1"),
                    ],
                ),
            ],
        ),
        (
            "narrow_tangent",
            vec![(
                [f("0x1.0000000000000p+0"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.2e9cd95baba33p-2"),
                    f("0x0.0p+0"),
                    f("0x1.e921dd42f09bap-1"),
                ],
            )],
        ),
        (
            "narrow_tangent_y",
            vec![(
                [f("0x0.0p+0"), f("0x1.0000000000000p+0"), f("0x0.0p+0")],
                [
                    f("0x0.0p+0"),
                    f("0x1.2e9cd95baba33p-2"),
                    f("0x1.e921dd42f09bap-1"),
                ],
            )],
        ),
        ("narrow_touch_perp", vec![]),
        ("narrow_touch_steep", vec![]),
        (
            "q_axis_oblique",
            vec![
                (
                    [
                        f("-0x1.c9f25c5bfeddap-1"),
                        f("0x1.c9f25c5bfeddap-2"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.43d136248490fp-1"),
                        f("0x1.43d136248490fp-2"),
                        f("0x1.6a09e667f3bcdp-1"),
                    ],
                ),
                (
                    [
                        f("0x1.c9f25c5bfeddap-1"),
                        f("-0x1.c9f25c5bfeddap-2"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.43d136248490fp-1"),
                        f("0x1.43d136248490fp-2"),
                        f("-0x1.6a09e667f3bcdp-1"),
                    ],
                ),
            ],
        ),
        (
            "q_axis_x",
            vec![
                (
                    [f("0x0.0p+0"), f("0x1.0000000000000p+0"), f("0x0.0p+0")],
                    [
                        f("0x0.0p+0"),
                        f("0x1.6a09e667f3bccp-1"),
                        f("0x1.6a09e667f3bcdp-1"),
                    ],
                ),
                (
                    [f("0x0.0p+0"), f("-0x1.0000000000000p+0"), f("0x0.0p+0")],
                    [
                        f("-0x0.0p+0"),
                        f("0x1.6a09e667f3bccp-1"),
                        f("-0x1.6a09e667f3bcdp-1"),
                    ],
                ),
            ],
        ),
        (
            "q_cut_two",
            vec![
                (
                    [
                        f("-0x1.3333333333333p-2"),
                        f("0x1.e86ab810ea912p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.b27247aff148ep-3"),
                        f("0x1.595ce5cf4ccf1p-1"),
                        f("0x1.6a09e667f3bcdp-1"),
                    ],
                ),
                (
                    [
                        f("-0x1.3333333333333p-2"),
                        f("-0x1.e86ab810ea912p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("0x1.b27247aff148ep-3"),
                        f("0x1.595ce5cf4ccf1p-1"),
                        f("-0x1.6a09e667f3bcdp-1"),
                    ],
                ),
            ],
        ),
        (
            "q_tangent",
            vec![(
                [f("0x1.0000000000000p+0"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.6a09e667f3bccp-1"),
                    f("0x0.0p+0"),
                    f("0x1.6a09e667f3bcdp-1"),
                ],
            )],
        ),
        (
            "q_tangent_y",
            vec![(
                [f("0x0.0p+0"), f("0x1.0000000000000p+0"), f("0x0.0p+0")],
                [
                    f("0x0.0p+0"),
                    f("0x1.6a09e667f3bccp-1"),
                    f("0x1.6a09e667f3bcdp-1"),
                ],
            )],
        ),
        ("q_touch_perp", vec![]),
        ("q_touch_steep", vec![]),
        (
            "steep_axis_oblique",
            vec![
                (
                    [
                        f("-0x1.c9f25c5bfeddap-1"),
                        f("0x1.c9f25c5bfeddap-2"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.c8ccafe80c596p-1"),
                        f("0x1.c8ccafe80c596p-2"),
                        f("0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
                (
                    [
                        f("0x1.c9f25c5bfeddap-1"),
                        f("-0x1.c9f25c5bfeddap-2"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.c8ccafe80c596p-1"),
                        f("0x1.c8ccafe80c596p-2"),
                        f("-0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
            ],
        ),
        (
            "steep_axis_x",
            vec![
                (
                    [f("0x0.0p+0"), f("0x1.0000000000000p+0"), f("0x0.0p+0")],
                    [
                        f("0x0.0p+0"),
                        f("0x1.feb7a9b2c6d8bp-1"),
                        f("0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
                (
                    [f("0x0.0p+0"), f("-0x1.0000000000000p+0"), f("0x0.0p+0")],
                    [
                        f("-0x0.0p+0"),
                        f("0x1.feb7a9b2c6d8bp-1"),
                        f("-0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
            ],
        ),
        (
            "steep_cut_two",
            vec![
                (
                    [
                        f("-0x1.3333333333332p-2"),
                        f("0x1.e86ab810ea912p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.326e329e774ecp-2"),
                        f("0x1.e731815f683dfp-1"),
                        f("0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
                (
                    [
                        f("-0x1.3333333333332p-2"),
                        f("-0x1.e86ab810ea912p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("0x1.326e329e774ecp-2"),
                        f("0x1.e731815f683dfp-1"),
                        f("-0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
            ],
        ),
        (
            "steep_tangent",
            vec![(
                [f("0x1.0000000000000p+0"), f("0x0.0p+0"), f("0x0.0p+0")],
                [
                    f("0x1.feb7a9b2c6d8bp-1"),
                    f("0x0.0p+0"),
                    f("0x1.21bd54fc5f9a7p-4"),
                ],
            )],
        ),
        (
            "steep_tangent_y",
            vec![(
                [f("0x0.0p+0"), f("0x1.0000000000000p+0"), f("0x0.0p+0")],
                [
                    f("0x0.0p+0"),
                    f("0x1.feb7a9b2c6d8bp-1"),
                    f("0x1.21bd54fc5f9a7p-4"),
                ],
            )],
        ),
        ("steep_touch_perp", vec![]),
        (
            "steep_touch_steep",
            vec![
                (
                    [
                        f("-0x1.12a5546489602p-6"),
                        f("0x1.ffed9545fd849p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("-0x1.11f5342f47459p-6"),
                        f("0x1.fea54ac83e3b3p-1"),
                        f("0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
                (
                    [
                        f("-0x1.12a5546489602p-6"),
                        f("-0x1.ffed9545fd849p-1"),
                        f("0x0.0p+0"),
                    ],
                    [
                        f("0x1.11f5342f47459p-6"),
                        f("0x1.fea54ac83e3b3p-1"),
                        f("-0x1.21bd54fc5f9a7p-4"),
                    ],
                ),
            ],
        ),
    ];
    for (name, want) in expect {
        let (tag, plane_name) = name.split_once('_').unwrap();
        let h = match tag {
            "q" => PI / 4.0,
            "steep" => 1.5,
            "narrow" => 0.3,
            _ => unreachable!(),
        };
        let ta = h.tan();
        let n = match plane_name {
            "axis_x" => Vector3::new(1.0, 0.0, 0.0),
            "axis_oblique" => Vector3::new(1.0, 2.0, 0.0),
            "cut_two" => Vector3::new(1.0, 0.0, 0.3 * ta),
            "tangent" => Vector3::new(1.0, 0.0, -ta),
            "tangent_y" => Vector3::new(0.0, 1.0, -ta),
            "touch_perp" => Vector3::new(0.0, 0.0, 1.0),
            "touch_steep" => Vector3::new(0.3 * ta, 0.0, 1.0),
            _ => unreachable!(),
        };
        let cone = Surface::Cone(Cone::create(Point3::ORIGIN, Vector3::Z, 1.0, h).unwrap());
        let apex = Point3::new(0.0, 0.0, -1.0 / ta);
        let got = Plane::create(apex, n)
            .unwrap()
            .intersect_with_surface(&cone)
            .unwrap();
        let got: Vec<Line> = got
            .iter()
            .map(|hit| match hit {
                SurfaceIntersection::Curve(Curve3D::InfiniteLine(l)) => {
                    let (o, d) = (l.origin(), l.direction());
                    ([o.x, o.y, o.z], [d.x, d.y, d.z])
                }
                other => panic!("{name}: {other:?}"),
            })
            .collect();
        let bits = |v: &[Line]| -> Vec<[u64; 6]> {
            v.iter()
                .map(|(o, d)| [o[0], o[1], o[2], d[0], d[1], d[2]].map(|x| x.to_bits()))
                .collect()
        };
        assert_eq!(bits(&got), bits(&want), "{name}: {got:?} vs {want:?}");
    }
}
