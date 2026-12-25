//! Three-point arcs reproduce recorded reference results bit for bit.
//!
//! Each line of `testdata/three_point_arcs.txt` holds three points (nine coordinates), a
//! `|`, then the recorded arc: centre, normal, reference direction, radius, start and end
//! angle. Every value is the hexadecimal bit pattern of an `f64`. The inputs span several
//! scales down to triangles whose edge cross product is below `1e-12`, near-collinear
//! triples, and sweeps on both sides of π.

use cw_geom::Arc3D;
use cw_math::Point3;

fn hex(s: &str) -> u64 {
    u64::from_str_radix(s, 16).expect("hex bit pattern")
}

#[test]
fn three_point_arcs_match_the_recorded_results() {
    let data = include_str!("testdata/three_point_arcs.txt");
    let mut cases = 0;
    for line in data.lines() {
        let (input, output) = line.split_once('|').expect("input|output");
        let v: Vec<f64> = input
            .split_whitespace()
            .map(|s| f64::from_bits(hex(s)))
            .collect();
        let want: Vec<u64> = output.split_whitespace().map(hex).collect();
        let p = |k: usize| Point3::new(v[k], v[k + 1], v[k + 2]);
        let arc = Arc3D::create_by_three_points(p(0), p(3), p(6)).expect("arc");
        let (c, n, r) = (arc.center(), arc.normal(), arc.reference_vector());
        let got = [
            c.x,
            c.y,
            c.z,
            n.x,
            n.y,
            n.z,
            r.x,
            r.y,
            r.z,
            arc.radius(),
            arc.start_angle(),
            arc.end_angle(),
        ]
        .map(f64::to_bits);
        assert_eq!(got.as_slice(), want.as_slice(), "{input}");
        cases += 1;
    }
    assert_eq!(cases, 300);
}
