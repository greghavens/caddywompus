//! The geometric queries of a mesh body (§7.3) against recorded answers.
//!
//! Each probe is a mesh built from coordinate and index lists (stored in
//! single precision, as the reference stores them) with the answers the
//! reference gave for it, compared bit for bit.

#![allow(clippy::unreadable_literal)]

use cw_mesh::mesh_data::PolygonFace;
use cw_mesh::{MeshBody, PolygonMesh};

struct Ray {
    origin: [f64; 3],
    direction: [f64; 3],
    hits: &'static [[u64; 3]],
}

struct Probe {
    nodes: &'static [u32],
    triangles: &'static [i32],
    area: u64,
    volume: u64,
    closed: bool,
    oriented: bool,
    bbox: [[u64; 3]; 2],
    obb_center: [u64; 3],
    obb_lengths: [u64; 3],
    obb_directions: [[u64; 3]; 3],
    rays: &'static [Ray],
}

fn body(p: &Probe) -> MeshBody {
    let mut mesh = PolygonMesh::new();
    for n in p.nodes.chunks(3) {
        mesh.add_node([
            f32::from_bits(n[0]),
            f32::from_bits(n[1]),
            f32::from_bits(n[2]),
        ]);
    }
    for t in p.triangles.chunks(3) {
        mesh.add_face(PolygonFace::Triangle([t[0], t[1], t[2]]));
    }
    let mut b = MeshBody::new("probe");
    b.set_mesh(mesh);
    b
}

fn bits3(v: [f64; 3]) -> [u64; 3] {
    v.map(f64::to_bits)
}

#[test]
fn area_volume_closed_oriented_and_box() {
    for (name, p) in PROBES {
        let b = body(p);
        assert_eq!(b.area().to_bits(), p.area, "{name} area {}", b.area());
        assert_eq!(b.is_closed(), p.closed, "{name} closed");
        assert_eq!(b.is_oriented(), p.oriented, "{name} oriented");
        assert_eq!(
            b.volume().to_bits(),
            p.volume,
            "{name} volume {}",
            b.volume()
        );
        let (lo, hi) = b.bounding_box().unwrap();
        assert_eq!([bits3(lo), bits3(hi)], p.bbox, "{name} box");
    }
}

/// `cube`
const CUBE: Probe = Probe {
    nodes: &[
        0x3f000000, 0xbf800000, 0x40000000, 0x3fc00000, 0xbf800000, 0x40000000, 0x3fc00000,
        0x3f800000, 0x40000000, 0x3f000000, 0x3f800000, 0x40000000, 0x3f000000, 0xbf800000,
        0x40a00000, 0x3fc00000, 0xbf800000, 0x40a00000, 0x3fc00000, 0x3f800000, 0x40a00000,
        0x3f000000, 0x3f800000, 0x40a00000,
    ],
    triangles: &[
        0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
        3, 0, 4, 3, 4, 7,
    ],
    area: 0x4036000000000000,
    volume: 0x4018000000000000,
    closed: true,
    oriented: true,
    bbox: [
        [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
        [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
    ],
    obb_center: [0x3ff0000000000000, 0x0000000000000000, 0x400c000000000000],
    obb_lengths: [0x3ff0000000000000, 0x4000000000000000, 0x4008000000000000],
    obb_directions: [
        [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
            ],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[
                [0x3fe0000000000000, 0x3fd3333340000000, 0x400c000000000000],
                [0x3ff8000000000000, 0x3fd3333340000000, 0x400c000000000000],
            ],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3ff8000000000000, 0x0000000000000000, 0x4008000000000000],
            ],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
    ],
};

/// `cube_inverted`
const CUBE_INVERTED: Probe = Probe {
    nodes: &[
        0x3f000000, 0xbf800000, 0x40000000, 0x3fc00000, 0xbf800000, 0x40000000, 0x3fc00000,
        0x3f800000, 0x40000000, 0x3f000000, 0x3f800000, 0x40000000, 0x3f000000, 0xbf800000,
        0x40a00000, 0x3fc00000, 0xbf800000, 0x40a00000, 0x3fc00000, 0x3f800000, 0x40a00000,
        0x3f000000, 0x3f800000, 0x40a00000,
    ],
    triangles: &[
        0, 1, 2, 0, 2, 3, 4, 6, 5, 4, 7, 6, 0, 5, 1, 0, 4, 5, 1, 6, 2, 1, 5, 6, 2, 7, 3, 2, 6, 7,
        3, 4, 0, 3, 7, 4,
    ],
    area: 0x4036000000000000,
    volume: 0xc018000000000000,
    closed: true,
    oriented: true,
    bbox: [
        [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
        [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
    ],
    obb_center: [0x3ff0000000000000, 0x0000000000000000, 0x400c000000000000],
    obb_lengths: [0x3ff0000000000000, 0x4000000000000000, 0x4008000000000000],
    obb_directions: [
        [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
            ],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[
                [0x3fe0000000000000, 0x3fd3333340000000, 0x400c000000000000],
                [0x3ff8000000000000, 0x3fd3333340000000, 0x400c000000000000],
            ],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3ff8000000000000, 0x0000000000000000, 0x4008000000000000],
            ],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
    ],
};

/// `cube_open`
const CUBE_OPEN: Probe = Probe {
    nodes: &[
        0x3f000000, 0xbf800000, 0x40000000, 0x3fc00000, 0xbf800000, 0x40000000, 0x3fc00000,
        0x3f800000, 0x40000000, 0x3f000000, 0x3f800000, 0x40000000, 0x3f000000, 0xbf800000,
        0x40a00000, 0x3fc00000, 0xbf800000, 0x40a00000, 0x3fc00000, 0x3f800000, 0x40a00000,
        0x3f000000, 0x3f800000, 0x40a00000,
    ],
    triangles: &[
        4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7,
    ],
    area: 0x4034000000000000,
    volume: 0x0000000000000000,
    closed: false,
    oriented: true,
    bbox: [
        [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
        [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
    ],
    obb_center: [0x3ff0000000000000, 0x0000000000000000, 0x400c000000000000],
    obb_lengths: [0x3ff0000000000000, 0x4000000000000000, 0x4008000000000000],
    obb_directions: [
        [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[
                [0x3fe0000000000000, 0x3fd3333340000000, 0x400c000000000000],
                [0x3ff8000000000000, 0x3fd3333340000000, 0x400c000000000000],
            ],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3ff8000000000000, 0x0000000000000000, 0x4008000000000000],
            ],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
    ],
};

/// `cube_one_flipped`
const CUBE_ONE_FLIPPED: Probe = Probe {
    nodes: &[
        0x3f000000, 0xbf800000, 0x40000000, 0x3fc00000, 0xbf800000, 0x40000000, 0x3fc00000,
        0x3f800000, 0x40000000, 0x3f000000, 0x3f800000, 0x40000000, 0x3f000000, 0xbf800000,
        0x40a00000, 0x3fc00000, 0xbf800000, 0x40a00000, 0x3fc00000, 0x3f800000, 0x40a00000,
        0x3f000000, 0x3f800000, 0x40a00000,
    ],
    triangles: &[
        1, 2, 0, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
        3, 0, 4, 3, 4, 7,
    ],
    area: 0x4036000000000000,
    volume: 0x0000000000000000,
    closed: true,
    oriented: false,
    bbox: [
        [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
        [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
    ],
    obb_center: [0x3ff0000000000000, 0x0000000000000000, 0x400c000000000000],
    obb_lengths: [0x3ff0000000000000, 0x4000000000000000, 0x4008000000000000],
    obb_directions: [
        [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x3ff0000000000000, 0x0000000000000000],
        [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
            ],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[
                [0x3fe0000000000000, 0x3fd3333340000000, 0x400c000000000000],
                [0x3ff8000000000000, 0x3fd3333340000000, 0x400c000000000000],
            ],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x3ff8000000000000, 0x0000000000000000, 0x4008000000000000],
            ],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
            ],
        },
    ],
};

/// `fin3`
const FIN3: Probe = Probe {
    nodes: &[
        0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f000000,
        0x3f800000, 0x00000000, 0x3f000000, 0xbf800000, 0x00000000, 0x3f000000, 0x00000000,
        0x3f800000,
    ],
    triangles: &[0, 1, 2, 1, 0, 3, 0, 1, 4],
    area: 0x3ff8000000000000,
    volume: 0x0000000000000000,
    closed: false,
    oriented: false,
    bbox: [
        [0x0000000000000000, 0xbff0000000000000, 0x0000000000000000],
        [0x3ff0000000000000, 0x3ff0000000000000, 0x3ff0000000000000],
    ],
    obb_center: [0x3fe0000000000002, 0xbc80000000000000, 0xbc80000000000000],
    obb_lengths: [0x3ff6a09e667f3bcb, 0x3fea20bd700c2c40, 0x3ff279a74590331e],
    obb_directions: [
        [0x0000000000000000, 0xbfe6a09e667f3bcd, 0x3fe6a09e667f3bcd],
        [0x3fea20bd700c2c3e, 0x3fda20bd700c2c3e, 0x3fda20bd700c2c3e],
        [0xbfe279a74590331d, 0x3fe279a74590331d, 0x3fe279a74590331d],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
            ],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[[0x3fc99999a0000000, 0x3fd3333340000000, 0x0000000000000000]],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
    ],
};

/// `rot_box`
const ROT_BOX: Probe = Probe {
    nodes: &[
        0xbefca9d9, 0xbfe2e7fe, 0xbfaec185, 0xbe161239, 0xbf8ba83e, 0xc0009b9f, 0xbfd69c70,
        0x3deb640a, 0xbfc75a62, 0xc001824f, 0xbf1112ff, 0xbf69c952, 0x3fd69c70, 0xbdeb640a,
        0x3fc75a62, 0x4001824f, 0x3f1112ff, 0x3f69c952, 0x3efca9d9, 0x3fe2e7fe, 0x3faec185,
        0x3e161239, 0x3f8ba83e, 0x40009b9f,
    ],
    triangles: &[
        0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6,
        3, 0, 4, 3, 4, 7,
    ],
    area: 0x403bffffe030d461,
    volume: 0x401fffffc37cabe2,
    closed: true,
    oriented: true,
    bbox: [
        [0xc0003049e0000000, 0xbffc5cffc0000000, 0xc0001373e0000000],
        [0x40003049e0000000, 0x3ffc5cffc0000000, 0x40001373e0000000],
    ],
    obb_center: [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
    obb_lengths: [0x40100000002ce7a1, 0x3fefffffe8009755, 0x400000000185c323],
    obb_directions: [
        [0x3fe15c6e6813b413, 0x3fda8637b23a92de, 0x3fe761be757da7ef],
        [0xbfd6341785aac2af, 0xbfe5cfeffbc6741b, 0x3fe49d6e6c80dc50],
        [0x3fe87b450b1bcdbc, 0xbfe34bcfe26cf175, 0xbfccee6e61708151],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0xbfce69e800000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x3ff508dc00000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x3ff508dc80000000],
                [0x3ff0000000000000, 0x0000000000000000, 0xbfce69e600000000],
            ],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbfd676e000000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff3386100000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
    ],
};

/// `tetra`
const TETRA: Probe = Probe {
    nodes: &[
        0x3dcccccd, 0x3e4ccccd, 0x3e99999a, 0x40000000, 0x3dcccccd, 0xbecccccd, 0x3f333333,
        0x3ff33333, 0x3e4ccccd, 0x3ecccccd, 0x3f19999a, 0x3fd9999a,
    ],
    triangles: &[0, 2, 1, 0, 1, 3, 1, 2, 3, 2, 0, 3],
    area: 0x401b24a93b119d45,
    volume: 0x3fe9fea27e3b0cf5,
    closed: true,
    oriented: true,
    bbox: [
        [0x3fb99999a0000000, 0x3fb99999a0000000, 0xbfd99999a0000000],
        [0x4000000000000000, 0x3ffe666660000000, 0x3ffb333340000000],
    ],
    obb_center: [0x3ff3a01a41ebf63a, 0x3fdf8665e2903901, 0x3fdb72dac62936e4],
    obb_lengths: [0x40000f54d08c5419, 0x3ffe28af2a75164b, 0x3ff49be8210d44db],
    obb_directions: [
        [0xbfc320dee9201404, 0xbfe4b8f18485c7ed, 0x3fe7e916c745bb1d],
        [0x3fedf2d38d94516a, 0xbfd58882f1a57e90, 0xbfbabb1e1387580b],
        [0x3fd46ad3895510f4, 0x3fe5e0d8fa1df3cb, 0x3fe500c00a05e38e],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3fd1502400000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3fe4a88200000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
    ],
};

/// `sphere`
const SPHERE: Probe = Probe {
    nodes: &[
        0x3e4ccccd, 0x3e99999a, 0x3f8ccccd, 0x3f462683, 0x3e99999a, 0x3f7c5ea7, 0x3f32767b,
        0x3f164675, 0x3f7c5ea7, 0x3ef959b6, 0x3f4c1014, 0x3f7c5ea7, 0x3e4ccccd, 0x3f5fc01d,
        0x3f7c5ea7, 0xbdb233a6, 0x3f4c1014, 0x3f7c5ea7, 0xbe982029, 0x3f164675, 0x3f7c5ea7,
        0xbebf8039, 0x3e99999a, 0x3f7c5ea7, 0xbe982029, 0x3c54c936, 0x3f7c5ea7, 0xbdb233a6,
        0xbe49d9ec, 0x3f7c5ea7, 0x3e4ccccd, 0xbe8c4d06, 0x3f7c5ea7, 0x3ef959b6, 0xbe49d9ec,
        0x3f7c5ea7, 0x3f32767b, 0x3c54c936, 0x3f7c5ea7, 0x3fa15d50, 0x3e99999a, 0x3f292106,
        0x3f8f2cee, 0x3f549083, 0x3f292106, 0x3f3af6ea, 0x3f9bf9bb, 0x3f292106, 0x3e4ccccd,
        0x3fae2a1d, 0x3f292106, 0xbea92106, 0x3f9bf9bb, 0x3f292106, 0xbf37f376, 0x3f549083,
        0x3f292106, 0xbf5c543a, 0x3e99999a, 0x3f292106, 0xbf37f376, 0xbe6bdba6, 0x3f292106,
        0xbea92106, 0xbf1e59dc, 0x3f292106, 0x3e4ccccd, 0xbf42baa0, 0x3f292106, 0x3f3af6ea,
        0xbf1e59dc, 0x3f292106, 0x3f8f2cee, 0xbe6bdba6, 0x3f292106, 0x3fcafc20, 0x3e99999a,
        0x3e3233a6, 0x3fb33845, 0x3f7e2f54, 0x3e3233a6, 0x3f6495ba, 0x3fc00512, 0x3e3233a6,
        0x3e4ccccd, 0x3fd7c8ed, 0x3e3233a6, 0xbefc5ea7, 0x3fc00512, 0x3e3233a6, 0xbf800512,
        0x3f7e2f54, 0x3e3233a6, 0xbf97c8ed, 0x3e99999a, 0x3e3233a6, 0xbf800512, 0xbec92b74,
        0x3e3233a6, 0xbefc5ea7, 0xbf66708a, 0x3e3233a6, 0x3e4ccccd, 0xbf8afc20, 0x3e3233a6,
        0x3f6495ba, 0xbf66708a, 0x3e3233a6, 0x3fb33845, 0xbec92b74, 0x3e3233a6, 0x3fd9999a,
        0x3e99999a, 0xbecccccd, 0x3fbfe07b, 0x3f866666, 0xbecccccd, 0x3f733333, 0x3fccad48,
        0xbecccccd, 0x3e4ccccd, 0x3fe66666, 0xbecccccd, 0xbf0ccccd, 0x3fccad48, 0xbecccccd,
        0xbf8cad48, 0x3f866666, 0xbecccccd, 0xbfa66666, 0x3e99999a, 0xbecccccd, 0xbf8cad48,
        0xbee66666, 0xbecccccd, 0xbf0ccccd, 0xbf7fc0f6, 0xbecccccd, 0x3e4ccccd, 0xbf99999a,
        0xbecccccd, 0x3f733333, 0xbf7fc0f6, 0xbecccccd, 0x3fbfe07b, 0xbee66666, 0xbecccccd,
        0x3fcafc20, 0x3e99999a, 0xbf7959b6, 0x3fb33845, 0x3f7e2f54, 0xbf7959b6, 0x3f6495ba,
        0x3fc00512, 0xbf7959b6, 0x3e4ccccd, 0x3fd7c8ed, 0xbf7959b6, 0xbefc5ea7, 0x3fc00512,
        0xbf7959b6, 0xbf800512, 0x3f7e2f54, 0xbf7959b6, 0xbf97c8ed, 0x3e99999a, 0xbf7959b6,
        0xbf800512, 0xbec92b74, 0xbf7959b6, 0xbefc5ea7, 0xbf66708a, 0xbf7959b6, 0x3e4ccccd,
        0xbf8afc20, 0xbf7959b6, 0x3f6495ba, 0xbf66708a, 0xbf7959b6, 0x3fb33845, 0xbec92b74,
        0xbf7959b6, 0x3fa15d50, 0x3e99999a, 0xbfbaf6ea, 0x3f8f2cee, 0x3f549083, 0xbfbaf6ea,
        0x3f3af6ea, 0x3f9bf9bb, 0xbfbaf6ea, 0x3e4ccccd, 0x3fae2a1d, 0xbfbaf6ea, 0xbea92106,
        0x3f9bf9bb, 0xbfbaf6ea, 0xbf37f376, 0x3f549083, 0xbfbaf6ea, 0xbf5c543a, 0x3e99999a,
        0xbfbaf6ea, 0xbf37f376, 0xbe6bdba6, 0xbfbaf6ea, 0xbea92106, 0xbf1e59dc, 0xbfbaf6ea,
        0x3e4ccccd, 0xbf42baa0, 0xbfbaf6ea, 0x3f3af6ea, 0xbf1e59dc, 0xbfbaf6ea, 0x3f8f2cee,
        0xbe6bdba6, 0xbfbaf6ea, 0x3f462683, 0x3e99999a, 0xbfe495ba, 0x3f32767b, 0x3f164675,
        0xbfe495ba, 0x3ef959b6, 0x3f4c1014, 0xbfe495ba, 0x3e4ccccd, 0x3f5fc01d, 0xbfe495ba,
        0xbdb233a6, 0x3f4c1014, 0xbfe495ba, 0xbe982029, 0x3f164675, 0xbfe495ba, 0xbebf8039,
        0x3e99999a, 0xbfe495ba, 0xbe982029, 0x3c54c936, 0xbfe495ba, 0xbdb233a6, 0xbe49d9ec,
        0xbfe495ba, 0x3e4ccccd, 0xbe8c4d06, 0xbfe495ba, 0x3ef959b6, 0xbe49d9ec, 0xbfe495ba,
        0x3f32767b, 0x3c54c936, 0xbfe495ba, 0x3e4ccccd, 0x3e99999a, 0xbff33333,
    ],
    triangles: &[
        0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5, 0, 5, 6, 0, 6, 7, 0, 7, 8, 0, 8, 9, 0, 9, 10, 0, 10,
        11, 0, 11, 12, 0, 12, 1, 1, 13, 14, 1, 14, 2, 2, 14, 15, 2, 15, 3, 3, 15, 16, 3, 16, 4, 4,
        16, 17, 4, 17, 5, 5, 17, 18, 5, 18, 6, 6, 18, 19, 6, 19, 7, 7, 19, 20, 7, 20, 8, 8, 20, 21,
        8, 21, 9, 9, 21, 22, 9, 22, 10, 10, 22, 23, 10, 23, 11, 11, 23, 24, 11, 24, 12, 12, 24, 13,
        12, 13, 1, 13, 25, 26, 13, 26, 14, 14, 26, 27, 14, 27, 15, 15, 27, 28, 15, 28, 16, 16, 28,
        29, 16, 29, 17, 17, 29, 30, 17, 30, 18, 18, 30, 31, 18, 31, 19, 19, 31, 32, 19, 32, 20, 20,
        32, 33, 20, 33, 21, 21, 33, 34, 21, 34, 22, 22, 34, 35, 22, 35, 23, 23, 35, 36, 23, 36, 24,
        24, 36, 25, 24, 25, 13, 25, 37, 38, 25, 38, 26, 26, 38, 39, 26, 39, 27, 27, 39, 40, 27, 40,
        28, 28, 40, 41, 28, 41, 29, 29, 41, 42, 29, 42, 30, 30, 42, 43, 30, 43, 31, 31, 43, 44, 31,
        44, 32, 32, 44, 45, 32, 45, 33, 33, 45, 46, 33, 46, 34, 34, 46, 47, 34, 47, 35, 35, 47, 48,
        35, 48, 36, 36, 48, 37, 36, 37, 25, 37, 49, 50, 37, 50, 38, 38, 50, 51, 38, 51, 39, 39, 51,
        52, 39, 52, 40, 40, 52, 53, 40, 53, 41, 41, 53, 54, 41, 54, 42, 42, 54, 55, 42, 55, 43, 43,
        55, 56, 43, 56, 44, 44, 56, 57, 44, 57, 45, 45, 57, 58, 45, 58, 46, 46, 58, 59, 46, 59, 47,
        47, 59, 60, 47, 60, 48, 48, 60, 49, 48, 49, 37, 49, 61, 62, 49, 62, 50, 50, 62, 63, 50, 63,
        51, 51, 63, 64, 51, 64, 52, 52, 64, 65, 52, 65, 53, 53, 65, 66, 53, 66, 54, 54, 66, 67, 54,
        67, 55, 55, 67, 68, 55, 68, 56, 56, 68, 69, 56, 69, 57, 57, 69, 70, 57, 70, 58, 58, 70, 71,
        58, 71, 59, 59, 71, 72, 59, 72, 60, 60, 72, 61, 60, 61, 49, 61, 73, 74, 61, 74, 62, 62, 74,
        75, 62, 75, 63, 63, 75, 76, 63, 76, 64, 64, 76, 77, 64, 77, 65, 65, 77, 78, 65, 78, 66, 66,
        78, 79, 66, 79, 67, 67, 79, 80, 67, 80, 68, 68, 80, 81, 68, 81, 69, 69, 81, 82, 69, 82, 70,
        70, 82, 83, 70, 83, 71, 71, 83, 84, 71, 84, 72, 72, 84, 73, 72, 73, 61, 73, 85, 74, 74, 85,
        75, 75, 85, 76, 76, 85, 77, 77, 85, 78, 78, 85, 79, 79, 85, 80, 80, 85, 81, 81, 85, 82, 82,
        85, 83, 83, 85, 84, 84, 85, 73,
    ],
    area: 0x403b1a193e58ddfb,
    volume: 0x4029f8ed7810b1e2,
    closed: true,
    oriented: true,
    bbox: [
        [0xbff4ccccc0000000, 0xbff3333340000000, 0xbffe666660000000],
        [0x3ffb333340000000, 0x3ffcccccc0000000, 0x3ff19999a0000000],
    ],
    obb_center: [0x3fc99999f37f4594, 0x3fd33332fc273cc2, 0xbfd9999980000000],
    obb_lengths: [0x4008000000000000, 0x4007e61586f6ce5a, 0x4007e61586f6ce5a],
    obb_directions: [
        [0x0000000000000000, 0x0000000000000000, 0x3ff0000000000000],
        [0xbfb77d0a3f381de7, 0xbfefdd7209491326, 0x0000000000000000],
        [0x3fefdd7209491326, 0xbfb77d0a3f381de7, 0x0000000000000000],
    ],
    rays: &[
        Ray {
            origin: [1.0, 0.0, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0xbff94c4100000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x3fe8fee800000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [1.0, 0.0, 3.0],
            direction: [0.0, 0.0, -2.0],
            hits: &[
                [0x3ff0000000000000, 0x0000000000000000, 0x3fe8fee780000000],
                [0x3ff0000000000000, 0x0000000000000000, 0xbff94c4080000000],
            ],
        },
        Ray {
            origin: [-5.0, 0.3, 3.5],
            direction: [1.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.5, -1.0, 2.0],
            direction: [1.0, 1.0, 1.0],
            hits: &[],
        },
        Ray {
            origin: [10.0, 10.0, 10.0],
            direction: [-1.0, -0.9, -0.8],
            hits: &[],
        },
        Ray {
            origin: [0.3, 0.4, 0.2],
            direction: [0.0, 0.0, 0.0],
            hits: &[],
        },
        Ray {
            origin: [0.2, 0.3, -10.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbffe666600000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbffe666600000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbffe666600000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbffe666600000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbffe666600000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0xbffe666600000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff1999a00000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff1999a00000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff1999a00000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff1999a00000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff1999a00000000],
                [0x3fc99999a0000000, 0x3fd3333340000000, 0x3ff1999a00000000],
            ],
        },
        Ray {
            origin: [1.0, 0.0, 2.0],
            direction: [0.0, 0.0, 1.0],
            hits: &[],
        },
    ],
};

const PROBES: &[(&str, &Probe)] = &[
    ("cube", &CUBE),
    ("cube_inverted", &CUBE_INVERTED),
    ("cube_open", &CUBE_OPEN),
    ("cube_one_flipped", &CUBE_ONE_FLIPPED),
    ("fin3", &FIN3),
    ("rot_box", &ROT_BOX),
    ("tetra", &TETRA),
    ("sphere", &SPHERE),
];

#[test]
fn oriented_minimum_bounding_box() {
    for (name, p) in PROBES {
        let o = body(p).oriented_minimum_bounding_box().unwrap();
        let c = o.center_point();
        let l = o.length_direction();
        let w = o.width_direction();
        let h = o.height_direction();
        let got = (
            bits3([c.x, c.y, c.z]),
            [o.length(), o.width(), o.height()].map(f64::to_bits),
            [
                bits3([l.x, l.y, l.z]),
                bits3([w.x, w.y, w.z]),
                bits3([h.x, h.y, h.z]),
            ],
        );
        let want = (p.obb_center, p.obb_lengths, p.obb_directions);
        assert_eq!(got, want, "{name} box {o:?}");
    }
}

#[test]
fn collisions_with_ray() {
    for (name, p) in PROBES {
        let b = body(p);
        for r in p.rays {
            let o = cw_math::Point3::new(r.origin[0], r.origin[1], r.origin[2]);
            let d = cw_math::Vector3::new(r.direction[0], r.direction[1], r.direction[2]);
            let got: Vec<[u64; 3]> = b
                .calculate_collisions_with_ray(o, d)
                .iter()
                .map(|h| bits3([h.x, h.y, h.z]))
                .collect();
            assert_eq!(got, r.hits, "{name} ray {:?} {:?}", r.origin, r.direction);
        }
    }
}

#[test]
fn opacity_is_stored_at_single_precision_without_a_range_check() {
    let mut b = body(&CUBE);
    assert_eq!(b.opacity().unwrap(), 1.0);
    for (set, want) in [
        (-0.2, 0xbfc9_9999_a000_0000_u64),
        (0.3, 0x3fd3_3333_4000_0000),
        (0.5, 0x3fe0_0000_0000_0000),
        (1.25, 0x3ff4_0000_0000_0000),
    ] {
        b.set_opacity(set);
        assert_eq!(b.opacity().unwrap().to_bits(), want, "{set}");
        assert_eq!(b.visible_opacity().unwrap().to_bits(), want, "{set}");
    }
    b.set_opacity(0.0);
    let e = b.opacity().unwrap_err();
    assert_eq!(e.code(), cw_mesh::GenericErrorCode::InternalValidationError);
}

#[test]
fn display_overrides_are_two_bits() {
    use cw_mesh::DisplayOverride::{SuppressFaceGroupColors, SuppressTriangleEdges};
    let mut b = body(&CUBE);
    assert!(!b.display_override(SuppressFaceGroupColors));
    assert!(!b.display_override(SuppressTriangleEdges));
    b.set_display_override(SuppressTriangleEdges, true);
    assert!(!b.display_override(SuppressFaceGroupColors));
    assert!(b.display_override(SuppressTriangleEdges));
    assert_eq!(b.display_override_mask(), 2);
    b.set_display_override(SuppressFaceGroupColors, true);
    assert_eq!(b.display_override_mask(), 3);
    b.set_display_override(SuppressTriangleEdges, false);
    assert_eq!(b.display_override_mask(), 1);
    assert!(b.is_selectable());
    assert!(b.is_light_bulb_on());
}

/// The planes of the outline probes, in order: (origin, normal). The last normal is not a
/// unit vector; the plane is built from it as the reference API builds it.
const PLANES: [([f64; 3], [f64; 3]); 4] = [
    ([0.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
    ([0.0, 0.0, 5.0], [0.0, 0.0, 1.0]),
    ([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
    ([0.1, 0.2, 0.3], [0.3, -0.5, 0.8]),
];

#[test]
fn silhouettes_match_the_recorded_outlines() {
    let mut mismatched = Vec::new();
    for (name, recorded) in SILHOUETTES {
        let probe = PROBES
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, p)| *p)
            .expect("probe");
        let b = body(probe);
        for (k, (origin, normal)) in PLANES.iter().enumerate() {
            let plane = cw_geom::Plane::create(
                cw_math::Point3::new(origin[0], origin[1], origin[2]),
                cw_math::Vector3::new(normal[0], normal[1], normal[2]),
            )
            .expect("plane");
            let got: Vec<Vec<[u64; 3]>> = b
                .silhouette(&plane)
                .expect("silhouette")
                .iter()
                .map(|pl| pl.iter().map(|p| bits3([p.x, p.y, p.z])).collect())
                .collect();
            let want: Vec<Vec<[u64; 3]>> = recorded[k].iter().map(|pl| pl.to_vec()).collect();
            if got != want {
                mismatched.push(format!("{name} plane {k}"));
            }
        }
    }
    assert!(mismatched.is_empty(), "outlines differ: {mismatched:?}");
}

/// One probe's outlines on the four planes: closed polylines of points as `f64` bits.
type Outlines = [&'static [&'static [[u64; 3]]]; 4];

/// The recorded outlines, per probe, on the planes of [`PLANES`] in order.
const SILHOUETTES: &[(&str, Outlines)] = &[
    (
        "cube",
        [
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
            ]],
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
                [0x3fd5f15fa0000000, 0x40076db6e0000000, 0x3ffea0ea00000000],
                [0xbfe216fcc0000000, 0x4006343ec0000000, 0x4001460220000000],
                [0xbfebe2be00000000, 0x3ff4924940000000, 0x3ff57c57e0000000],
                [0xbfc1808540000000, 0x3faf58d0e0000000, 0x3fd354a2e0000000],
                [0x3fe8af8ae0000000, 0x3fcb6db740000000, 0x3fad41d640000000],
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
            ]],
        ],
    ),
    (
        "cube_inverted",
        [
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
            ]],
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
                [0x3fd5f15fa0000000, 0x40076db6e0000000, 0x3ffea0ea00000000],
                [0xbfe216fcc0000000, 0x4006343ec0000000, 0x4001460220000000],
                [0xbfebe2be00000000, 0x3ff4924940000000, 0x3ff57c57e0000000],
                [0xbfc1808540000000, 0x3faf58d0e0000000, 0x3fd354a2e0000000],
                [0x3fe8af8ae0000000, 0x3fcb6db740000000, 0x3fad41d640000000],
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
            ]],
        ],
    ),
    (
        "cube_open",
        [
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
            ]],
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
                [0x3fd5f15fa0000000, 0x40076db6e0000000, 0x3ffea0ea00000000],
                [0xbfe216fcc0000000, 0x4006343ec0000000, 0x4001460220000000],
                [0xbfebe2be00000000, 0x3ff4924940000000, 0x3ff57c57e0000000],
                [0xbfc1808540000000, 0x3faf58d0e0000000, 0x3fd354a2e0000000],
                [0x3fe8af8ae0000000, 0x3fcb6db740000000, 0x3fad41d640000000],
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
            ]],
        ],
    ),
    (
        "cube_one_flipped",
        [
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
            ]],
            &[&[
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff8000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4000000000000000],
                [0x0000000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0xbff0000000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
                [0x3fd5f15fa0000000, 0x40076db6e0000000, 0x3ffea0ea00000000],
                [0xbfe216fcc0000000, 0x4006343ec0000000, 0x4001460220000000],
                [0xbfebe2be00000000, 0x3ff4924940000000, 0x3ff57c57e0000000],
                [0xbfc1808540000000, 0x3faf58d0e0000000, 0x3fd354a2e0000000],
                [0x3fe8af8ae0000000, 0x3fcb6db740000000, 0x3fad41d640000000],
                [0x3ff13da620000000, 0x3ffb43eb20000000, 0x3febf37640000000],
            ]],
        ],
    ),
    (
        "fin3",
        [
            &[&[
                [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x0000000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x0000000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x0000000000000000],
                [0x0000000000000000, 0x0000000000000000, 0x0000000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0xbff0000000000000, 0x4014000000000000],
                [0x3ff0000000000000, 0x0000000000000000, 0x4014000000000000],
                [0x3fe0000000000000, 0x3ff0000000000000, 0x4014000000000000],
                [0x0000000000000000, 0x0000000000000000, 0x4014000000000000],
            ]],
            &[],
            &[&[
                [0x3feeb9fde0000000, 0x3fb0fac680000000, 0xbfbb2ad6c0000000],
                [0x3fe5180860000000, 0x3fe7829cc0000000, 0x3fdb2ad760000000],
                [0x3fd7c82020000000, 0x3fd61e3f40000000, 0x3fd2817520000000],
                [0x3fd0b7e6e0000000, 0x3fd97829c0000000, 0x3fd73fbd20000000],
                [0x3faaa51820000000, 0xbfb6343e80000000, 0x3fc1c36580000000],
                [0x3fd6988e20000000, 0xbfe829cbc0000000, 0xbfd913da60000000],
                [0x3feeb9fde0000000, 0x3fb0fac680000000, 0xbfbb2ad6c0000000],
            ]],
        ],
    ),
    (
        "rot_box",
        [
            &[&[
                [0xbffad38e00000000, 0x3fbd6c8200000000, 0x0000000000000000],
                [0xc0003049e0000000, 0xbfe2226000000000, 0x0000000000000000],
                [0xbfdf953b00000000, 0xbffc5cffc0000000, 0x0000000000000000],
                [0x3ffad38e00000000, 0xbfbd6c8200000000, 0x0000000000000000],
                [0x40003049e0000000, 0x3fe2226000000000, 0x0000000000000000],
                [0x3fdf953b00000000, 0x3ffc5cffc0000000, 0x0000000000000000],
                [0xbffad38e00000000, 0x3fbd6c8200000000, 0x0000000000000000],
            ]],
            &[&[
                [0xbffad38e00000000, 0x3fbd6c8000000000, 0x4014000000000000],
                [0xc0003049e0000000, 0xbfe2226000000000, 0x4014000000000000],
                [0xbfdf953b00000000, 0xbffc5cffc0000000, 0x4014000000000000],
                [0x3ffad38e00000000, 0xbfbd6c8000000000, 0x4014000000000000],
                [0x40003049e0000000, 0x3fe2226000000000, 0x4014000000000000],
                [0x3fdf953b00000000, 0x3ffc5cffc0000000, 0x4014000000000000],
                [0xbffad38e00000000, 0x3fbd6c8000000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0xbffc5cffc0000000, 0xbff5d830a0000000],
                [0x0000000000000000, 0xbff17507c0000000, 0xc0001373e0000000],
                [0x0000000000000000, 0x3fbd6c8200000000, 0xbff8eb4c40000000],
                [0x0000000000000000, 0x3ffc5cffc0000000, 0x3ff5d830a0000000],
                [0x0000000000000000, 0x3ff17507c0000000, 0x40001373e0000000],
                [0x0000000000000000, 0xbfbd6c8200000000, 0x3ff8eb4c40000000],
                [0x0000000000000000, 0xbffc5cffc0000000, 0xbff5d830a0000000],
            ]],
            &[&[
                [0x3ffc0bc360000000, 0x3ff04935e0000000, 0x3fc87df6a0000000],
                [0x3fdbfacae0000000, 0x3ffddd5920000000, 0x3ff3713b20000000],
                [0xbfc1eb0c60000000, 0x3ff91923c0000000, 0x3ff3ed2160000000],
                [0xbffa617200000000, 0xbff30fbdc0000000, 0x3fb611a840000000],
                [0xbfd55184c0000000, 0xc00051f080000000, 0xbfee00c3a0000000],
                [0x3fcf3d9860000000, 0xbffbdfaba0000000, 0xbfeef89000000000],
                [0x3ffc0bc360000000, 0x3ff04935e0000000, 0x3fc87df6a0000000],
            ]],
        ],
    ),
    (
        "tetra",
        [
            &[&[
                [0x3fe6666680000000, 0x3ffe666660000000, 0x0000000000000000],
                [0x3fb9999a00000000, 0x3fc9999a00000000, 0x0000000000000000],
                [0x4000000000000000, 0x3fb9999a00000000, 0x0000000000000000],
                [0x3fe6666680000000, 0x3ffe666660000000, 0x0000000000000000],
            ]],
            &[&[
                [0x3fe6666680000000, 0x3ffe666680000000, 0x4014000000000000],
                [0x3fb9999800000000, 0x3fc9999a00000000, 0x4014000000000000],
                [0x4000000000000000, 0x3fb9999800000000, 0x4014000000000000],
                [0x3fe6666680000000, 0x3ffe666680000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0x3fc9999a00000000, 0x3fd3333380000000],
                [0x0000000000000000, 0x3fb9999a00000000, 0xbfd9999980000000],
                [0x0000000000000000, 0x3ffe666660000000, 0x3fc9999a00000000],
                [0x0000000000000000, 0x3fe3333340000000, 0x3ffb333340000000],
                [0x0000000000000000, 0x3fc9999a00000000, 0x3fd3333380000000],
            ]],
            &[&[
                [0x3fffb4c480000000, 0x3fc0b7e6c0000000, 0xbfdcbc14e0000000],
                [0x3fedbf3760000000, 0x3ff8470d80000000, 0x3fe9fde920000000],
                [0x3fb73fbda0000000, 0x3ff1d84b40000000, 0x3fec042e20000000],
                [0x3fb99999a0000000, 0x3fc99999a0000000, 0x3fd3333340000000],
                [0x3fffb4c480000000, 0x3fc0b7e6c0000000, 0xbfdcbc14e0000000],
            ]],
        ],
    ),
    (
        "sphere",
        [
            &[&[
                [0xbff4ccccc0000000, 0x3fd3333340000000, 0x0000000000000000],
                [0xbff195a900000000, 0xbfdcccccc0000000, 0x0000000000000000],
                [0xbfe19999a0000000, 0xbfeff81ec0000000, 0x0000000000000000],
                [0x3fc9999980000000, 0xbff3333340000000, 0x0000000000000000],
                [0x3fee666660000000, 0xbfeff81ec0000000, 0x0000000000000000],
                [0x3ff7fc0f60000000, 0xbfdcccccc0000000, 0x0000000000000000],
                [0x3ffb333340000000, 0x3fd3333340000000, 0x0000000000000000],
                [0x3ff7fc0f60000000, 0x3ff0ccccc0000000, 0x0000000000000000],
                [0x3fee666660000000, 0x3ff995a900000000, 0x0000000000000000],
                [0x3fc9999980000000, 0x3ffcccccc0000000, 0x0000000000000000],
                [0xbfe19999a0000000, 0x3ff995a900000000, 0x0000000000000000],
                [0xbff195a900000000, 0x3ff0ccccc0000000, 0x0000000000000000],
                [0xbff4ccccc0000000, 0x3fd3333340000000, 0x0000000000000000],
            ]],
            &[&[
                [0xbff4ccccc0000000, 0x3fd3333300000000, 0x4014000000000000],
                [0xbff195a900000000, 0xbfdccccd00000000, 0x4014000000000000],
                [0xbfe1999980000000, 0xbfeff81f00000000, 0x4014000000000000],
                [0x3fc9999a00000000, 0xbff3333340000000, 0x4014000000000000],
                [0x3fee666680000000, 0xbfeff81f00000000, 0x4014000000000000],
                [0x3ff7fc0f80000000, 0xbfdccccd00000000, 0x4014000000000000],
                [0x3ffb333340000000, 0x3fd3333300000000, 0x4014000000000000],
                [0x3ff7fc0f80000000, 0x3ff0ccccc0000000, 0x4014000000000000],
                [0x3fee666680000000, 0x3ff995a900000000, 0x4014000000000000],
                [0x3fc9999a00000000, 0x3ffcccccc0000000, 0x4014000000000000],
                [0xbfe1999980000000, 0x3ff995a900000000, 0x4014000000000000],
                [0xbff195a900000000, 0x3ff0ccccc0000000, 0x4014000000000000],
                [0xbff4ccccc0000000, 0x3fd3333300000000, 0x4014000000000000],
            ]],
            &[&[
                [0x0000000000000000, 0xbff3333340000000, 0xbfd99999c0000000],
                [0x0000000000000000, 0xbff15f8400000000, 0xbfef2b36c0000000],
                [0x0000000000000000, 0xbfe8575400000000, 0xbff75edd40000000],
                [0x0000000000000000, 0xbfd189a0c0000000, 0xbffc92b740000000],
                [0x0000000000000000, 0x3fd3333340000000, 0xbffe666660000000],
                [0x0000000000000000, 0x3febf803a0000000, 0xbffc92b740000000],
                [0x0000000000000000, 0x3ff5c543a0000000, 0xbff75edd40000000],
                [0x0000000000000000, 0x3ffaf91da0000000, 0xbfef2b36c0000000],
                [0x0000000000000000, 0x3ffcccccc0000000, 0xbfd99999c0000000],
                [0x0000000000000000, 0x3ffaf91da0000000, 0x3fc6467500000000],
                [0x0000000000000000, 0x3ff5c543a0000000, 0x3fe52420c0000000],
                [0x0000000000000000, 0x3febf803a0000000, 0x3fef8bd4e0000000],
                [0x0000000000000000, 0x3fd3333340000000, 0x3ff19999a0000000],
                [0x0000000000000000, 0xbfd189a0c0000000, 0x3fef8bd4e0000000],
                [0x0000000000000000, 0xbfe8575400000000, 0x3fe52420c0000000],
                [0x0000000000000000, 0xbff15f8400000000, 0x3fc6467500000000],
                [0x0000000000000000, 0xbff3333340000000, 0xbfd99999c0000000],
            ]],
            &[&[
                [0x3ffac0dce0000000, 0x3fe85eec80000000, 0x3faf77b1a0000000],
                [0x3ff41ebe60000000, 0x3ff1626ba0000000, 0x3fdae18920000000],
                [0x3ff0cc93c0000000, 0x3ff3d099e0000000, 0x3fe2f81e60000000],
                [0x3fdcbdde40000000, 0x3ff454aba0000000, 0x3fead309c0000000],
                [0x3fd1eddf00000000, 0x3ff3a226c0000000, 0x3febfae380000000],
                [0xbfcc92e6a0000000, 0x3ff0a419c0000000, 0x3fee47b2a0000000],
                [0xbfe453cf80000000, 0x3fe6205c20000000, 0x3fec407440000000],
                [0xbfe7e6a620000000, 0x3fe24437e0000000, 0x3feb2dee00000000],
                [0xbff05860c0000000, 0x3f9ae489c0000000, 0x3fe3958c00000000],
                [0xbfeeb04c00000000, 0xbfdd88aaa0000000, 0x3fd22867e0000000],
                [0xbfed57ee20000000, 0xbfe81c0d00000000, 0x3fb5e1ef20000000],
                [0xbfe013b120000000, 0xbff140fbc0000000, 0xbfd17a1720000000],
                [0xbfd2deb7c0000000, 0xbff3af2a20000000, 0xbfdc88cac0000000],
                [0x3fd395b940000000, 0xbff4333bc0000000, 0xbfe61f50c0000000],
                [0x3fde65b880000000, 0xbff380b700000000, 0xbfe7472a80000000],
                [0x3fef4e8580000000, 0xbff082aa00000000, 0xbfe993f9e0000000],
                [0x3ff63ecd80000000, 0xbfe5dd7cc0000000, 0xbfe78cbb40000000],
                [0x3ff80838e0000000, 0xbfe2015840000000, 0xbfe67a3500000000],
                [0x3ffc6d46a0000000, 0xbf92889600000000, 0xbfddc3a600000000],
                [0x3ffb6d0be0000000, 0x3fde0e69e0000000, 0xbfc181eba0000000],
                [0x3ffac0dce0000000, 0x3fe85eec80000000, 0x3faf77b1a0000000],
            ]],
        ],
    ),
];
