//! OBJ import compared with the reference: every case is an OBJ file written byte for byte,
//! imported in centimetres (or the units given), and compared with what the reference
//! produced for the same bytes: the result or the failure, then per body its name, nodes
//! (single-precision bits), triangles, face group ids, node normals, the display mesh and
//! its texture coordinates (always absent: texture vertices are not imported).

#![allow(clippy::unreadable_literal)]

use std::path::PathBuf;

use cw_mesh::{GenericErrorCode, MeshBodies};

struct Body {
    name: &'static str,
    nodes: &'static [u32],
    triangles: &'static [i32],
    quads: &'static [i32],
    temp_ids: &'static [i32],
    normals: &'static [u32],
    display_nodes: &'static [u32],
    display_indices: &'static [i32],
    display_normals: &'static [u32],
    face_groups: usize,
    closed: bool,
}

enum Outcome {
    /// The import failed: code 2.
    Failed,
    Bodies(&'static [Body]),
}

struct Case {
    key: &'static str,
    file: Option<&'static str>,
    bytes: &'static [u8],
    units: i32,
    outcome: Outcome,
}

const CASES: &[Case] = &[
    Case {
        key: "tex",
        file: Some("tex.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\nvn 0 0 1\nvn 0 0 1\nvn 0 0 1\nf 1/1/1 2/2/2 3/3/3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "tex.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "texsplit",
        file: Some("texsplit.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\nvt 0.5 0.5\nvt 0.25 0.75\nf 1/1 2/2 4/3\nf 2/4 3/5 4/3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "texsplit.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 3, 1, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 3, 1, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "texbad",
        file: Some("texbad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nf 1/1 2/1 3/1\nf 2/9 4/1 3/1\nf 1/1 3/1 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "texbad.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 1, 3, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 3, 5, 0, 2, 6],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "texvt3",
        file: Some("texvt3.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.1 0.2 0.3\nvt 0.4\nvt 0.5 0.6\nf 1/1 2/2 3/3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "texvt3.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "texsplit_g",
        file: Some("texsplit_g.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 0 1\nvt 0.5 0.5\nvt 0.25 0.75\ng grp\nf 1/1 2/2 4/3\nf 2/4 3/5 4/3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "grp",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 1, 3, 2],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 1, 3, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tex_partial",
        file: Some("texpartial.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0.1 0.1\nvt 0.9 0.1\nvt 0.9 0.9\nf 1/1 2/2 3/3\nf 1 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "texpartial.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tex_quad",
        file: Some("texquad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvt 0 0\nvt 1 0\nvt 1 1\nvt 0 1\nf 1/1 2/2 3/3 4/4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "texquad.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[0, 1, 2, 3],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "unnamed",
        file: Some("Unnamed Group.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "Unnamed Group.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "upper_ext",
        file: Some("UPPER.OBJ"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "UPPER.OBJ",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "mixed",
        file: Some("mixed.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3\no second\nf 1 2 4\ng\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "mixed.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3, 1, 2, 3],
                quads: &[],
                temp_ids: &[0, 0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x3ee4f92e, 0xa464f92e, 0x3f64f92e, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3f3504f3, 0xa4b504f3, 0x3f3504f3],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2, 4, 5, 3, 6, 7, 8],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "o_only",
        file: Some("oonly.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\no first\nf 1 2 3\no second\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "oonly.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "g_two",
        file: Some("gtwo.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nv 1 1 1\nf 1 2 3\ng alpha\nf 1 2 4\ng beta gamma\nf 2 3 4\nf 3 4 5\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "alpha",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "gamma",
                nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000],
                triangles: &[0, 1, 2, 1, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x00000000, 0x3f3504f3, 0x3f3504f3, 0x00000000, 0x3f3504f3, 0x3f3504f3, 0xbf13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x3f800000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0xbf13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0xbf13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0xbf13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "g_reuse",
        file: Some("greuse.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng a\nf 1 2 3\ng b\nf 1 2 4\ng a\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "a",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 1, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "b",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "g_empty",
        file: Some("gempty.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng empty\ng full\nf 1 2 3\ng empty2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "full",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "g_multi_ws",
        file: Some("gws.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng a  b\nf 1 2 3\ng a b\nf 1 2 4\ng b\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "b",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "b (1)",
                nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "g_formfeed",
        file: Some("gff.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng \x0c\nf 1 2 3\ng \x0c\nf 1 2 4\ng x\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "Group: 0",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "Group: 0 (1)",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "x",
                nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "o_and_g",
        file: Some("oandg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\no obj1\ng grp1\nf 1 2 3\no obj2\ng grp2\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "grp1",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "grp2",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "g_only_groups_order",
        file: Some("gorder.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng zeta\nf 1 2 3\ng alpha\nf 1 2 4\ng Mid\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "zeta",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "alpha",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "Mid",
                nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "quad_ngon",
        file: Some("quad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0.5 1.5 0\nf 1 2 3 4\nf 4 3 5 1 2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "quad.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f000000, 0x3fc00000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 4, 0, 3, 0, 1],
                quads: &[0, 1, 2, 3],
                temp_ids: &[0, 0, 0, 0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f000000, 0x3fc00000, 0x00000000, 0x3f000000, 0x3fc00000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 5, 0, 3, 0, 1],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "ngon_concave",
        file: Some("concave.obj"),
        bytes: b"v 0 0 0\nv 4 0 0\nv 4 4 0\nv 2 1 0\nv 0 4 0\nv -1 2 0\nf 1 2 3 4 5 6\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "concave.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x40800000, 0x00000000, 0x00000000, 0x40800000, 0x40800000, 0x00000000, 0x40000000, 0x3f800000, 0x00000000, 0x00000000, 0x40800000, 0x00000000, 0xbf800000, 0x40000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3, 0, 3, 4, 0, 4, 5],
                quads: &[],
                temp_ids: &[0, 0, 0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x40800000, 0x00000000, 0x00000000, 0x40800000, 0x40800000, 0x00000000, 0x40000000, 0x3f800000, 0x00000000, 0x00000000, 0x40800000, 0x00000000, 0xbf800000, 0x40000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x40800000, 0x40800000, 0x00000000, 0x40000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 6, 7, 3, 0, 8, 4, 0, 4, 5],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "quad_nonplanar",
        file: Some("nonplanar.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 1\nv 0 1 0\nf 1 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "nonplanar.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[0, 1, 2, 3],
                temp_ids: &[0, 0],
                normals: &[0xbed105ec, 0xbed105ec, 0x3f5105ec, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0xbed105ec, 0xbed105ec, 0x3f5105ec, 0xbf3504f3, 0x00000000, 0x3f3504f3],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x3f800000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0xbf3504f3, 0x00000000, 0x3f3504f3, 0xbf3504f3, 0x00000000, 0x3f3504f3, 0xbf3504f3, 0x00000000, 0x3f3504f3],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "quad_g",
        file: Some("quadg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nv 0.5 1.5 0\ng q\nf 1 2 3 4\nf 4 3 5 1 2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "q",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f000000, 0x3fc00000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 4, 0, 3, 0, 1],
                quads: &[0, 1, 2, 3],
                temp_ids: &[0, 0, 0, 0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f000000, 0x3fc00000, 0x00000000, 0x3f000000, 0x3fc00000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3, 3, 2, 4, 3, 5, 0, 3, 0, 1],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "two_corners",
        file: Some("twocorner.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "twocorner.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "dup_corner",
        file: Some("dup.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 1 2 3\nf 1 3 4 1\nf 2 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "dup.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "dup_corner_g",
        file: Some("dupg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\ng d\nf 1 1 2 3\nf 1 3 4 1\nf 2 2 3\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "unused_nodes",
        file: Some("unused.obj"),
        bytes: b"v 9 9 9\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 8 8 8\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "unused.obj",
                nodes: &[0x41100000, 0x41100000, 0x41100000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x41000000, 0x41000000, 0x41000000],
                triangles: &[1, 2, 3],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x41100000, 0x41100000, 0x41100000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x41000000, 0x41000000, 0x41000000],
                display_indices: &[1, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "unused_nodes_g",
        file: Some("unusedg.obj"),
        bytes: b"v 9 9 9\nv 0 0 0\nv 1 0 0\nv 0 1 0\nv 8 8 8\ng u\nf 4 3 2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "u",
                nodes: &[0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                display_nodes: &[0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "node_order",
        file: Some("nodeorder.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 4 3 2\nf 4 2 1\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "nodeorder.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[3, 2, 1, 3, 1, 0],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[3, 2, 1, 3, 1, 0],
                display_normals: &[0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "node_order_g",
        file: Some("nodeorderg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\ng n\nf 4 3 2\nf 4 2 1\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "n",
                nodes: &[0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                display_nodes: &[0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "shared_two_groups",
        file: Some("shared.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\ng a\nf 1 2 3\ng b\nf 1 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "a",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
            Body {
                name: "b",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "neg",
        file: Some("neg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf -3 -2 -1\nv 0 0 1\nf -3 -2 -1\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "neg.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 1, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "neg_g",
        file: Some("negg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\ng n\nf -3 -2 -1\nv 0 0 1\nf -3 -2 -1\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "n",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 1, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3ed105ec, 0x3ed105ec, 0x3f5105ec, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "forward_ref",
        file: Some("forward.obj"),
        bytes: b"f 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "forward.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "forward_ref_g",
        file: Some("forwardg.obj"),
        bytes: b"g f\nf 1 2 3\nv 0 0 0\nv 1 0 0\nv 0 1 0\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "f",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "zero_idx",
        file: Some("zero.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 0 1 2\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "zero_idx_g",
        file: Some("zerog.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng z\nf 0 1 2\nf 1 2 4\ng ok\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "ok",
                nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "oor",
        file: Some("oor.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 9\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "oor_g",
        file: Some("oorg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng bad\nf 1 2 9\nf 1 2 4\ng good\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "good",
                nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                display_nodes: &[0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a, 0x3f13cd3a],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "neg_oor",
        file: Some("negoor.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf -9 1 2\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "neg_oor_g",
        file: Some("negoorg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\ng bad\nf -9 1 2\nf 1 2 4\ng good\nf 2 3 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "plus_idx",
        file: Some("plus.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf +1 +2 +3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "plus.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "float_idx",
        file: Some("floatidx.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1.7 2.2 3.9\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "floatidx.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_forms",
        file: Some("vnforms.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nvn 1 0 0\nf 1//1 2//1 3//1\nf 1//2 3//2 4//2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnforms.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_oor",
        file: Some("vnoor.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nf 1//1 2//1 3//1\nf 1//5 3//5 4//5\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnoor.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_oor_g",
        file: Some("vnoorg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\ng v\nf 1//1 2//1 3//1\nf 1//5 3//5 4//5\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "v",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_neg_oor",
        file: Some("vnnegoor.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nvn 0 0 1\nf 1//-7 2//-7 3//-7\nf 1 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnnegoor.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 2, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_wrong",
        file: Some("vnwrong.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 1 0 0\nvn 0 1 0\nvn 0 0 -1\nf 1//1 2//2 3//3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnwrong.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_wrong_g",
        file: Some("vnwrongg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvn 1 0 0\nvn 0 1 0\nvn 0 0 -1\ng w\nf 1//1 2//2 3//3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "w",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vtvn_full",
        file: Some("vtvn.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.25 0.5\nvn 0 0 1\nf 1/1/1 2/1/1 3/1/1\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vtvn.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tok_hash",
        file: Some("tokhash.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 3 # comment\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "tok_alpha",
        file: Some("tokalpha.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 x\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "tok_slash_end",
        file: Some("tokslash.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1/ 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "tok_dslash_bad",
        file: Some("tokdslash.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nvn 0 0 1\nf 1//x 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "tokdslash.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tok_vt_bad",
        file: Some("tokvtbad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nvt 0 0\nf 1/x/1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "tokvtbad.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tok_four_part",
        file: Some("tok4.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nvt 0 0\nvn 0 0 1\nf 1/1/1/1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "tok4.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tok_vt_trail",
        file: Some("tokvttrail.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nvt 0 0\nf 1/1/ 2/1/ 3/1/\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "tokvttrail.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tok_comma",
        file: Some("tokcomma.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1,2,3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "tokcomma.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 3],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                display_indices: &[0, 1, 3],
                display_normals: &[0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "tok_huge",
        file: Some("tokhuge.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 2 99999999999\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "ignored_stmts",
        file: Some("ignored.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nl 1 2\np 3\ns 1\nvp 0.5\ncstype bezier\nV 5 5 5\nF 1 2 3\nusemtl red\nmtllib none.mtl\nf 1 2 3\ns off\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "ignored.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "whitespace",
        file: Some("ws.obj"),
        bytes: b"  v\t0\t0\t0  \r\nv  1   0 0\r\n\tv 0 1 0\r\n\r\n# comment\r\n$ dollar\r\n \r\nf  1\t2   3 \r\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "ws.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "ws_runs",
        file: Some("wsruns.obj"),
        bytes: b"v 0     0 0\nv 1 0      0\nv 0       1 0\nf 1     2       3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "wsruns.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "continuation",
        file: Some("cont.obj"),
        bytes: b"v 0 0 0\nv 1 \\\n0 0\nv 0 1 0\nf 1 2 \\\n3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "cont.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "continuation_blank",
        file: Some("contblank.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 \\\n\n\n3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "contblank.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "cr_only",
        file: Some("cronly.obj"),
        bytes: b"v 0 0 0\rv 1 0 0\rv 0 1 0\rf 1 2 3\r",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "no_trailing_nl",
        file: Some("nonl.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "nonl.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "bom",
        file: Some("bom.obj"),
        bytes: b"\xef\xbb\xbfv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "bom_g",
        file: Some("bomg.obj"),
        bytes: b"\xef\xbb\xbfg first\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "bomg.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "utf8_name",
        file: Some("utf8name.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\ng caf\xc3\xa9 \xe2\x98\x83\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "☃",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "mtl",
        file: Some("mtl.obj"),
        bytes: b"mtllib mtl.mtl\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nusemtl red\nf 1 2 3\nusemtl blue\nf 1 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "mtl.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "mtl_g",
        file: Some("mtlg.obj"),
        bytes: b"mtllib mtl.mtl\nv 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\ng m\nusemtl red\nf 1 2 3\nusemtl blue\nf 1 3 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "m",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 2, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_bad_y",
        file: Some("vbady.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 x 3\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vbady.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_missing_z",
        file: Some("vnoz.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 2\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnoz.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x40000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x40000000, 0x00000000],
                display_indices: &[0, 1, 2, 0, 1, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_bad_x",
        file: Some("vbadx.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv x 1 1\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vbadx.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_only_kw",
        file: Some("vkw.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv\nv 0 0 1\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vkw.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_extra",
        file: Some("vextra.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1 2 3 0.5 0.25 0.125 9\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vextra.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x40000000, 0x40400000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0xbf3504f3, 0x3f3504f3, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf550140, 0x3f0e00d5],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x40000000, 0x40400000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf550140, 0x3f0e00d5, 0x00000000, 0xbf550140, 0x3f0e00d5, 0x00000000, 0xbf550140, 0x3f0e00d5],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_comma",
        file: Some("vcomma.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1,5 2 3\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vcomma.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_glued",
        file: Some("vglued.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1.5-2.5+3e1\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vglued.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3fc00000, 0xc0200000, 0x41f00000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbf7fae3c, 0xbd4c8b63, 0x00000000, 0xbf7fae3c, 0xbd4c8b63, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf7f1d9f, 0xbdaa13c0],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x3fc00000, 0xc0200000, 0x41f00000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbf7f1d9f, 0xbdaa13c0, 0x00000000, 0xbf7f1d9f, 0xbdaa13c0, 0x00000000, 0xbf7f1d9f, 0xbdaa13c0],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_tiny",
        file: Some("vtiny.obj"),
        bytes: b"v 1e-14 0 0\nv 1 1e-13 0\nv 0 1 2e-13\nv -1e-13 -1 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vtiny.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x2a612e13, 0x00000000, 0xbf800000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0xaa612e13, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x2a612e13, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0xaa612e13, 0x3f800000, 0x00000000, 0xaa612e13, 0x3f800000, 0x00000000, 0xaa612e13, 0x3f800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000, 0x00000000, 0x00000000, 0xbf800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_precision",
        file: Some("vprec.obj"),
        bytes: b"v 0.1 0.2 0.3\nv 1.23456789012345 0 0\nv 0 3.3333333333 0.50000006\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vprec.obj",
                nodes: &[0x3dcccccd, 0x3e4ccccd, 0x3e99999a, 0x3f9e0652, 0x00000000, 0x00000000, 0x00000000, 0x40555555, 0x3f000001],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x3e7c4816, 0xbd5cca2a, 0x3f77b99d, 0x3e7c4816, 0xbd5cca2a, 0x3f77b99d, 0x3e7c4816, 0xbd5cca2a, 0x3f77b99d],
                display_nodes: &[0x3dcccccd, 0x3e4ccccd, 0x3e99999a, 0x3f9e0652, 0x00000000, 0x00000000, 0x00000000, 0x40555555, 0x3f000001],
                display_indices: &[0, 1, 2],
                display_normals: &[0x3e7c4816, 0xbd5cca2a, 0x3f77b99d, 0x3e7c4816, 0xbd5cca2a, 0x3f77b99d, 0x3e7c4816, 0xbd5cca2a, 0x3f77b99d],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_hex",
        file: Some("vhex.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0x1p1 0x10 1\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vhex.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x40000000, 0x41800000, 0x3f800000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0xbd708681, 0x3f7f8ee9, 0x00000000, 0xbd708681, 0x3f7f8ee9, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbd7f8060, 0x3f7f8060],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x40000000, 0x41800000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0xbd7f8060, 0x3f7f8060, 0x00000000, 0xbd7f8060, 0x3f7f8060, 0x00000000, 0xbd7f8060, 0x3f7f8060],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vt_bad",
        file: Some("vtbad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvt x\nvt 0.5 0.5\nf 1/1 2/2 3/2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vtbad.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "vn_bad",
        file: Some("vnbad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nvn x\nvn 0 0 1\nf 1//1 2//2 3//2\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnbad.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_cm",
        file: Some("ucm.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "ucm.obj",
                nodes: &[0x3f000001, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x40400000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbf72dce9, 0x3ea1e89b, 0x00000000, 0xbf72dce9, 0x3ea1e89b, 0x00000000, 0xbf72dce9, 0x3ea1e89b],
                display_nodes: &[0x3f000001, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x40400000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbf72dce9, 0x3ea1e89b, 0x00000000, 0xbf72dce9, 0x3ea1e89b, 0x00000000, 0xbf72dce9, 0x3ea1e89b],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_mm",
        file: Some("umm.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: 1,
        outcome: Outcome::Bodies(&[
            Body {
                name: "umm.obj",
                nodes: &[0x3d4ccccf, 0x00000000, 0x00000000, 0x3dcccccd, 0x00000000, 0x00000000, 0x00000000, 0x3dcccccd, 0x3e99999a],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2],
                display_nodes: &[0x3d4ccccf, 0x00000000, 0x00000000, 0x3dcccccd, 0x00000000, 0x00000000, 0x00000000, 0x3dcccccd, 0x3e99999a],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_m",
        file: Some("um.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: 2,
        outcome: Outcome::Bodies(&[
            Body {
                name: "um.obj",
                nodes: &[0x42480002, 0x00000000, 0x00000000, 0x42c80000, 0x00000000, 0x00000000, 0x00000000, 0x42c80000, 0x43960000],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbc1b6ea9, 0x3b4f3e37, 0x00000000, 0xbc1b6ea9, 0x3b4f3e37, 0x00000000, 0xbc1b6ea9, 0x3b4f3e37],
                display_nodes: &[0x42480002, 0x00000000, 0x00000000, 0x42c80000, 0x00000000, 0x00000000, 0x00000000, 0x42c80000, 0x43960000],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbc1b6ea9, 0x3b4f3e37, 0x00000000, 0xbc1b6ea9, 0x3b4f3e37, 0x00000000, 0xbc1b6ea9, 0x3b4f3e37],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_in",
        file: Some("uin.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: 3,
        outcome: Outcome::Bodies(&[
            Body {
                name: "uin.obj",
                nodes: &[0x3fa28f5e, 0x00000000, 0x00000000, 0x40228f5c, 0x00000000, 0x00000000, 0x00000000, 0x40228f5c, 0x40f3d70a],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbebf3b0c, 0x3dfef965, 0x00000000, 0xbebf3b0c, 0x3dfef965, 0x00000000, 0xbebf3b0c, 0x3dfef965],
                display_nodes: &[0x3fa28f5e, 0x00000000, 0x00000000, 0x40228f5c, 0x00000000, 0x00000000, 0x00000000, 0x40228f5c, 0x40f3d70a],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbebf3b0c, 0x3dfef965, 0x00000000, 0xbebf3b0c, 0x3dfef965, 0x00000000, 0xbebf3b0c, 0x3dfef965],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_ft",
        file: Some("uft.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: 4,
        outcome: Outcome::Bodies(&[
            Body {
                name: "uft.obj",
                nodes: &[0x4173d70c, 0x00000000, 0x00000000, 0x41f3d70a, 0x00000000, 0x00000000, 0x00000000, 0x41f3d70a, 0x42b6e148],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xbcfef965, 0x3c29fb98, 0x00000000, 0xbcfef965, 0x3c29fb98, 0x00000000, 0xbcfef965, 0x3c29fb98],
                display_nodes: &[0x4173d70c, 0x00000000, 0x00000000, 0x41f3d70a, 0x00000000, 0x00000000, 0x00000000, 0x41f3d70a, 0x42b6e148],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xbcfef965, 0x3c29fb98, 0x00000000, 0xbcfef965, 0x3c29fb98, 0x00000000, 0xbcfef965, 0x3c29fb98],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_99",
        file: Some("u99.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: 99,
        outcome: Outcome::Bodies(&[
            Body {
                name: "u99.obj",
                nodes: &[0x3d4ccccf, 0x00000000, 0x00000000, 0x3dcccccd, 0x00000000, 0x00000000, 0x00000000, 0x3dcccccd, 0x3e99999a],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2],
                display_nodes: &[0x3d4ccccf, 0x00000000, 0x00000000, 0x3dcccccd, 0x00000000, 0x00000000, 0x00000000, 0x3dcccccd, 0x3e99999a],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "units_neg",
        file: Some("uneg.obj"),
        bytes: b"v 0.50000006 0 0\nv 1 0 0\nv 0 1 3\nf 1 2 3\n",
        units: -1,
        outcome: Outcome::Bodies(&[
            Body {
                name: "uneg.obj",
                nodes: &[0x3d4ccccf, 0x00000000, 0x00000000, 0x3dcccccd, 0x00000000, 0x00000000, 0x00000000, 0x3dcccccd, 0x3e99999a],
                triangles: &[0, 1, 2],
                quads: &[],
                temp_ids: &[0],
                normals: &[0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2],
                display_nodes: &[0x3d4ccccf, 0x00000000, 0x00000000, 0x3dcccccd, 0x00000000, 0x00000000, 0x00000000, 0x3dcccccd, 0x3e99999a],
                display_indices: &[0, 1, 2],
                display_normals: &[0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2, 0x00000000, 0xc117ca11, 0x404a62c2],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "missing",
        file: None,
        bytes: b"",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "empty",
        file: Some("empty.obj"),
        bytes: b"",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "comment_only",
        file: Some("commentonly.obj"),
        bytes: b"# nothing\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "no_faces",
        file: Some("nofaces.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "lines_only",
        file: Some("linesonly.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nl 1 2 3\np 1\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "all_faces_bad_single",
        file: Some("allbad.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 9\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "all_faces_bad_g",
        file: Some("allbadg.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\ng a\nf 1 2 9\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "only_degenerate",
        file: Some("onlydegen.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 1 2\n",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "binary_junk",
        file: Some("junk.obj"),
        bytes: b"\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe\x00\x01\x02\xff\xfe",
        units: 0,
        outcome: Outcome::Failed,
    },
    Case {
        key: "v_tiny_denorm",
        file: Some("vdenorm.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1e-310 0 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vdenorm.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_underflow",
        file: Some("vunder.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1e-400 0 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vunder.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_overflow",
        file: Some("vover.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1e400 0 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vover.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_float_overflow",
        file: Some("vfover.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv 1e39 0 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vfover.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x7fc00000, 0x7fc00000, 0x7fc00000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x7fc00000, 0x7fc00000, 0x7fc00000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_inf",
        file: Some("vinf.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv inf 0 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vinf.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x7fc00000, 0x7fc00000, 0x7fc00000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x7fc00000, 0x7fc00000, 0x7fc00000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
    Case {
        key: "v_nan",
        file: Some("vnan.obj"),
        bytes: b"v 0 0 0\nv 1 0 0\nv 0 1 0\nv nan 0 0\nf 1 2 3\nf 1 2 4\n",
        units: 0,
        outcome: Outcome::Bodies(&[
            Body {
                name: "vnan.obj",
                nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x7fc00000, 0x7fc00000, 0x7fc00000],
                triangles: &[0, 1, 2, 0, 1, 3],
                quads: &[],
                temp_ids: &[0, 0],
                normals: &[0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000],
                display_nodes: &[0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x7fc00000, 0x7fc00000, 0x7fc00000, 0x00000000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000],
                display_indices: &[0, 1, 2, 4, 5, 3],
                display_normals: &[0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x3f800000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000, 0x00000000],
                face_groups: 1,
                closed: false,
            },
        ]),
    },
];

fn floats(v: &[[f32; 3]]) -> Vec<u32> {
    v.iter().flatten().map(|c| c.to_bits()).collect()
}

/// A scratch directory of the test `name` alone: the tests run in parallel and each
/// removes its directory when done.
fn scratch_dir(name: &str) -> PathBuf {
    let dir = std::env::temp_dir().join(format!(
        "cw-mesh-obj-reference-{}-{name}",
        std::process::id()
    ));
    std::fs::create_dir_all(&dir).unwrap();
    dir
}

#[test]
fn obj_import_matches_the_reference() {
    let dir = scratch_dir("import");
    let mut failures = Vec::new();
    for case in CASES {
        let path = match case.file {
            Some(file) => {
                let path = dir.join(file);
                std::fs::write(&path, case.bytes).unwrap();
                path
            }
            None => dir.join("does-not-exist.obj"),
        };
        let mut bodies = MeshBodies::new();
        let result = bodies.add(Some(path.to_str().unwrap()), case.units, None);
        let key = case.key;
        match (&case.outcome, result) {
            (Outcome::Failed, Err(e)) => {
                if e.code() != GenericErrorCode::InternalValidationError {
                    failures.push(format!("{key}: failure code {:?}", e.code()));
                }
            }
            (Outcome::Failed, Ok(got)) => {
                failures.push(format!(
                    "{key}: expected a failure, got {} bodies",
                    got.len()
                ));
            }
            (Outcome::Bodies(_), Err(e)) => {
                failures.push(format!("{key}: expected bodies, got {}", e.message()));
            }
            (Outcome::Bodies(want), Ok(got)) => {
                if want.len() != got.len() {
                    failures.push(format!(
                        "{key}: {} bodies, expected {}",
                        got.len(),
                        want.len()
                    ));
                    continue;
                }
                for (i, (w, g)) in want.iter().zip(&got).enumerate() {
                    let mesh = g.mesh();
                    let mut check = |what: &str, ok: bool| {
                        if !ok {
                            failures.push(format!("{key} body {i}: {what}"));
                        }
                    };
                    check("name", g.name() == w.name);
                    check("nodes", floats(mesh.node_coordinates_as_float()) == w.nodes);
                    check("triangles", mesh.triangle_node_indices() == w.triangles);
                    check("quads", mesh.quad_node_indices() == w.quads);
                    check("no polygons", mesh.polygon_count() == 0);
                    check(
                        "face group ids",
                        mesh.triangle_face_group_temp_ids() == w.temp_ids,
                    );
                    check(
                        "normals",
                        floats(&mesh.normal_vectors_as_float()) == w.normals,
                    );
                    check("closed", g.is_closed() == w.closed);
                    let display = g.display_meshes().best_mesh();
                    match display {
                        Ok(d) => {
                            check(
                                "display nodes",
                                floats(d.node_coordinates_as_float()) == w.display_nodes,
                            );
                            check("display indices", d.node_indices() == w.display_indices);
                            check(
                                "display normals",
                                floats(d.normal_vectors_as_float()) == w.display_normals,
                            );
                            check(
                                "no texture coordinates",
                                d.texture_coordinates_as_float().is_empty(),
                            );
                        }
                        Err(_) => check("display mesh", false),
                    }
                    check("face group count", face_group_count(g) == w.face_groups);
                }
            }
        }
    }
    std::fs::remove_dir_all(&dir).ok();
    assert!(
        failures.is_empty(),
        "{} mismatches:\n{}",
        failures.len(),
        failures.join("\n")
    );
}

/// The body's face groups: one per distinct face group id of its triangles.
fn face_group_count(body: &cw_mesh::MeshBody) -> usize {
    let mut ids = body.mesh().triangle_face_group_temp_ids().to_vec();
    ids.sort_unstable();
    ids.dedup();
    ids.len()
}

/// What the reference recorded for one more OBJ file: `None` when the import failed,
/// else per body its triangle indices, quad indices, and node/triangle/quad counts.
/// One body: triangle indices, quad indices, node count, triangle count, quad count.
type CountedBody = (&'static [i32], &'static [i32], usize, usize, usize);

struct Counted {
    key: &'static str,
    want: Option<&'static [CountedBody]>,
}

const SQUARE: &str = "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\n";

/// Grouped faces with repeated corners, and the counts of mixed triangle/quad/n-gon
/// meshes (reference run of 2026-12-25).
#[test]
fn obj_repeated_corners_and_counts_match_the_reference() {
    let cases: Vec<(String, Counted)> = vec![
        (
            format!("{SQUARE}g d\nf 1 2 3\nf 2 2 3\n"),
            Counted {
                key: "gdt",
                want: Some(&[(&[0, 1, 2], &[], 3, 1, 0)]),
            },
        ),
        (
            format!("{SQUARE}g d\nf 1 1 2 3\n"),
            Counted {
                key: "gdq",
                want: None,
            },
        ),
        (
            format!("{SQUARE}g d\nf 1 3 4 1\n"),
            Counted {
                key: "gdw",
                want: None,
            },
        ),
        (
            format!("{SQUARE}v 0.5 1.5 0\ng d\nf 4 3 5 3 1\n"),
            Counted {
                key: "gdp",
                want: Some(&[(&[0, 1, 2, 0, 2, 1, 0, 1, 3], &[], 4, 3, 0)]),
            },
        ),
        (
            format!("{SQUARE}v 0.5 1.5 0\nf 4 3 5 3 1\n"),
            Counted {
                key: "dp",
                want: Some(&[(&[3, 2, 4, 3, 4, 2, 3, 2, 0], &[], 5, 3, 0)]),
            },
        ),
        (
            format!("{SQUARE}f 1 2 3 4\n"),
            Counted {
                key: "qc",
                want: Some(&[(&[], &[], 4, 2, 1)]),
            },
        ),
        (
            format!("{SQUARE}v 0.5 1.5 0\nf 1 2 3 4\nf 4 3 5 1 2\n"),
            Counted {
                key: "qn",
                want: Some(&[(&[], &[], 5, 5, 1)]),
            },
        ),
        (
            format!("{SQUARE}f 1 2 3\nf 1 2 3 4\n"),
            Counted {
                key: "tq",
                want: Some(&[(&[], &[], 4, 3, 0)]),
            },
        ),
    ];
    let dir = scratch_dir("corners");
    let mut failures = Vec::new();
    for (text, case) in &cases {
        let path = dir.join(format!("{}.obj", case.key));
        std::fs::write(&path, text).unwrap();
        let result = MeshBodies::new().add(Some(path.to_str().unwrap()), 0, None);
        let key = case.key;
        match (case.want, result) {
            (None, Err(e)) if e.code() == GenericErrorCode::InternalValidationError => {}
            (None, other) => failures.push(format!(
                "{key}: expected failure code 2, got {:?}",
                other.map(|b| b.len())
            )),
            (Some(_), Err(e)) => failures.push(format!("{key}: failed: {}", e.message())),
            (Some(want), Ok(got)) => {
                if want.len() != got.len() {
                    failures.push(format!("{key}: {} bodies", got.len()));
                    continue;
                }
                for ((tris, quads, nodes, tri_count, quad_count), g) in want.iter().zip(&got) {
                    let m = g.mesh();
                    if !tris.is_empty() && m.triangle_node_indices() != *tris {
                        failures.push(format!("{key}: triangles {:?}", m.triangle_node_indices()));
                    }
                    if !quads.is_empty() && m.quad_node_indices() != *quads {
                        failures.push(format!("{key}: quads {:?}", m.quad_node_indices()));
                    }
                    let counts = (
                        m.node_count(),
                        m.triangle_count(),
                        m.quad_count(),
                        m.polygon_count(),
                    );
                    if counts != (*nodes, *tri_count, *quad_count, 0) {
                        failures.push(format!(
                            "{key}: counts (nodes, tris, quads, polys) {counts:?}"
                        ));
                    }
                }
            }
        }
    }
    std::fs::remove_dir_all(&dir).ok();
    assert!(
        failures.is_empty(),
        "{} mismatches:\n{}",
        failures.len(),
        failures.join("\n")
    );
}
