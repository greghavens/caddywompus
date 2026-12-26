//! Support geometry from the downward-facing regions of a print mesh.
use super::support::{Bar, BarSupportSettings, Mesh, generate_bar_supports, overhang_faces};
use cw_math::Point3;
use std::collections::{BTreeMap, BTreeSet};

/// Geometry generated from overhangs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Distributed frusta.
    Bars,
    /// Frusta along exterior edges.
    EdgeBars,
    /// A closed volume extending down to the next lower surface.
    Volume,
    /// Vertical sheets along the boundary, without caps.
    Contour,
}
impl Kind {
    pub(crate) fn strategy(name: &str) -> Option<Self> {
        Some(match name {
            "bar_support" | "solid_bar_support" => Self::Bars,
            "edge_bar_support" => Self::EdgeBars,
            "volume_support" | "solid_volume_support" => Self::Volume,
            "edge_polyline_support" | "cluster_contour_polyline_support" => Self::Contour,
            _ => return None,
        })
    }
}

fn wall(mesh: &mut Mesh, a: usize, b: usize, c: usize, d: usize) {
    if a != b && b != c && c != a {
        mesh.faces.push([a, b, c]);
    }
    if a != c && c != d && d != a {
        mesh.faces.push([a, c, d]);
    }
}
fn frustum(out: &mut Mesh, bar: Bar) {
    let start = out.nodes.len();
    const N: usize = 32;
    for (p, width) in [(bar.bottom, bar.bottom_width), (bar.top, bar.top_width)] {
        for i in 0..N {
            let (y, x) = (std::f64::consts::TAU * i as f64 / N as f64).sin_cos();
            out.nodes.push(Point3::new(
                p.x + x * width * 0.5,
                p.y + y * width * 0.5,
                p.z,
            ));
        }
    }
    for i in 0..N {
        let a = start + i;
        let b = start + (i + 1) % N;
        wall(out, a, b, b + N, a + N);
        if i > 0 && i < N - 1 {
            out.faces.push([start, b, a]);
            out.faces.push([start + N, a + N, b + N]);
        }
    }
}

fn foot(mesh: &Mesh, p: Point3, s: &BarSupportSettings) -> Point3 {
    let bottom = mesh
        .hit_below(p.x, p.y, p.z, usize::MAX)
        .unwrap_or(s.platform_z)
        .max(s.platform_z);
    Point3::new(p.x, p.y, bottom)
}

/// Generate closed solids or open sheets in centimetres. Shared facets use one set of
/// boundary edges even when the input has separate indices on adjoining faces.
pub fn generate(mesh: &Mesh, kind: Kind, s: &BarSupportSettings) -> Option<Mesh> {
    if mesh.faces.iter().flatten().any(|&i| i >= mesh.nodes.len())
        || ![
            s.anchor_distance,
            s.platform_width,
            s.part_width,
            s.min_height,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
        || !s.platform_z.is_finite()
        || !(0.0..=std::f64::consts::FRAC_PI_2).contains(&s.critical_angle)
        || mesh.nodes.iter().any(|p| {
            p.as_array()
                .iter()
                .any(|x| !x.is_finite() || x.abs() / s.anchor_distance > 1e12)
        })
    {
        return None;
    }
    let mut out = Mesh::default();
    if kind == Kind::Bars {
        for bar in generate_bar_supports(mesh, s) {
            frustum(&mut out, bar)
        }
        return Some(out);
    }
    let mut vertices = BTreeMap::new();
    let mut top = Vec::new();
    let mut boundary = BTreeSet::new();
    for f in overhang_faces(mesh, s.critical_angle) {
        let mut tri = mesh.tri(f);
        if tri.iter().all(|p| p.z < s.platform_z + s.min_height) {
            continue;
        }
        tri.swap(1, 2);
        let ids = tri.map(|p| {
            let key = p.as_array().map(|x| (x * 1e8).round() as i64);
            *vertices.entry(key).or_insert_with(|| {
                top.push(p);
                top.len() - 1
            })
        });
        if ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0] {
            continue;
        }
        for i in 0..3 {
            let (a, b) = (ids[i], ids[(i + 1) % 3]);
            if !boundary.remove(&(b, a)) {
                boundary.insert((a, b));
            }
        }
        if kind == Kind::Volume {
            out.faces.push(ids);
        }
    }
    if kind == Kind::EdgeBars {
        for (a, b) in boundary {
            let a = top[a];
            let b = top[b];
            let n = ((b.x - a.x).hypot(b.y - a.y) / s.anchor_distance).ceil() as usize;
            if n > 1_000_000 {
                return None;
            }
            for i in 0..n {
                let t = i as f64 / n as f64;
                let p = Point3::new(
                    a.x + (b.x - a.x) * t,
                    a.y + (b.y - a.y) * t,
                    a.z + (b.z - a.z) * t,
                );
                let bottom = foot(mesh, p, s);
                if p.z - bottom.z >= s.min_height {
                    let on_platform = bottom.z == s.platform_z;
                    frustum(
                        &mut out,
                        Bar {
                            top: p,
                            bottom,
                            top_width: s.part_width,
                            bottom_width: if on_platform {
                                s.platform_width
                            } else {
                                s.part_width
                            },
                            on_platform,
                        },
                    );
                }
            }
        }
        return Some(out);
    }
    out.nodes = top;
    let n = out.nodes.len();
    for i in 0..n {
        let p = out.nodes[i];
        out.nodes.push(foot(mesh, p, s));
    }
    for i in 0..out.faces.len() {
        let [a, b, c] = out.faces[i];
        out.faces.push([a + n, c + n, b + n]);
    }
    for (a, b) in boundary {
        wall(&mut out, a + n, b + n, b, a)
    }
    Some(out)
}
