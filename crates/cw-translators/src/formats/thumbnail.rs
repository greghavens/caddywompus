//! Design thumbnails: the square images stored with a design (`Previews/small.png` at 256
//! pixels, `Previews/big.png` at 1024) and beside a viewer derivative (100, 200 and 400
//! pixels).
//!
//! A thumbnail is an orthographic view of the visible bodies: the design's home view when
//! it has one, otherwise the isometric view looking along (−1, −1, −1) with +Y up. The view
//! is fitted to the bodies' bounding box, enlarged by a tenth of its diameter. Bodies are
//! shaded with their colours under ambient light that is stronger from above, a light from
//! the viewer and an extra white light shining along (1, −1, −1) with half-strength
//! highlights, and their edges are drawn over them. A
//! soft shadow falls straight down onto a ground plane under the lowest point. The
//! background is transparent. Colours are tone-mapped, and every pixel averages eight
//! samples.

use cw_math::{Point3, Vector3};

use super::mesh::MeshItem;
use super::raster::Raster;
use crate::atf::model::Camera;

/// A body as the thumbnail draws it: world positions (cm), triangles, the colour (sRGB,
/// 0–1), its opacity and the edges drawn over it.
#[derive(Clone, Debug, PartialEq)]
pub struct ThumbnailMesh {
    /// The positions.
    pub positions: Vec<Point3>,
    /// The triangles (indices into the positions).
    pub triangles: Vec<[u32; 3]>,
    /// The per-position normals (empty: each triangle's own normal).
    pub normals: Vec<Vector3>,
    /// The colour.
    pub color: [f64; 3],
    /// The opacity, 0–1.
    pub opacity: f64,
    /// The edges (pairs of position indices).
    pub edges: Vec<[u32; 2]>,
}

/// The default body colour (a neutral light grey) for bodies without one.
pub const DEFAULT_COLOR: [f64; 3] = [0.8, 0.8, 0.8];

/// The colour edges are drawn in.
pub const EDGE_COLOR: [f64; 3] = [0.08, 0.08, 0.08];

/// The opacity of the ground shadow at its darkest.
pub const SHADOW_OPACITY: f64 = 0.35;

/// The thumbnail sizes stored with a design (small, big) and beside a viewer derivative.
pub const DESIGN_SIZES: [u32; 2] = [256, 1024];
/// The viewer derivative's thumbnail sizes.
pub const DERIVATIVE_SIZES: [u32; 3] = [100, 200, 400];

impl ThumbnailMesh {
    /// A body from a collected mesh item: its triangles, its colour (the default grey
    /// without one), and as edges the borders between different faces and the open
    /// borders of the mesh.
    #[must_use]
    pub fn from_item(item: &MeshItem) -> Self {
        let m = &item.mesh;
        let (color, opacity) = item.color.map_or((DEFAULT_COLOR, 1.0), |c| {
            let [r, g, b, a] = c.to_unit();
            ([r, g, b], a)
        });
        Self {
            positions: m.positions.clone(),
            triangles: m.triangles.clone(),
            normals: if m.normals.len() == m.positions.len() {
                m.normals.clone()
            } else {
                Vec::new()
            },
            color,
            opacity,
            edges: feature_edges(&m.positions, &m.triangles, &m.face_segments),
        }
    }
}

/// The edges between triangles of different faces, and the edges only one triangle uses.
/// Positions are matched by value, so a mesh split at face borders still shows them.
/// `face_segments` gives the source face of each triangle (as the mesh model stores
/// it); when it does not cover every triangle the whole mesh is one face.
#[must_use]
pub fn feature_edges(
    positions: &[Point3],
    triangles: &[[u32; 3]],
    face_segments: &[u32],
) -> Vec<[u32; 2]> {
    use std::collections::HashMap;
    // The face of each triangle.
    let face_of: Vec<usize> = if face_segments.len() == triangles.len() {
        face_segments.iter().map(|&f| f as usize).collect()
    } else {
        vec![0; triangles.len()]
    };
    // Weld positions by their exact bits.
    let key = |p: Point3| [p.x.to_bits(), p.y.to_bits(), p.z.to_bits()];
    let mut weld: HashMap<[u64; 3], u32> = HashMap::new();
    let ids: Vec<u32> = positions
        .iter()
        .enumerate()
        .map(|(i, p)| *weld.entry(key(*p)).or_insert(i as u32))
        .collect();
    // Per welded edge: the face and the original indices of each triangle using it.
    type Uses = Vec<(usize, [u32; 2])>;
    let mut uses: HashMap<(u32, u32), Uses> = HashMap::new();
    for (t, tri) in triangles.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (tri[k], tri[(k + 1) % 3]);
            let (Some(&wa), Some(&wb)) = (ids.get(a as usize), ids.get(b as usize)) else {
                continue;
            };
            if wa == wb {
                continue;
            }
            uses.entry((wa.min(wb), wa.max(wb)))
                .or_default()
                .push((face_of[t], [a, b]));
        }
    }
    let mut out: Vec<[u32; 2]> = uses
        .values()
        .filter(|u| u.len() == 1 || u.iter().any(|x| x.0 != u[0].0))
        .map(|u| u[0].1)
        .collect();
    out.sort_unstable();
    out
}

/// The eight sample positions inside a pixel (a rotated grid, offsets from its centre).
const SAMPLES: [(f64, f64); 8] = [
    (0.0625, -0.1875),
    (-0.0625, 0.1875),
    (0.3125, 0.0625),
    (-0.1875, -0.3125),
    (-0.3125, 0.3125),
    (-0.4375, -0.0625),
    (0.1875, 0.4375),
    (0.4375, -0.4375),
];

/// The view a thumbnail is drawn from.
#[derive(Clone, Copy, Debug, PartialEq)]
struct View {
    center: Point3,
    right: Vector3,
    up: Vector3,
    forward: Vector3,
    half: f64,
}

impl View {
    fn fit(meshes: &[ThumbnailMesh], home: Option<&Camera>) -> Option<Self> {
        let mut pts = meshes.iter().flat_map(|m| m.positions.iter().copied());
        let first = pts.next()?;
        let (lo, hi) = pts.fold((first, first), |(lo, hi), p| {
            (
                Point3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z)),
                Point3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z)),
            )
        });
        let center = Point3::new(
            (lo.x + hi.x) / 2.0,
            (lo.y + hi.y) / 2.0,
            (lo.z + hi.z) / 2.0,
        );
        let diameter = lo.distance_to(hi);
        let (mut forward, mut up) = (Vector3::new(-1.0, -1.0, -1.0), Vector3::new(0.0, 1.0, 0.0));
        if let Some(c) = home {
            let f = c.target - c.eye;
            if f.length() > 1e-12 && f.cross(c.up).length() > 1e-12 {
                forward = f;
                up = c.up;
            }
        }
        let forward = forward.normalized();
        let right = forward.cross(up).normalized();
        let up = right.cross(forward).normalized();
        // The fitted square spans the enlarged diameter; a point has a unit square.
        let half = if diameter > 0.0 {
            diameter * 1.1 / 2.0
        } else {
            1.0
        };
        Some(Self {
            center,
            right,
            up,
            forward,
            half,
        })
    }

    /// Pixel x, pixel y and depth of a world point in an image of `size` pixels.
    fn project(&self, p: Point3, size: f64) -> (f64, f64, f64) {
        let d = p - self.center;
        let x = d.dot(self.right) / self.half;
        let y = d.dot(self.up) / self.half;
        (
            (x + 1.0) / 2.0 * size,
            (1.0 - y) / 2.0 * size,
            d.dot(self.forward),
        )
    }
}

/// The tone curve (a filmic fit) followed by sRGB encoding, for a linear value.
fn tone(v: f64) -> f64 {
    let x = v.max(0.0);
    let t = (x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14);
    let t = t.clamp(0.0, 1.0);
    if t <= 0.003_130_8 {
        12.92 * t
    } else {
        1.055 * t.powf(1.0 / 2.4) - 0.055
    }
}

/// sRGB to linear.
fn linear(c: f64) -> f64 {
    if c <= 0.040_45 {
        c / 12.92
    } else {
        ((c + 0.055) / 1.055).powf(2.4)
    }
}

/// The linear exposure that maps a fully lit white face to about the display's white.
const EXPOSURE: f64 = 1.6;

/// Draws a thumbnail of `size` × `size` pixels. With no bodies the image is fully
/// transparent.
#[must_use]
pub fn render(meshes: &[ThumbnailMesh], home: Option<&Camera>, size: u32) -> Raster {
    let n = size as usize;
    let mut accum = vec![[0.0f64; 4]; n * n];
    let Some(view) = View::fit(meshes, home) else {
        return Raster {
            width: size,
            height: size,
            rgba: vec![0; n * n * 4],
        };
    };
    let fsize = f64::from(size);
    // The ground plane lies under the lowest point; up is +Y.
    let ground = meshes
        .iter()
        .flat_map(|m| m.positions.iter().map(|p| p.y))
        .fold(f64::INFINITY, f64::min);
    let shadow = shadow_mask(meshes, &view, ground, n);
    let key = -view.forward;
    let extra = Vector3::new(-1.0, 1.0, 1.0).normalized();
    for &(jx, jy) in &SAMPLES {
        let mut depth = vec![f64::INFINITY; n * n];
        let mut color = vec![[0.0f64; 4]; n * n];
        for m in meshes {
            let proj: Vec<(f64, f64, f64)> = m
                .positions
                .iter()
                .map(|p| {
                    let (x, y, z) = view.project(*p, fsize);
                    (x - jx, y - jy, z)
                })
                .collect();
            let base = m.color.map(linear);
            for tri in &m.triangles {
                let [Some(a), Some(b), Some(c)] = tri.map(|i| proj.get(i as usize).copied()) else {
                    continue;
                };
                let pa = m.positions[tri[0] as usize];
                let face_n =
                    (m.positions[tri[1] as usize] - pa).cross(m.positions[tri[2] as usize] - pa);
                if face_n.length() <= 0.0 {
                    continue;
                }
                let face_n = face_n.normalized();
                let normals = (m.normals.len() == m.positions.len())
                    .then(|| tri.map(|i| m.normals[i as usize]));
                raster_triangle(a, b, c, n, |px, w, z| {
                    if z >= depth[px] {
                        return;
                    }
                    let mut nn = normals.map_or(face_n, |ns| {
                        let v = ns[0] * w[0] + ns[1] * w[1] + ns[2] * w[2];
                        if v.length() > 1e-12 {
                            v.normalized()
                        } else {
                            face_n
                        }
                    });
                    // Both sides of an open sheet are lit.
                    if nn.dot(key) < 0.0 {
                        nn = -nn;
                    }
                    // Ambient light comes more from the sky above than from the ground.
                    let ambient = 0.14 + 0.1 * nn.y;
                    let diffuse =
                        ambient + 0.65 * nn.dot(key).max(0.0) + 0.5 * nn.dot(extra).max(0.0);
                    let h = (extra + key).normalized();
                    let spec = 0.5 * nn.dot(h).max(0.0).powi(32);
                    depth[px] = z;
                    let lit = base.map(|c| (c * diffuse + spec) * EXPOSURE);
                    color[px] = [tone(lit[0]), tone(lit[1]), tone(lit[2]), m.opacity];
                });
            }
        }
        // Edges over the faces they bound: a slight depth allowance keeps them on top.
        let bias = view.half * 2e-3;
        for m in meshes {
            for e in &m.edges {
                let (Some(p), Some(q)) = (
                    m.positions.get(e[0] as usize),
                    m.positions.get(e[1] as usize),
                ) else {
                    continue;
                };
                let (ax, ay, az) = view.project(*p, fsize);
                let (bx, by, bz) = view.project(*q, fsize);
                let (ax, ay, bx, by) = (ax - jx, ay - jy, bx - jx, by - jy);
                let len = (bx - ax).hypot(by - ay);
                let steps = (len * 2.0).ceil().max(1.0) as usize;
                for s in 0..=steps {
                    let t = s as f64 / steps as f64;
                    let (x, y, z) = (ax + (bx - ax) * t, ay + (by - ay) * t, az + (bz - az) * t);
                    let (xi, yi) = (x.floor(), y.floor());
                    if xi < 0.0 || yi < 0.0 || xi >= fsize || yi >= fsize {
                        continue;
                    }
                    let px = yi as usize * n + xi as usize;
                    if z <= depth[px] + bias {
                        depth[px] = depth[px].min(z);
                        color[px] = [EDGE_COLOR[0], EDGE_COLOR[1], EDGE_COLOR[2], 1.0];
                    }
                }
            }
        }
        for (px, c) in color.iter().enumerate() {
            // Over the shadow, premultiplied.
            let sh = shadow[px] * SHADOW_OPACITY;
            let a = c[3] + sh * (1.0 - c[3]);
            let acc = &mut accum[px];
            for (slot, v) in acc.iter_mut().zip(&c[..3]) {
                *slot += v * c[3];
            }
            acc[3] += a;
        }
    }
    let count = SAMPLES.len() as f64;
    let mut rgba = Vec::with_capacity(n * n * 4);
    for acc in &accum {
        let a = acc[3] / count;
        for &premultiplied in &acc[..3] {
            // Unpremultiplied colour; the shadow is black.
            let v = if a > 0.0 {
                premultiplied / count / a
            } else {
                0.0
            };
            rgba.push((v.clamp(0.0, 1.0) * 255.0).round() as u8);
        }
        rgba.push((a.clamp(0.0, 1.0) * 255.0).round() as u8);
    }
    Raster {
        width: size,
        height: size,
        rgba,
    }
}

/// The ground shadow's strength per pixel, 0–1: the bodies flattened straight down onto
/// the ground, softened over about one percent of the image.
fn shadow_mask(meshes: &[ThumbnailMesh], view: &View, ground: f64, n: usize) -> Vec<f64> {
    let fsize = n as f64;
    let mut mask = vec![0.0f64; n * n];
    for m in meshes {
        let proj: Vec<(f64, f64, f64)> = m
            .positions
            .iter()
            .map(|p| view.project(Point3::new(p.x, ground, p.z), fsize))
            .collect();
        for tri in &m.triangles {
            let [Some(a), Some(b), Some(c)] = tri.map(|i| proj.get(i as usize).copied()) else {
                continue;
            };
            raster_triangle(a, b, c, n, |px, _, _| mask[px] = m.opacity.max(mask[px]));
        }
    }
    let r = (n / 100).max(1);
    blur(&mask, n, r)
}

/// A box blur of radius `r`, rows then columns.
fn blur(src: &[f64], n: usize, r: usize) -> Vec<f64> {
    let pass = |src: &[f64], horizontal: bool| -> Vec<f64> {
        let mut out = vec![0.0; n * n];
        for line in 0..n {
            for i in 0..n {
                let lo = i.saturating_sub(r);
                let hi = (i + r).min(n - 1);
                let mut s = 0.0;
                for j in lo..=hi {
                    s += if horizontal {
                        src[line * n + j]
                    } else {
                        src[j * n + line]
                    };
                }
                let v = s / (2 * r + 1) as f64;
                if horizontal {
                    out[line * n + i] = v;
                } else {
                    out[i * n + line] = v;
                }
            }
        }
        out
    };
    pass(&pass(src, true), false)
}

/// Fills a projected triangle: calls `f` for each covered pixel centre with the pixel
/// index, the barycentric weights and the interpolated depth.
fn raster_triangle(
    a: (f64, f64, f64),
    b: (f64, f64, f64),
    c: (f64, f64, f64),
    n: usize,
    mut f: impl FnMut(usize, [f64; 3], f64),
) {
    let area = (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    if area.abs() < 1e-18 || !area.is_finite() {
        return;
    }
    let fsize = n as f64;
    let x0 = a.0.min(b.0).min(c.0).floor().max(0.0);
    let x1 = a.0.max(b.0).max(c.0).ceil().min(fsize - 1.0);
    let y0 = a.1.min(b.1).min(c.1).floor().max(0.0);
    let y1 = a.1.max(b.1).max(c.1).ceil().min(fsize - 1.0);
    if x0 > x1 || y0 > y1 {
        return;
    }
    let edge = |p: (f64, f64, f64), q: (f64, f64, f64), x: f64, y: f64| {
        (q.0 - p.0) * (y - p.1) - (q.1 - p.1) * (x - p.0)
    };
    for yi in y0 as usize..=y1 as usize {
        let y = yi as f64 + 0.5;
        for xi in x0 as usize..=x1 as usize {
            let x = xi as f64 + 0.5;
            let w0 = edge(b, c, x, y) / area;
            let w1 = edge(c, a, x, y) / area;
            let w2 = edge(a, b, x, y) / area;
            if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                continue;
            }
            let z = w0 * a.2 + w1 * b.2 + w2 * c.2;
            f(yi * n + xi, [w0, w1, w2], z);
        }
    }
}

/// The PNG of a thumbnail.
#[must_use]
pub fn render_png(meshes: &[ThumbnailMesh], home: Option<&Camera>, size: u32) -> Vec<u8> {
    super::raster::encode_png(&render(meshes, home, size))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A unit-free box from `lo` to `hi` with one face per side.
    fn cuboid(lo: Point3, hi: Point3, color: [f64; 3]) -> ThumbnailMesh {
        let c = |i: u32| {
            Point3::new(
                if i & 1 == 0 { lo.x } else { hi.x },
                if i & 2 == 0 { lo.y } else { hi.y },
                if i & 4 == 0 { lo.z } else { hi.z },
            )
        };
        let quads: [[u32; 4]; 6] = [
            [0, 2, 3, 1],
            [4, 5, 7, 6],
            [0, 1, 5, 4],
            [2, 6, 7, 3],
            [0, 4, 6, 2],
            [1, 3, 7, 5],
        ];
        let mut positions = Vec::new();
        let mut triangles = Vec::new();
        for q in quads {
            let base = positions.len() as u32;
            positions.extend(q.iter().map(|&i| c(i)));
            triangles.push([base, base + 1, base + 2]);
            triangles.push([base, base + 2, base + 3]);
        }
        let faces: Vec<u32> = (0..6).flat_map(|f| [f, f]).collect();
        let edges = feature_edges(&positions, &triangles, &faces);
        ThumbnailMesh {
            positions,
            triangles,
            normals: Vec::new(),
            color,
            opacity: 1.0,
            edges,
        }
    }

    fn px(r: &Raster, x: u32, y: u32) -> [u8; 4] {
        let i = ((y * r.width + x) * 4) as usize;
        [r.rgba[i], r.rgba[i + 1], r.rgba[i + 2], r.rgba[i + 3]]
    }

    #[test]
    fn box_edges_are_the_twelve_sides() {
        let m = cuboid(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(1.0, 2.0, 3.0),
            DEFAULT_COLOR,
        );
        // Each face is split into two triangles; only the face borders count.
        assert_eq!(m.edges.len(), 12);
        // Without face information every border of the welded mesh is interior.
        assert!(feature_edges(&m.positions, &m.triangles, &[]).is_empty());
        assert!(feature_edges(&m.positions, &m.triangles, &[3; 12]).is_empty());
        // A faceted kernel box carries its face of every triangle.
        let obb = cw_brep::OrientedBoundingBox3D::create(
            Point3::new(0.0, 0.0, 0.0),
            Vector3::X,
            Vector3::Y,
            1.0,
            2.0,
            3.0,
        )
        .unwrap();
        let body = cw_brep::TemporaryBRepManager::get()
            .create_box(&obb)
            .unwrap();
        let mesh = crate::tess::tessellate_body(
            &body,
            &crate::atf::settings::TessellationSettings::mesh_export_defaults(),
        )
        .unwrap();
        assert_eq!(
            feature_edges(&mesh.positions, &mesh.triangles, &mesh.face_segments).len(),
            12
        );
    }

    #[test]
    fn empty_scene_is_transparent() {
        let r = render(&[], None, 16);
        assert_eq!((r.width, r.height), (16, 16));
        assert!(r.rgba.iter().all(|&b| b == 0));
    }

    #[test]
    fn cube_is_centred_lit_and_edged() {
        let red = cuboid(
            Point3::new(-1.0, -1.0, -1.0),
            Point3::new(1.0, 1.0, 1.0),
            [0.8, 0.1, 0.1],
        );
        let r = render(std::slice::from_ref(&red), None, 64);
        // Corners are empty; the centre is opaque red.
        assert_eq!(px(&r, 0, 0)[3], 0);
        assert_eq!(px(&r, 63, 0)[3], 0);
        let c = px(&r, 32, 32);
        assert_eq!(c[3], 255);
        assert!(c[0] > 2 * c[1] && c[0] > 2 * c[2], "{c:?}");
        // The cube fills most of the fitted square: diameter √12 enlarged by a tenth.
        let row: Vec<u8> = (0..64).map(|x| px(&r, x, 32)[3]).collect();
        let covered = row.iter().filter(|&&a| a == 255).count();
        assert!((40..=58).contains(&covered), "{covered}");
        // Dark edge pixels exist among the red ones.
        let dark = (0..64 * 64).filter(|i| {
            let p = px(&r, i % 64, i / 64);
            p[3] == 255 && p[0] < 60 && p[1] < 60 && p[2] < 60
        });
        assert!(dark.count() > 20);
        // The three visible faces are lit differently.
        let shades: std::collections::BTreeSet<u8> =
            [px(&r, 32, 20), px(&r, 22, 38), px(&r, 42, 38)]
                .iter()
                .map(|p| p[0])
                .collect();
        assert_eq!(shades.len(), 3, "{shades:?}");
        // Rendering is deterministic.
        assert_eq!(render(std::slice::from_ref(&red), None, 64), r);
        // PNG round trip.
        let back = crate::formats::raster::decode_png(&render_png(&[red], None, 64)).unwrap();
        assert_eq!(back, r);
    }

    #[test]
    fn a_shadow_falls_under_a_floating_body() {
        // A thin wide plate seen from the default view: its shadow on the ground lies
        // below it on the image and is a translucent black.
        let plate = cuboid(
            Point3::new(-2.0, 3.0, -2.0),
            Point3::new(2.0, 3.2, 2.0),
            DEFAULT_COLOR,
        );
        let post = cuboid(
            Point3::new(-0.05, 0.0, -0.05),
            Point3::new(0.05, 0.1, 0.05),
            DEFAULT_COLOR,
        );
        let r = render(&[plate, post], None, 96);
        let shadowed = r
            .rgba
            .chunks(4)
            .filter(|p| p[3] > 0 && p[3] < 200 && p[0] == 0 && p[1] == 0 && p[2] == 0)
            .count();
        assert!(shadowed > 50, "{shadowed}");
    }

    #[test]
    fn home_view_is_used() {
        let m = cuboid(
            Point3::new(0.0, 0.0, 0.0),
            Point3::new(4.0, 1.0, 1.0),
            DEFAULT_COLOR,
        );
        // Looking down −Z the long side runs across the image.
        let front = Camera {
            eye: Point3::new(2.0, 0.5, 10.0),
            target: Point3::new(2.0, 0.5, 0.0),
            up: Vector3::new(0.0, 1.0, 0.0),
            perspective: false,
            field_of_view: 0.5,
        };
        let r = render(std::slice::from_ref(&m), Some(&front), 64);
        let wide = (0..64).filter(|&x| px(&r, x, 32)[3] == 255).count();
        let tall = (0..64).filter(|&y| px(&r, 32, y)[3] == 255).count();
        assert!(wide > 3 * tall, "{wide} {tall}");
    }
}
