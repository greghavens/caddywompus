//! The picture of the bodies: faces and edges drawn with a depth buffer, in the visual style
//! in use.
//!
//! The picture is made here rather than in the window system's own drawing so that the
//! viewport and its captures show the same thing. Faces hide what lies behind them, however
//! they cross. An edge lies on the faces it bounds, so it counts as hidden only where every
//! face around the pixel is clearly nearer.

use std::rc::Rc;

use cw_math::Point3;
use eframe::egui::{self, Color32};

use crate::bodies::BodyMeshes;
use crate::camera::{Camera, CameraType};
use crate::modeling::{edge_id, face_id};
use crate::viewport::{self, ViewRect};

/// What a visual style draws.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Style {
    /// Shaded faces; without them the bodies are see-through.
    pub faces: bool,
    /// How the edges in sight are drawn.
    pub edges: bool,
    /// Whether edges behind faces are drawn dimmed.
    pub hidden: bool,
    /// Whether faces hide edges at all.
    pub hides: bool,
}

impl Style {
    /// The parts of a `VisualStyles` value; an unknown one draws as the default.
    #[must_use]
    pub const fn of(visual_style: i32) -> Self {
        let (faces, edges, hidden, hides) = match visual_style {
            0 => (true, false, false, true),
            1 => (true, true, true, true),
            3 => (false, true, false, false),
            4 => (false, true, true, true),
            5 => (false, true, false, true),
            _ => (true, true, false, true),
        };
        Self {
            faces,
            edges,
            hidden,
            hides,
        }
    }
}

/// How the bodies look.
#[allow(missing_debug_implementations)]
pub struct Look<'a> {
    /// The visual style.
    pub style: Style,
    /// The ids of the selected faces, edges and bodies.
    pub selected: &'a [String],
    /// The id under the pointer.
    pub hovered: Option<&'a str>,
    /// The colour of the edges.
    pub edge: Color32,
    /// How much hidden edges are dimmed, in percent.
    pub dimming: i32,
    /// A body's linear colour and opacity; none for the plain one.
    pub color: &'a dyn Fn(usize) -> Option<([f32; 3], u8)>,
}

/// A point on the picture and how near it is (more is nearer). Nearness changes evenly over
/// the picture along any straight line or flat face.
#[derive(Clone, Copy, Debug)]
struct Spot {
    x: f64,
    y: f64,
    near: f64,
}

/// A flat triangle to fill.
struct Tri {
    at: [Spot; 3],
    color: Color32,
}

/// A straight piece of an edge.
struct Piece {
    ends: [Spot; 2],
    color: Color32,
    width: f64,
    /// Whether it shows through faces.
    through: bool,
}

/// Where the model's points go on the picture.
struct Lens<'a> {
    camera: &'a Camera,
    rect: ViewRect,
    scale: f64,
    parallel: bool,
    back: cw_math::Vector3,
    /// The nearest depth that is drawn.
    front: f64,
}

impl<'a> Lens<'a> {
    fn new(camera: &'a Camera, rect: ViewRect, scale: f64) -> Self {
        Self {
            camera,
            rect,
            scale,
            parallel: camera.camera_type == CameraType::Orthographic,
            back: camera.basis().2,
            front: camera.distance() * 1e-4,
        }
    }

    /// How far a point is from the eye, along the view.
    fn depth(&self, p: Point3) -> f64 {
        self.camera.distance() - self.camera.target.vector_to(p).dot(self.back)
    }

    fn spot(&self, p: Point3) -> Option<Spot> {
        let [x, y] = viewport::project(self.camera, self.rect, p)?;
        let depth = self.depth(p);
        Some(Spot {
            x: x * self.scale,
            y: y * self.scale,
            near: if self.parallel { -depth } else { 1.0 / depth },
        })
    }

    /// The part of a closed outline in front of the eye.
    fn clipped(&self, points: &[Point3]) -> Vec<Point3> {
        if self.parallel {
            return points.to_vec();
        }
        let mut out = Vec::with_capacity(points.len() + 1);
        for (i, &a) in points.iter().enumerate() {
            let b = points[(i + 1) % points.len()];
            let (da, db) = (self.depth(a) - self.front, self.depth(b) - self.front);
            if da >= 0.0 {
                out.push(a);
            }
            if (da < 0.0) != (db < 0.0) {
                out.push(a + (b - a) * (da / (da - db)));
            }
        }
        out
    }

    /// The part of a line in front of the eye.
    fn clipped_line(&self, a: Point3, b: Point3) -> Option<[Point3; 2]> {
        if self.parallel {
            return Some([a, b]);
        }
        let (da, db) = (self.depth(a) - self.front, self.depth(b) - self.front);
        let cut = || a + (b - a) * (da / (da - db));
        match (da >= 0.0, db >= 0.0) {
            (true, true) => Some([a, b]),
            (true, false) => Some([a, cut()]),
            (false, true) => Some([cut(), b]),
            (false, false) => None,
        }
    }

    /// The nearness two spots may differ by and still count as the same place: half a pixel's
    /// size in the model, at that depth.
    fn slack(&self, near: f64) -> f64 {
        let pixel = viewport::pixel_size(self.camera, self.rect) / self.scale;
        if self.parallel {
            pixel * 0.5
        } else {
            0.5 * pixel / self.camera.distance() * near
        }
    }
}

/// A body's linear colour shaded by `light` and brought to display values.
fn shaded(color: Option<([f32; 3], u8)>, light: f64) -> Color32 {
    let ([r, g, b], alpha) = color.unwrap_or(([0.6, 0.6, 0.6], 255));
    #[allow(clippy::cast_possible_truncation)]
    let k = (0.35 + 0.65 * light) as f32;
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let c = |v: f32| ((v * k).clamp(0.0, 1.0).powf(1.0 / 2.2) * 255.0) as u8;
    Color32::from_rgba_unmultiplied(c(r), c(g), c(b), alpha)
}

/// The size of a picture of `rect` at `scale` pixels a point.
#[must_use]
pub fn size(rect: ViewRect, scale: f64) -> [usize; 2] {
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let side = |v: f64| (v * scale).round().clamp(1.0, 16_384.0) as usize;
    [side(rect.width), side(rect.height)]
}

/// The last picture of each viewport, drawn again only when something in it changes.
#[derive(Default)]
#[allow(missing_debug_implementations)]
pub struct Pictures(Vec<Kept>);

struct Kept {
    slot: usize,
    key: String,
    /// The bodies drawn; held so that another set cannot take their place in memory.
    meshes: Rc<BodyMeshes>,
    texture: egui::TextureHandle,
}

impl Pictures {
    /// Shows the bodies in viewport `slot`, which lies at `area`; `smooth` draws them twice
    /// as fine and averages.
    #[allow(clippy::too_many_arguments)]
    pub fn show(
        &mut self,
        painter: &egui::Painter,
        slot: usize,
        area: egui::Rect,
        meshes: &Rc<BodyMeshes>,
        camera: &Camera,
        rect: ViewRect,
        look: &Look,
        smooth: bool,
    ) {
        if meshes.faces.is_empty() && meshes.edges.is_empty() {
            return;
        }
        let pixels = f64::from(painter.ctx().pixels_per_point());
        let mut bodies: Vec<usize> = meshes.faces.iter().map(|f| f.body).collect();
        bodies.dedup();
        let colors: Vec<_> = bodies.iter().map(|&b| (look.color)(b)).collect();
        let key = format!(
            "{camera:?}{rect:?}{pixels}{smooth}{:?}{:?}{:?}{:?}{}{colors:?}",
            look.style, look.selected, look.hovered, look.edge, look.dimming,
        );
        let at = self.0.iter().position(|k| k.slot == slot);
        if at.is_none_or(|i| self.0[i].key != key || !Rc::ptr_eq(&self.0[i].meshes, meshes)) {
            let size = size(rect, pixels);
            let image = if smooth {
                let fine = draw(meshes, camera, rect, pixels * 2.0, look);
                halved(&fine, self::size(rect, pixels * 2.0), size)
            } else {
                draw(meshes, camera, rect, pixels, look)
            };
            let image = egui::ColorImage::new(size, image);
            let options = egui::TextureOptions::NEAREST;
            if let Some(i) = at {
                let k = &mut self.0[i];
                k.texture.set(image, options);
                k.key = key;
                k.meshes = Rc::clone(meshes);
            } else {
                let texture = painter.ctx().load_texture("bodies", image, options);
                self.0.push(Kept {
                    slot,
                    key,
                    meshes: Rc::clone(meshes),
                    texture,
                });
            }
        }
        if let Some(k) = self.0.iter().find(|k| k.slot == slot) {
            let whole = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            painter.image(k.texture.id(), area, whole, Color32::WHITE);
        }
    }
}

/// A picture of size `to` from one twice as fine.
fn halved(fine: &[Color32], [fw, fh]: [usize; 2], [w, h]: [usize; 2]) -> Vec<Color32> {
    let mut out = Vec::with_capacity(w * h);
    for y in 0..h {
        for x in 0..w {
            let mut sums = [0_u16; 4];
            for (i, j) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                let q = fine[(2 * y + j).min(fh - 1) * fw + (2 * x + i).min(fw - 1)];
                for (sum, v) in sums.iter_mut().zip(q.to_array()) {
                    *sum += u16::from(v);
                }
            }
            #[allow(clippy::cast_possible_truncation)]
            let [r, g, b, a] = sums.map(|v| ((v + 2) / 4) as u8);
            out.push(Color32::from_rgba_premultiplied(r, g, b, a));
        }
    }
    out
}

/// Draws the bodies as `camera` sees them in `rect`, at `scale` pixels a point: rows of
/// premultiplied colours from the top, clear where there is no body.
#[must_use]
pub fn draw(
    meshes: &BodyMeshes,
    camera: &Camera,
    rect: ViewRect,
    scale: f64,
    look: &Look,
) -> Vec<Color32> {
    let [w, h] = size(rect, scale);
    let lens = Lens::new(camera, rect, scale);
    let (mut solid, clear) = if look.style.faces || look.style.hides {
        triangles(meshes, &lens, look)
    } else {
        (Vec::new(), Vec::new())
    };
    // Where the picture shows no faces they still hide the edges behind them, clear bodies'
    // too.
    let mut clear = clear;
    if !look.style.faces {
        solid.append(&mut clear);
    }
    clear.sort_by(|a, b| {
        let near = |t: &Tri| t.at.iter().map(|s| s.near).sum::<f64>();
        near(a).total_cmp(&near(b))
    });
    let pieces = pieces(meshes, &lens, look);
    let mut colors = vec![Color32::TRANSPARENT; w * h];
    let mut depths = vec![f64::NEG_INFINITY; w * h];
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get().min(16));
    let rows = h.div_ceil(threads).max(16);
    let faces = look.style.faces;
    let fill = |top: usize, c: &mut [Color32], d: &mut [f64]| {
        for t in &solid {
            cover(t, w, top, d.len() / w, &mut |i, near| {
                if near > d[i] {
                    d[i] = near;
                    if faces {
                        c[i] = t.color;
                    }
                }
            });
        }
        for t in &clear {
            cover(t, w, top, d.len() / w, &mut |i, near| {
                if near > d[i] {
                    c[i] = c[i].blend(t.color);
                }
            });
        }
    };
    std::thread::scope(|s| {
        let bands = colors.chunks_mut(rows * w).zip(depths.chunks_mut(rows * w));
        for (k, (c, d)) in bands.enumerate() {
            let fill = &fill;
            s.spawn(move || fill(k * rows, c, d));
        }
    });
    let depths = &depths;
    let (pieces, lens) = (&pieces, &lens);
    let kept = if look.style.hidden {
        1.0 - f64::from(look.dimming.clamp(0, 100)) / 100.0
    } else {
        0.0
    };
    std::thread::scope(|s| {
        for (k, c) in colors.chunks_mut(rows * w).enumerate() {
            s.spawn(move || {
                for p in pieces {
                    line(p, w, k * rows, c, depths, lens, kept);
                }
            });
        }
    });
    colors
}

/// The faces to fill, the opaque ones and the clear ones.
fn triangles(meshes: &BodyMeshes, lens: &Lens, look: &Look) -> (Vec<Tri>, Vec<Tri>) {
    use crate::theme::highlight;
    let (mut solid, mut clear) = (Vec::new(), Vec::new());
    for face in &meshes.faces {
        let id = face_id(face.body, face.face);
        let whole = crate::select_tools::body_id(face.body);
        let overlay = if look.selected.contains(&id) || look.selected.contains(&whole) {
            Some(highlight::selected_fill())
        } else if look.hovered == Some(id.as_str()) {
            Some(highlight::hover_fill())
        } else {
            None
        };
        let body = (look.color)(face.body);
        for t in &face.triangles {
            let n = (t[1] - t[0]).cross(t[2] - t[0]).try_normalized();
            let mut color = shaded(body, n.map_or(0.5, |n| n.dot(lens.back).abs()));
            if let Some(o) = overlay {
                color = color.blend(o);
            }
            let spots: Vec<Spot> = lens
                .clipped(t)
                .into_iter()
                .filter_map(|p| lens.spot(p))
                .collect();
            for k in 1..spots.len().saturating_sub(1) {
                let tri = Tri {
                    at: [spots[0], spots[k], spots[k + 1]],
                    color,
                };
                if color.is_opaque() {
                    solid.push(tri);
                } else {
                    clear.push(tri);
                }
            }
        }
    }
    (solid, clear)
}

/// The edges to draw, marked ones last.
fn pieces(meshes: &BodyMeshes, lens: &Lens, look: &Look) -> Vec<Piece> {
    use crate::theme::highlight;
    let (mut plain, mut marked) = (Vec::new(), Vec::new());
    for (i, polyline) in meshes.edges.iter().enumerate() {
        let id = edge_id(meshes.edge_bodies[i], meshes.edge_ids[i]);
        let mark = if look.selected.contains(&id) {
            Some(highlight::SELECTED_EDGE)
        } else if look.hovered == Some(id.as_str()) {
            Some(highlight::HOVER_EDGE)
        } else {
            None
        };
        if mark.is_none() && !look.style.edges {
            continue;
        }
        for q in polyline.windows(2) {
            let Some([a, b]) = lens.clipped_line(q[0], q[1]) else {
                continue;
            };
            let (Some(a), Some(b)) = (lens.spot(a), lens.spot(b)) else {
                continue;
            };
            let piece = Piece {
                ends: [a, b],
                color: mark.unwrap_or(look.edge),
                width: if mark.is_some() { 2.0 } else { 1.0 } * lens.scale,
                through: mark.is_some() || !look.style.hides,
            };
            if mark.is_some() {
                marked.push(piece);
            } else {
                plain.push(piece);
            }
        }
    }
    plain.append(&mut marked);
    plain
}

/// The first pixel whose middle is at or after `v`, within `0..=limit`.
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
fn first(v: f64, limit: usize) -> usize {
    ((v - 0.5).ceil().max(0.0) as usize).min(limit)
}

/// Calls `put` with every pixel (counted from row `top` of a picture `w` wide) whose middle
/// lies in the triangle, and the nearness there. Triangles that share a side share no pixel.
fn cover(t: &Tri, w: usize, top: usize, rows: usize, put: &mut dyn FnMut(usize, f64)) {
    let mut p = t.at;
    p.sort_by(|a, b| a.y.total_cmp(&b.y));
    let [a, b, c] = p;
    let det = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
    if det == 0.0 || !det.is_finite() {
        return;
    }
    let along_x = ((b.near - a.near) * (c.y - a.y) - (c.near - a.near) * (b.y - a.y)) / det;
    let along_y = ((c.near - a.near) * (b.x - a.x) - (b.near - a.near) * (c.x - a.x)) / det;
    let bottom = top + rows;
    for row in first(a.y, bottom).max(top)..first(c.y, bottom) {
        #[allow(clippy::cast_precision_loss)]
        let y = row as f64 + 0.5;
        let cross = |u: Spot, v: Spot| u.x + (v.x - u.x) * ((y - u.y) / (v.y - u.y));
        let long = cross(a, c);
        let short = if y < b.y { cross(a, b) } else { cross(b, c) };
        let (lo, hi) = (first(long.min(short), w), first(long.max(short), w));
        for x in lo..hi {
            #[allow(clippy::cast_precision_loss)]
            let near = a.near + along_x * (x as f64 + 0.5 - a.x) + along_y * (y - a.y);
            put((row - top) * w + x, near);
        }
    }
}

/// Draws a piece of an edge over the rows of `colors` that start at row `top`, its sides
/// smoothed. Where it is hidden the share `kept` of its strength is left.
fn line(
    p: &Piece,
    w: usize,
    top: usize,
    colors: &mut [Color32],
    depths: &[f64],
    lens: &Lens,
    kept: f64,
) {
    let [a, b] = p.ends;
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let long = dx.hypot(dy);
    if !long.is_finite() {
        return;
    }
    let h = depths.len() / w;
    let reach = p.width * 0.5 + 0.5;
    let rows = colors.len() / w;
    let (y0, y1) = (a.y.min(b.y) - reach, a.y.max(b.y) + reach);
    for row in first(y0, top + rows).max(top)..first(y1, top + rows) {
        #[allow(clippy::cast_precision_loss)]
        let y = row as f64 + 0.5;
        // The part of the line within reach of this row.
        let (mut x0, mut x1) = (a.x.min(b.x), a.x.max(b.x));
        if dy.abs() > 1e-9 {
            let at = |y: f64| a.x + dx * ((y - a.y) / dy).clamp(0.0, 1.0);
            let (u, v) = (at(y - reach), at(y + reach));
            (x0, x1) = (u.min(v), u.max(v));
        }
        for x in first(x0 - reach, w)..first(x1 + reach, w) {
            #[allow(clippy::cast_precision_loss)]
            let q = (x as f64 + 0.5 - a.x, y - a.y);
            let t = if long > 0.0 {
                ((q.0 * dx + q.1 * dy) / (long * long)).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let off = (q.0 - dx * t).hypot(q.1 - dy * t);
            let mut strength = (reach - off).clamp(0.0, 1.0);
            if strength <= 0.0 {
                continue;
            }
            if !p.through {
                let near = a.near + (b.near - a.near) * t;
                let limit = near + lens.slack(near);
                let hidden = (row.saturating_sub(1)..(row + 2).min(h)).all(|r| {
                    (x.saturating_sub(1)..(x + 2).min(w)).all(|c| depths[r * w + c] > limit)
                });
                if hidden {
                    strength *= kept;
                }
            }
            let i = (row - top) * w + x;
            #[allow(clippy::cast_possible_truncation)]
            let over = p.color.gamma_multiply(strength as f32);
            colors[i] = colors[i].blend(over);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bodies::FaceMesh;
    use crate::camera::{SceneOrientation, ViewOrientation};

    const EDGE: Color32 = Color32::BLACK;

    fn view(perspective: bool) -> Camera {
        let scene = SceneOrientation::z_up();
        let mut camera = Camera::new_design(&scene, 1.0);
        camera.set_view_orientation(ViewOrientation::Top, &scene);
        if perspective {
            camera.camera_type = CameraType::Perspective;
        }
        camera
    }

    /// A square sheet of side 4 about (`x`, 0), with its height given at both ends of x, and
    /// its edges.
    fn sheet(out: &mut BodyMeshes, x: f64, z: [f64; 2]) {
        let body = out.faces.len();
        let p = |i: f64, j: f64| {
            let z = if i < 0.0 { z[0] } else { z[1] };
            Point3::new(x + i, j, z)
        };
        let c = [p(-2.0, -2.0), p(2.0, -2.0), p(2.0, 2.0), p(-2.0, 2.0)];
        out.faces.push(FaceMesh {
            body,
            face: 0,
            triangles: vec![[c[0], c[1], c[2]], [c[0], c[2], c[3]]],
            plane: None,
        });
        for k in 0..4 {
            out.edges.push(vec![c[k], c[(k + 1) % 4]]);
            out.edge_bodies.push(body);
            out.edge_ids.push(k);
        }
    }

    const COLORS: [[f32; 3]; 2] = [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]];

    struct Picture {
        pixels: Vec<Color32>,
        camera: Camera,
        rect: ViewRect,
    }

    impl Picture {
        fn at(&self, x: f64, y: f64, z: f64) -> Color32 {
            let [px, py] =
                viewport::project(&self.camera, self.rect, Point3::new(x, y, z)).expect("in view");
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            self.pixels[py as usize * self.rect.width as usize + px as usize]
        }
    }

    fn picture(meshes: &BodyMeshes, style: i32, perspective: bool, alpha: u8) -> Picture {
        let camera = view(perspective);
        let rect = ViewRect {
            width: 200.0,
            height: 200.0,
        };
        let look = Look {
            style: Style::of(style),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &move |b| Some((COLORS[b], if b == 0 { alpha } else { 255 })),
        };
        Picture {
            pixels: draw(meshes, &camera, rect, 1.0, &look),
            camera,
            rect,
        }
    }

    fn is(c: Color32, body: usize) -> bool {
        let v = [c.r(), c.b()];
        v[body] > 150 && v[1 - body] < 20 && c.a() == 255
    }

    #[test]
    fn faces_that_cross_hide_each_other_only_where_they_are_behind() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [-1.0, 1.0]);
        sheet(&mut m, 0.0, [1.0, -1.0]);
        for perspective in [false, true] {
            let p = picture(&m, 0, perspective, 255);
            assert!(is(p.at(1.0, 0.3, 0.5), 0), "{perspective}");
            assert!(is(p.at(-1.0, 0.3, 0.5), 1), "{perspective}");
        }
    }

    #[test]
    fn styles_show_faces_and_edges_as_named() {
        // The second sheet lies under most of the first: its left edge at x = -1 is behind
        // the first, its right one at x = 3 in sight.
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [1.0, 1.0]);
        sheet(&mut m, 1.0, [0.0, 0.0]);
        for perspective in [false, true] {
            let plain = picture(&m, 0, perspective, 255);
            let shows = |style: i32| {
                let p = picture(&m, style, perspective, 255);
                let face = is(p.at(-1.5, 0.7, 1.0), 0) && is(p.at(2.6, 0.7, 0.0), 1);
                // A line is where the picture differs from the one without edges, or from
                // nothing when no faces are drawn.
                let line = |x: f64, z: f64| {
                    // The pixels on both sides of the line's middle.
                    [-0.02, 0.02].iter().any(|d| {
                        let c = p.at(x + d, 0.7, z);
                        if face {
                            c != plain.at(x + d, 0.7, z)
                        } else {
                            c.a() > 0
                        }
                    })
                };
                (face, line(-2.0, 1.0) && line(3.0, 0.0), line(-1.0, 0.0))
            };
            assert_eq!(shows(0), (true, false, false), "{perspective}");
            assert_eq!(shows(1), (true, true, true), "{perspective}");
            assert_eq!(shows(2), (true, true, false), "{perspective}");
            assert_eq!(shows(3), (false, true, true), "{perspective}");
            assert_eq!(shows(4), (false, true, true), "{perspective}");
            assert_eq!(shows(5), (false, true, false), "{perspective}");
        }
    }

    #[test]
    #[ignore = "a measurement"]
    fn time_of_a_large_picture() {
        let mut m = BodyMeshes::default();
        for i in 0..100_000_u32 {
            let (x, y) = (
                f64::from(i % 400) * 0.02 - 4.0,
                f64::from(i / 400) * 0.03 - 4.0,
            );
            let p = |a: f64, b: f64| Point3::new(x + a, y + b, (x * 3.0).sin() + (y * 2.0).cos());
            m.faces.push(FaceMesh {
                body: 0,
                face: i as usize,
                triangles: vec![
                    [p(0.0, 0.0), p(0.02, 0.0), p(0.02, 0.03)],
                    [p(0.0, 0.0), p(0.02, 0.03), p(0.0, 0.03)],
                ],
                plane: None,
            });
        }
        let rect = ViewRect {
            width: 1900.0,
            height: 1000.0,
        };
        let look = Look {
            style: Style::of(2),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &|_| None,
        };
        for scale in [1.0, 2.0] {
            let start = std::time::Instant::now();
            let n = draw(&m, &view(false), rect, scale, &look).len();
            println!("{n} pixels in {:?}", start.elapsed());
        }
    }

    #[test]
    fn hidden_edges_are_dimmed() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [1.0, 1.0]);
        sheet(&mut m, 2.0, [0.0, 0.0]);
        let p = picture(&m, 4, false, 255);
        let (seen, behind) = (p.at(4.0, 0.7, 0.0).a(), p.at(0.0, 0.7, 0.0).a());
        assert!(behind > 0 && behind < seen, "{behind} {seen}");
    }

    #[test]
    fn a_clear_body_lets_what_is_behind_it_through() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [1.0, 1.0]);
        sheet(&mut m, 2.0, [0.0, 0.0]);
        let p = picture(&m, 0, false, 128);
        let c = p.at(1.0, 0.7, 1.0);
        assert!(c.r() > 60 && c.b() > 60 && c.a() == 255, "{c:?}");
        let alone = p.at(-1.0, 0.7, 1.0);
        assert!(alone.a() > 100 && alone.a() < 160, "{alone:?}");
    }

    #[test]
    fn faces_around_the_eye_are_cut_not_dropped() {
        // A floor that reaches behind the eye.
        let mut camera = view(true);
        let mut m = BodyMeshes::default();
        let far = camera.distance() * 4.0;
        let p = |x: f64, z: f64| Point3::new(x, -1.0, z);
        m.faces.push(FaceMesh {
            body: 0,
            face: 0,
            triangles: vec![[p(-50.0, -far), p(50.0, -far), p(0.0, far)]],
            plane: None,
        });
        camera.camera_type = CameraType::Perspective;
        let rect = ViewRect {
            width: 100.0,
            height: 100.0,
        };
        let look = Look {
            style: Style::of(0),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &|_| None,
        };
        let pixels = draw(&m, &camera, rect, 1.0, &look);
        assert!(pixels[99 * 100 + 50].a() == 255);
        assert_eq!(pixels[50].a(), 0);
    }
}
