//! The picture of the bodies: faces and edges drawn with a depth buffer, in the visual style
//! in use.
//!
//! The picture is made here rather than in the window system's own drawing so that the
//! viewport and its captures show the same thing. Faces hide what lies behind them, however
//! they cross. An edge is hidden where the face the pixel shows, carried on to the edge's own
//! place, is nearer than the edge; the faces it bounds pass through it and so never hide it.

use std::rc::Rc;

use cw_math::Point3;
use eframe::egui::{self, Color32};

use crate::bodies::BodyMeshes;
use crate::camera::{Camera, CameraType};
use crate::modeling::{edge_id, face_id};
use crate::viewport::{self, ViewRect};

/// Faces nearer to each other than this (cm) are drawn as lying in one place.
const SAME_PLACE: f64 = 1e-7;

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
    /// How much nearer its plane gets by a pixel along x and along y.
    slope: [f64; 2],
}

impl Tri {
    /// `None` for one seen edge-on.
    fn new(at: [Spot; 3], color: Color32) -> Option<Self> {
        let [a, b, c] = at;
        let det = (b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y);
        let x = ((b.near - a.near) * (c.y - a.y) - (c.near - a.near) * (b.y - a.y)) / det;
        let y = ((c.near - a.near) * (b.x - a.x) - (b.near - a.near) * (c.x - a.x)) / det;
        (x.is_finite() && y.is_finite()).then_some(Self {
            at,
            color,
            slope: [x, y],
        })
    }

    /// How near its plane is at a place of the picture.
    fn near(&self, x: f64, y: f64) -> f64 {
        let a = self.at[0];
        a.near + self.slope[0] * (x - a.x) + self.slope[1] * (y - a.y)
    }
}

/// A straight piece of an edge.
struct Piece {
    ends: [Spot; 2],
    color: Color32,
    width: f64,
    /// The share of its strength left where it is hidden.
    kept: f64,
}

/// Where the model's points go on the picture.
struct Lens {
    target: Point3,
    right: cw_math::Vector3,
    up: cw_math::Vector3,
    back: cw_math::Vector3,
    /// From the eye to the target.
    distance: f64,
    parallel: bool,
    /// The model's size of a pixel at the target.
    pixel: f64,
    middle: [f64; 2],
    /// The nearest depth that is drawn.
    front: f64,
}

impl Lens {
    fn new(camera: &Camera, rect: ViewRect, scale: f64) -> Self {
        let (right, up, back) = camera.basis();
        let distance = camera.distance();
        let pixel = viewport::pixel_size(camera, rect) / scale;
        Self {
            target: camera.target,
            right,
            up,
            back,
            distance,
            parallel: camera.camera_type == CameraType::Orthographic,
            pixel,
            middle: [rect.width * 0.5 * scale, rect.height * 0.5 * scale],
            front: distance * 1e-4,
        }
    }

    /// How far a point is from the eye, along the view.
    fn depth(&self, p: Point3) -> f64 {
        self.distance - self.target.vector_to(p).dot(self.back)
    }

    /// Where a point in front of the eye goes. In a parallel view its nearness counts from
    /// the target, which keeps its digits however far the eye is.
    fn spot(&self, p: Point3) -> Spot {
        let d = self.target.vector_to(p);
        let towards = d.dot(self.back);
        let (near, k) = if self.parallel {
            (towards, 1.0)
        } else {
            let depth = self.distance - towards;
            (1.0 / depth, self.distance / depth)
        };
        Spot {
            x: self.middle[0] + d.dot(self.right) * k / self.pixel,
            y: self.middle[1] - d.dot(self.up) * k / self.pixel,
            near,
        }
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

    /// Whether a face at `near` is in front of one at `other` by more than the modelling
    /// tolerance, which is far above rounding and the same however the view is and the faces
    /// are cut.
    fn in_front(&self, near: f64, other: f64) -> bool {
        // The gap itself: in a perspective view nearness is one over the distance.
        let gap = if self.parallel || other <= 0.0 {
            near - other
        } else {
            1.0 / other - 1.0 / near
        };
        gap > SAME_PLACE
    }

    /// The nearness two spots may differ by and still count as the same place: half a pixel's
    /// size in the model, at that depth.
    fn slack(&self, near: f64) -> f64 {
        if self.parallel {
            self.pixel * 0.5
        } else {
            0.5 * self.pixel / self.distance * near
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
    let side = |v: f64| (v * scale).round().clamp(1.0, 32_768.0).max(1.0) as usize;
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
    /// The picture, in parts no larger than a texture may be: each with its place, in
    /// shares of the whole.
    parts: Vec<(egui::TextureHandle, egui::Rect)>,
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
            let most = painter.ctx().input(|i| i.max_texture_side).max(64);
            let parts = tiles(size, most)
                .into_iter()
                .map(|[x, y, w, h]| {
                    let rows = (y..y + h).map(|r| r * size[0] + x);
                    let pixels = rows.flat_map(|i| image[i..i + w].iter().copied()).collect();
                    let tile = egui::ColorImage::new([w, h], pixels);
                    let options = egui::TextureOptions::NEAREST;
                    let texture = painter.ctx().load_texture("bodies", tile, options);
                    #[allow(clippy::cast_precision_loss)]
                    let share = |i: usize, n: usize| i as f32 / n as f32;
                    let place = egui::Rect::from_min_max(
                        egui::pos2(share(x, size[0]), share(y, size[1])),
                        egui::pos2(share(x + w, size[0]), share(y + h, size[1])),
                    );
                    (texture, place)
                })
                .collect();
            let kept = Kept {
                slot,
                key,
                meshes: Rc::clone(meshes),
                parts,
            };
            match at {
                Some(i) => self.0[i] = kept,
                None => self.0.push(kept),
            }
        }
        if let Some(k) = self.0.iter().find(|k| k.slot == slot) {
            let whole = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
            for (texture, place) in &k.parts {
                let at = |p: egui::Pos2| area.min + p.to_vec2() * area.size();
                let place = egui::Rect::from_min_max(at(place.min), at(place.max));
                painter.image(texture.id(), place, whole, Color32::WHITE);
            }
        }
    }
}

/// Divides a picture into parts at most `most` pixels wide and high: x, y, width, height.
fn tiles([w, h]: [usize; 2], most: usize) -> Vec<[usize; 4]> {
    let mut out = Vec::new();
    for y in (0..h).step_by(most) {
        for x in (0..w).step_by(most) {
            out.push([x, y, most.min(w - x), most.min(h - y)]);
        }
    }
    out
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
    let [_, h] = size(rect, scale);
    draw_rows(meshes, camera, rect, scale, look, 0..h)
}

/// The given rows of the picture [`draw`] makes.
#[must_use]
pub fn draw_rows(
    meshes: &BodyMeshes,
    camera: &Camera,
    rect: ViewRect,
    scale: f64,
    look: &Look,
    part: std::ops::Range<usize>,
) -> Vec<Color32> {
    let ([w, _], h) = (size(rect, scale), part.len());
    if h == 0 {
        return Vec::new();
    }
    let lens = Lens::new(camera, rect, scale);
    let (mut solid, mut clear) = if look.style.faces || look.style.hides {
        triangles(meshes, &lens, look)
    } else {
        (Vec::new(), Vec::new())
    };
    // Where the picture shows no faces they still hide the edges behind them, clear bodies'
    // too.
    if !look.style.faces {
        solid.append(&mut clear);
    }
    let pieces = pieces(meshes, &lens, scale, look);
    let mut colors = vec![Color32::TRANSPARENT; w * h];
    let mut depths = vec![f64::NEG_INFINITY; w * h];
    // The opaque face each pixel shows.
    let mut shown = vec![u32::MAX; w * h];
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get().min(16));
    let rows = h.div_ceil(threads).max(16);
    let faces = look.style.faces;
    let fill = |top: usize, c: &mut [Color32], d: &mut [f64], f: &mut [u32]| {
        for (n, t) in solid.iter().enumerate() {
            #[allow(clippy::cast_possible_truncation)]
            let n = n as u32;
            cover(t, w, top, d.len() / w, &mut |i, near| {
                // Of faces in one place the first stays, whatever the last digits say.
                if lens.in_front(near, d[i]) {
                    (d[i], f[i]) = (near, n);
                    if faces {
                        c[i] = t.color;
                    }
                }
            });
        }
        // Clear faces are laid over each other pixel by pixel from the farthest. A few rows
        // are done at a time, so that many layers never lie in memory for all pixels.
        const STRIP: usize = 8;
        let height = d.len() / w;
        let mut layers: Vec<(u32, u32, f64)> = Vec::new();
        for y in (0..if clear.is_empty() { 0 } else { height }).step_by(STRIP) {
            layers.clear();
            let first = y * w;
            for (n, t) in clear.iter().enumerate() {
                cover(t, w, top + y, STRIP.min(height - y), &mut |i, near| {
                    if lens.in_front(near, d[first + i]) {
                        #[allow(clippy::cast_possible_truncation)]
                        layers.push((i as u32, n as u32, near));
                    }
                });
            }
            layers.sort_by(|a, b| {
                (a.0.cmp(&b.0))
                    .then(a.2.total_cmp(&b.2))
                    .then(b.1.cmp(&a.1))
            });
            // Clear faces in one place, that of the farthest of them, keep their order.
            let mut from = 0;
            while from < layers.len() {
                let far = layers[from];
                let mut to = from + 1;
                while to < layers.len()
                    && layers[to].0 == far.0
                    && !lens.in_front(layers[to].2, far.2)
                {
                    to += 1;
                }
                layers[from..to].sort_by_key(|l| std::cmp::Reverse(l.1));
                from = to;
            }
            for &(i, n, _) in &layers {
                let i = first + i as usize;
                c[i] = c[i].blend(clear[n as usize].color);
            }
        }
    };
    std::thread::scope(|s| {
        let bands = colors
            .chunks_mut(rows * w)
            .zip(depths.chunks_mut(rows * w))
            .zip(shown.chunks_mut(rows * w));
        for (k, ((c, d), f)) in bands.enumerate() {
            let fill = &fill;
            s.spawn(move || fill(part.start + k * rows, c, d, f));
        }
    });
    let hidden = |x: usize, y: usize, at: Spot| {
        let Some(t) = solid.get(shown[(y - part.start) * w + x] as usize) else {
            return false;
        };
        // A quarter of a pixel forgives the rounding of places on steep faces.
        let steep = (t.slope[0].abs() + t.slope[1].abs()) * 0.25;
        t.near(at.x, at.y) > at.near + lens.slack(at.near) + steep
    };
    std::thread::scope(|s| {
        for (k, c) in colors.chunks_mut(rows * w).enumerate() {
            let (pieces, hidden) = (&pieces, &hidden);
            s.spawn(move || {
                for p in pieces {
                    line(p, w, part.start + k * rows, c, hidden);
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
            let spots: Vec<Spot> = lens.clipped(t).into_iter().map(|p| lens.spot(p)).collect();
            for k in 1..spots.len().saturating_sub(1) {
                let Some(tri) = Tri::new([spots[0], spots[k], spots[k + 1]], color) else {
                    continue;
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
fn pieces(meshes: &BodyMeshes, lens: &Lens, scale: f64, look: &Look) -> Vec<Piece> {
    use crate::theme::highlight;
    let (mut plain, mut marked) = (Vec::new(), Vec::new());
    for (i, polyline) in meshes.edges.iter().enumerate() {
        let id = edge_id(meshes.edge_bodies[i], meshes.edge_ids[i]);
        // A selected edge shows through dimmed; one under the pointer only as its style does.
        let dimmed = 1.0 - f64::from(look.dimming.clamp(0, 100)) / 100.0;
        let plain_kept = match (look.style.hides, look.style.hidden) {
            (false, _) => 1.0,
            (true, true) => dimmed,
            (true, false) => 0.0,
        };
        let (mark, kept) = if look.selected.contains(&id) {
            (Some(highlight::SELECTED_EDGE), dimmed.max(plain_kept))
        } else if look.hovered == Some(id.as_str()) {
            (Some(highlight::HOVER_EDGE), plain_kept)
        } else {
            (None, plain_kept)
        };
        if mark.is_none() && !look.style.edges {
            continue;
        }
        for q in polyline.windows(2) {
            let Some([a, b]) = lens.clipped_line(q[0], q[1]) else {
                continue;
            };
            let piece = Piece {
                ends: [lens.spot(a), lens.spot(b)],
                color: mark.unwrap_or(look.edge),
                width: if mark.is_some() { 2.0 } else { 1.0 } * scale,
                kept,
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
            let near = t.near(x as f64 + 0.5, y);
            put((row - top) * w + x, near);
        }
    }
}

/// Draws a piece of an edge over the rows of `colors` that start at row `top`, its sides
/// smoothed, weaker where `hidden` says a pixel does not show that place of it.
fn line(
    p: &Piece,
    w: usize,
    top: usize,
    colors: &mut [Color32],
    hidden: &(dyn Fn(usize, usize, Spot) -> bool + Sync),
) {
    let [a, b] = p.ends;
    let (dx, dy) = (b.x - a.x, b.y - a.y);
    let long = dx.hypot(dy);
    if !long.is_finite() {
        return;
    }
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
            if p.kept < 1.0 {
                let at = Spot {
                    x: a.x + dx * t,
                    y: a.y + dy * t,
                    near: a.near + (b.near - a.near) * t,
                };
                if hidden(x, row, at) {
                    strength *= p.kept;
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
    fn rows_drawn_by_themselves_are_those_of_the_picture() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [1.0, 1.0]);
        sheet(&mut m, 1.0, [0.0, 0.5]);
        let camera = view(true);
        let rect = ViewRect {
            width: 200.0,
            height: 200.0,
        };
        let look = Look {
            style: Style::of(1),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &|b| Some((COLORS[b], 128)),
        };
        let whole = draw(&m, &camera, rect, 1.0, &look);
        let mut parts = Vec::new();
        for start in (0..200).step_by(7) {
            let part = start..(start + 7).min(200);
            parts.extend(draw_rows(&m, &camera, rect, 1.0, &look, part));
        }
        assert!(whole == parts);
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

    #[test]
    fn a_wall_seen_almost_edge_on_hides_what_is_behind_it() {
        // A wall that leans away over two pixels, and an edge right behind it.
        let mut m = BodyMeshes::default();
        let pixel = viewport::pixel_size(
            &view(false),
            ViewRect {
                width: 200.0,
                height: 200.0,
            },
        );
        for x in [0.0, 0.31, 0.77] {
            m.faces.clear();
            let p = |i: f64, y: f64, z: f64| Point3::new((x + i) * pixel, y, z);
            let c = [
                p(-1.0, -2.0, 0.0),
                p(1.0, -2.0, 3.0),
                p(1.0, 2.0, 3.0),
                p(-1.0, 2.0, 0.0),
            ];
            m.faces.push(FaceMesh {
                body: 0,
                face: 0,
                triangles: vec![[c[0], c[1], c[2]], [c[0], c[2], c[3]]],
                plane: None,
            });
            m.edges = vec![vec![p(0.0, -1.0, -4.0), p(0.0, 1.0, -4.0)]];
            m.edge_bodies = vec![1];
            m.edge_ids = vec![0];
            let with = picture(&m, 2, false, 255).pixels;
            // Only the pixels beside the wall may show it, faintly.
            let dark = with.iter().filter(|c| c.a() == 255 && c.r() < 60).count();
            assert_eq!(dark, 0, "{x}");
            // Its own edges stay in sight.
            m.edges = vec![vec![c[0], c[3]], vec![c[1], c[2]]];
            m.edge_bodies = vec![0, 0];
            m.edge_ids = vec![0, 1];
            let own = picture(&m, 2, false, 255).pixels;
            let lines = own.iter().filter(|c| c.r() < 150 && c.a() > 60).count();
            assert!(lines > 60, "{x}: {lines}");
        }
    }

    #[test]
    fn faces_in_one_place_do_not_mix() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [0.3, 1.1]);
        sheet(&mut m, 0.0, [0.3, 1.1]);
        // The second one cut along the other diagonal.
        let t = &mut m.faces[1].triangles;
        let (a, b, c, d) = (t[0][0], t[0][1], t[0][2], t[1][2]);
        *t = vec![[b, c, d], [b, d, a]];
        for perspective in [false, true] {
            let p = picture(&m, 0, perspective, 255);
            assert!(p.pixels.iter().all(|c| c.b() == 0), "{perspective}");
        }
    }

    #[test]
    fn a_face_nearer_by_little_is_in_front() {
        for gap in [1e-5, 2e-7] {
            let mut m = BodyMeshes::default();
            sheet(&mut m, 0.0, [0.0, 0.0]);
            sheet(&mut m, 0.0, [gap, gap]);
            for perspective in [false, true] {
                let p = picture(&m, 0, perspective, 255);
                assert!(p.pixels.iter().all(|c| c.r() == 0), "{gap} {perspective}");
            }
        }
    }

    #[test]
    fn a_clear_face_in_the_place_of_an_opaque_one_does_not_speckle() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [0.3, 1.1]);
        sheet(&mut m, 0.0, [0.3, 1.1]);
        let t = &mut m.faces[0].triangles;
        let (a, b, c, d) = (t[0][0], t[0][1], t[0][2], t[1][2]);
        *t = vec![[b, c, d], [b, d, a]];
        for perspective in [false, true] {
            // The first sheet is clear, the second opaque.
            let p = picture(&m, 0, perspective, 128);
            assert!(p.pixels.iter().all(|c| c.r() == 0), "{perspective}");
        }
    }

    #[test]
    fn faces_right_before_the_eye_keep_their_order() {
        let mut camera = view(true);
        camera.eye = Point3::new(0.0, 0.0, 0.001);
        camera.target = Point3::new(0.0, 0.0, 0.0);
        let rect = ViewRect {
            width: 100.0,
            height: 100.0,
        };
        let mut m = BodyMeshes::default();
        for depth in [3.5e-7, 2e-7] {
            sheet(&mut m, 0.0, [0.0, 0.0]);
            for p in m.faces.last_mut().unwrap().triangles.iter_mut().flatten() {
                *p = Point3::new(p.x * 2.5e-4, p.y * 2.5e-4, 0.001 - depth);
            }
        }
        let look = Look {
            style: Style::of(0),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &|b| Some((COLORS[b], 255)),
        };
        let pixels = draw(&m, &camera, rect, 1.0, &look);
        assert!(is(pixels[50 * 100 + 50], 1), "{:?}", pixels[50 * 100 + 50]);
    }

    #[test]
    fn faces_in_one_place_look_the_same_however_they_are_cut() {
        // Seen from (3, 0, 4), two copies of a slanted quad cut along either diagonal.
        let mut camera = Camera::create();
        camera.eye = Point3::new(3.0, 0.0, 4.0);
        camera.target = Point3::new(0.0, 0.0, 0.0);
        camera.set_extents(100.0, 100.0).unwrap();
        let q = [(-7.0, -30.0), (11.0, -30.0), (13.0, 30.0), (-5.0, 30.0)]
            .map(|(t, y)| Point3::new(4.0 * t, y, -3.0 * t));
        let mut m = BodyMeshes::default();
        for (body, triangles) in [
            vec![[q[0], q[1], q[2]], [q[0], q[2], q[3]]],
            vec![[q[1], q[2], q[3]], [q[1], q[3], q[0]]],
        ]
        .into_iter()
        .enumerate()
        {
            m.faces.push(FaceMesh {
                body,
                face: 0,
                triangles,
                plane: None,
            });
        }
        let rect = ViewRect {
            width: 200.0,
            height: 200.0,
        };
        let look = Look {
            style: Style::of(0),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &|b| Some((COLORS[b], 255)),
        };
        let pixels = draw(&m, &camera, rect, 1.0, &look);
        assert!(pixels.iter().any(|c| c.r() > 0) && pixels.iter().all(|c| c.b() == 0));
    }

    #[test]
    fn faces_apart_by_next_to_nothing_keep_their_order_at_any_zoom() {
        let rect = ViewRect {
            width: 200.0,
            height: 200.0,
        };
        // Colours: the first body red, the others blue; clear or not.
        let draw_at = |heights: &[f64], wide: f64, alpha: [u8; 3]| {
            let mut m = BodyMeshes::default();
            for z in heights {
                sheet(&mut m, 0.0, [*z, *z]);
            }
            for p in m
                .faces
                .iter_mut()
                .flat_map(|f| f.triangles.iter_mut().flatten())
            {
                (p.x, p.y) = (p.x * 1000.0, p.y * 1000.0);
            }
            let mut camera = view(false);
            camera.set_extents(wide, wide).unwrap();
            let look = Look {
                style: Style::of(0),
                selected: &[],
                hovered: None,
                edge: EDGE,
                dimming: 50,
                color: &|b| Some((COLORS[b.min(1)], alpha[b])),
            };
            draw(&m, &camera, rect, 1.0, &look)[100 * 200 + 100]
        };
        for wide in [100.0, 10_000.0] {
            // A clear red sheet ten nanometres over a blue one, then opaque ones.
            let c = draw_at(&[1e-6, 0.0], wide, [128, 255, 255]);
            assert!(c.r() > 60, "{wide}: {c:?}");
            assert!(is(draw_at(&[1e-6, 0.0], wide, [255; 3]), 0), "{wide}");
            assert!(is(draw_at(&[0.0, 1e-6], wide, [255; 3]), 1), "{wide}");
            // Three clear layers, the red one farthest or nearest.
            let far = draw_at(&[0.0, 0.7e-7, 1.4e-7], wide, [128; 3]);
            let near = draw_at(&[1.4e-7, 0.7e-7, 0.0], wide, [128; 3]);
            assert!(near.r() > far.r(), "{wide}: {near:?} {far:?}");
        }
    }

    #[test]
    fn clear_faces_that_cross_change_order_at_the_crossing() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [-1.0, 1.0]);
        sheet(&mut m, 0.0, [1.0, -1.0]);
        let camera = view(false);
        let rect = ViewRect {
            width: 200.0,
            height: 200.0,
        };
        let look = Look {
            style: Style::of(0),
            selected: &[],
            hovered: None,
            edge: EDGE,
            dimming: 50,
            color: &|b| Some((COLORS[b], 128)),
        };
        let p = Picture {
            pixels: draw(&m, &camera, rect, 1.0, &look),
            camera,
            rect,
        };
        for y in [-1.5, 0.3, 1.5] {
            let (right, left) = (p.at(1.0, y, 0.5), p.at(-1.0, y, 0.5));
            assert!(right.r() > right.b() && left.b() > left.r(), "{y}");
        }
    }

    #[test]
    fn pictures_are_cut_to_the_size_a_texture_may_have() {
        assert_eq!(tiles([100, 50], 8192), [[0, 0, 100, 50]]);
        assert_eq!(
            tiles([9000, 8193], 8192),
            [
                [0, 0, 8192, 8192],
                [8192, 0, 808, 8192],
                [0, 8192, 8192, 1],
                [8192, 8192, 808, 1]
            ]
        );
        let odd = ViewRect {
            width: f64::NAN,
            height: 10.0,
        };
        assert_eq!(size(odd, 1.0), [1, 10]);
    }

    #[test]
    fn an_edge_under_the_pointer_stays_behind_faces() {
        let mut m = BodyMeshes::default();
        sheet(&mut m, 0.0, [1.0, 1.0]);
        sheet(&mut m, 0.0, [0.0, 0.0]);
        let camera = view(false);
        let rect = ViewRect {
            width: 200.0,
            height: 200.0,
        };
        let id = edge_id(1, 0);
        let shows = |selected: &[String], hovered: Option<&str>| {
            // Moved to the middle, well behind the first sheet.
            let mut m = BodyMeshes {
                faces: m.faces.clone(),
                ..BodyMeshes::default()
            };
            m.edges = vec![vec![
                Point3::new(0.0, -1.0, 0.0),
                Point3::new(0.0, 1.0, 0.0),
            ]];
            m.edge_bodies = vec![1];
            m.edge_ids = vec![0];
            let look = Look {
                style: Style::of(2),
                selected,
                hovered,
                edge: EDGE,
                dimming: 50,
                color: &|b| Some((COLORS[b], 255)),
            };
            let pixels = draw(&m, &camera, rect, 1.0, &look);
            pixels.iter().any(|c| c.a() == 255 && !is(*c, 0))
        };
        assert!(!shows(&[], None));
        assert!(!shows(&[], Some(&id)));
        assert!(shows(std::slice::from_ref(&id), None));
    }
}
