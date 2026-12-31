//! Offscreen capture of the design viewport for local MCP requests.
//! Use the displayed meshes, paint order and shading. Direction changes
//! affect only the camera copy owned by the capture.

use crate::bodies::BodyMeshes;
use crate::camera::{Camera, SceneOrientation, ViewOrientation};
use crate::viewport::ViewRect;
use cw_ai_automation::screenshot::GraphicsView;
use eframe::egui::{self, Color32, Pos2};
use std::rc::Rc;

pub(crate) struct Capture {
    pub graphics: crate::custom_graphics::GraphicsInstances,
    pub overlay: Option<crate::canvas::Overlay>,
    pub meshes: Rc<BodyMeshes>,
    pub scene: SceneOrientation,
    pub original: Camera,
    pub camera: Camera,
    pub rect: ViewRect,
    pub selected: Vec<String>,
    pub background: Color32,
    pub edge: Color32,
    pub style: crate::scene::Style,
    pub dimming: i32,
    pub colors: Vec<Option<([f32; 3], u8)>>,
}

impl GraphicsView for Capture {
    fn camera_direction(&self) -> Option<String> {
        Some("current".into())
    }
    fn set_camera_direction(&mut self, direction: &str) -> bool {
        use ViewOrientation::*;
        let view = match direction {
            "current" => {
                self.camera = self.original;
                return true;
            }
            "front" => Front,
            "back" => Back,
            "top" => Top,
            "bottom" => Bottom,
            "left" => Left,
            "right" => Right,
            "iso-top-left" => IsoTopLeft,
            "iso-top-right" => IsoTopRight,
            "iso-bottom-left" => IsoBottomLeft,
            "iso-bottom-right" => IsoBottomRight,
            _ => return false,
        };
        self.camera.set_view_orientation(view, &self.scene);
        true
    }
    fn canvas_size(&self) -> (u32, u32) {
        (
            self.rect.width.round() as u32,
            self.rect.height.round() as u32,
        )
    }
    fn capture(&mut self, width: u32, height: u32, aa: bool, transparent: bool) -> Vec<u8> {
        self.prepare(width, height, aa, transparent)
            .map_or_else(Vec::new, |p| p.draw())
    }
}

/// A capture with all it needs, to draw away from the window.
pub(crate) struct Prepared {
    size: (u32, u32),
    /// Pixels drawn for one of the image along a side.
    scale: usize,
    clear: Color32,
    meshes: BodyMeshes,
    camera: Camera,
    rect: ViewRect,
    selected: Vec<String>,
    edge: Color32,
    style: crate::scene::Style,
    dimming: i32,
    colors: Vec<Option<([f32; 3], u8)>>,
    /// What is drawn over the bodies, and the letters it uses.
    over: Vec<egui::ClippedPrimitive>,
    atlas: Option<egui::ColorImage>,
}

impl Capture {
    /// Gets a capture of `width` by `height` pixels ready; none for a size out of range.
    pub(crate) fn prepare(
        &self,
        width: u32,
        height: u32,
        aa: bool,
        transparent: bool,
    ) -> Option<Prepared> {
        if !(1..=4096).contains(&width) || !(1..=4096).contains(&height) {
            return None;
        }
        let rect = ViewRect {
            width: f64::from(width),
            height: f64::from(height),
        };
        let ctx = egui::Context::default();
        let screen = egui::Rect::from_min_size(Pos2::ZERO, egui::vec2(width as f32, height as f32));
        let input = egui::RawInput {
            screen_rect: Some(screen),
            ..Default::default()
        };
        ctx.tessellation_options_mut(|o| o.feathering = false);
        let mut frame = ctx.run_ui(input, |ui| {
            self.graphics
                .paint(ui.painter(), &self.camera, rect, Pos2::ZERO, self.edge);
            if let Some(overlay) = &self.overlay {
                overlay.paint(
                    ui.painter(),
                    &self.camera,
                    rect,
                    Pos2::ZERO,
                    &self.selected,
                    None,
                    self.edge,
                );
            }
        });
        // Text samples the font atlas directly. No GPU uploads are needed.
        frame.textures_delta.clear();
        let over = ctx.tessellate(frame.shapes, frame.pixels_per_point);
        let letters = over.iter().any(|c| match &c.primitive {
            egui::epaint::Primitive::Mesh(m) => {
                m.vertices.iter().any(|v| v.uv != egui::epaint::WHITE_UV)
            }
            _ => false,
        });
        Some(Prepared {
            size: (width, height),
            // Supersample the opaque body triangles and strokes. Averaging premultiplied
            // samples keeps the transparent silhouette clean.
            scale: if aa { 2 } else { 1 },
            clear: if transparent {
                Color32::TRANSPARENT
            } else {
                self.background
            },
            meshes: BodyMeshes::clone(&self.meshes),
            camera: self.camera,
            rect,
            selected: self.selected.clone(),
            edge: self.edge,
            style: self.style,
            dimming: self.dimming,
            colors: self.colors.clone(),
            atlas: letters.then(|| ctx.fonts(|f| f.image())),
            over,
        })
    }
}

impl Prepared {
    /// The image as rows of RGBA from the top. It is drawn some rows at a time, so that a
    /// large one never lies in memory at its full fineness.
    pub(crate) fn draw(&self) -> Vec<u8> {
        const ROWS: usize = 256;
        let (width, height) = (self.size.0 as usize, self.size.1 as usize);
        let (scale, w) = (self.scale, width * self.scale);
        let look = crate::scene::Look {
            style: self.style,
            selected: &self.selected,
            hovered: None,
            edge: self.edge,
            dimming: self.dimming,
            color: &|i| self.colors.get(i).copied().flatten(),
        };
        let mut result = Vec::with_capacity(width * height * 4);
        for top in (0..height).step_by(ROWS) {
            let part = top * scale..height.min(top + ROWS) * scale;
            let fine = scale as f64;
            let first = part.start as f32;
            let mut pixels = crate::scene::draw_rows(
                &self.meshes,
                &self.camera,
                self.rect,
                fine,
                &look,
                part.clone(),
            );
            for p in &mut pixels {
                *p = self.clear.blend(*p);
            }
            for clipped in &self.over {
                let egui::epaint::Primitive::Mesh(mesh) = &clipped.primitive else {
                    continue;
                };
                for ids in mesh.indices.as_chunks::<3>().0 {
                    let v = ids.map(|i| mesh.vertices[i as usize]);
                    let points = v.map(|p| p.pos * scale as f32 - egui::vec2(0.0, first));
                    let lettered = v.iter().any(|p| p.uv != egui::epaint::WHITE_UV);
                    let texture = self.atlas.as_ref().filter(|_| lettered);
                    fill(&mut pixels, w, points, v, texture);
                }
            }
            for y in (0..part.len()).step_by(scale) {
                for x in (0..w).step_by(scale) {
                    let i = y * w + x;
                    let color = if scale == 2 {
                        let mut sums = [0_u16; 4];
                        for index in [i, i + 1, i + w, i + w + 1] {
                            for (sum, v) in sums.iter_mut().zip(pixels[index].to_array()) {
                                *sum += u16::from(v);
                            }
                        }
                        let [r, g, b, a] = sums.map(|v| ((v + 2) / 4) as u8);
                        Color32::from_rgba_premultiplied(r, g, b, a)
                    } else {
                        pixels[i]
                    };
                    result.extend(color.to_srgba_unmultiplied());
                }
            }
        }
        result
    }
}

// Intersect each pixel-center scan line with the two crossing sides.
// Half-open intervals let adjacent triangles share their common boundary.
fn fill(
    pixels: &mut [Color32],
    width: usize,
    points: [Pos2; 3],
    vertices: [egui::epaint::Vertex; 3],
    texture: Option<&egui::ColorImage>,
) {
    if points.iter().any(|p| !p.is_finite()) {
        return;
    }
    let mut p = points;
    p.sort_by(|a, b| a.y.total_cmp(&b.y));
    let [a, b, c] = p;
    let start = |v: f32| (v - 0.5).ceil() as usize;
    let height = pixels.len() / width;
    for row in start(a.y)..start(c.y).min(height) {
        let y = row as f32 + 0.5;
        let intersect = |u: Pos2, v: Pos2| u.x + (v.x - u.x) * ((y - u.y) / (v.y - u.y));
        let left = intersect(a, c);
        let right = if y < b.y {
            intersect(a, b)
        } else {
            intersect(b, c)
        };
        let lo = start(left.min(right)).min(width);
        let hi = start(left.max(right)).min(width);
        let span = &mut pixels[row * width + lo..row * width + hi];
        let color = vertices[0].color;
        if texture.is_none() && vertices.iter().all(|v| v.color == color) {
            if color.a() == 255 {
                span.fill(color)
            } else {
                for pixel in span {
                    *pixel = pixel.blend(color)
                }
            }
            continue;
        }
        let [o, u, v] = points;
        let cross = |a: egui::Vec2, b: egui::Vec2| a.x * b.y - a.y * b.x;
        let det = cross(u - o, v - o);
        if det == 0. {
            continue;
        }
        for (i, pixel) in span.iter_mut().enumerate() {
            let d = egui::pos2((lo + i) as f32 + 0.5, y) - o;
            let f = cross(d, v - o) / det;
            let g = cross(u - o, d) / det;
            let weights = [1. - f - g, f, g];
            let mix =
                |values: [f32; 3]| weights.iter().zip(values).map(|(w, v)| w * v).sum::<f32>();
            let alpha = texture.map_or(1., |atlas| {
                let [width, height] = atlas.resolution();
                let x = (mix(vertices.map(|v| v.uv.x)) * width as f32) as usize;
                let y = (mix(vertices.map(|v| v.uv.y)) * height as f32) as usize;
                f32::from(atlas.pixels()[y.min(height - 1) * width + x.min(width - 1)].a()) / 255.
            });
            let [r, g, b, a] = [0, 1, 2, 3]
                .map(|k| (mix(vertices.map(|v| f32::from(v.color[k]))) * alpha).round() as u8);
            *pixel = pixel.blend(Color32::from_rgba_premultiplied(r, g, b, a));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::bodies::FaceMesh;
    use cw_math::Point3;
    #[test]
    fn capture_restores_the_camera_and_respects_background_and_size() {
        let scene = SceneOrientation::z_up();
        let camera = Camera::new_design(&scene, 1.);
        let meshes = BodyMeshes {
            faces: vec![FaceMesh {
                body: 0,
                face: 0,
                triangles: vec![[
                    Point3::new(-3., -3., 0.),
                    Point3::new(3., -3., 0.),
                    Point3::new(0., 3., 0.),
                ]],
                plane: None,
            }],
            ..Default::default()
        };
        let mut view = Capture {
            graphics: Default::default(),
            overlay: None,
            meshes: Rc::new(meshes),
            scene,
            original: camera,
            camera,
            rect: ViewRect {
                width: 96.,
                height: 96.,
            },
            selected: vec![],
            background: Color32::WHITE,
            edge: Color32::BLACK,
            style: crate::scene::Style::of(2),
            dimming: 50,
            colors: vec![],
        };
        assert!(view.set_camera_direction("top"));
        let image = view.capture(96, 96, true, true);
        assert_eq!(image.len(), 96 * 96 * 4);
        assert_eq!(image[3], 0);
        assert_eq!(image[(48 * 96 + 48) * 4 + 3], 255);
        assert_eq!(&view.capture(96, 96, false, false)[..4], &[255; 4]);
        let mut docs = crate::documents::Documents::new();
        docs.add(cw_design::Design::new_parametric());
        let doc = docs.active_mut().unwrap();
        let root = doc.design().root_component_key();
        let tree = doc.custom_graphics(root).unwrap();
        let group = tree.add();
        tree.add_text(
            group,
            Some("A"),
            Some("Sans"),
            4.,
            cw_math::Matrix4::IDENTITY,
        )
        .unwrap();
        view.meshes = Rc::new(BodyMeshes::default());
        view.graphics = doc.graphics_instances();
        let text = view.capture(96, 96, true, true);
        assert!(text.as_chunks::<4>().0.iter().any(|pixel| pixel[3] > 0));
        view.graphics = Default::default();
        assert!(doc.custom_graphics(root).is_ok());
        assert!(view.capture(96, 96, true, true).iter().all(|&c| c == 0));
        view.set_camera_direction("current");
        let args = serde_json::json!({"direction":"iso-top-left"});
        let png = cw_ai_automation::screenshot::run(&args, Some(&mut view));
        assert!(png["base64Data"].as_str().unwrap().starts_with("iVBOR"));
        assert_eq!(view.camera, camera);
    }
}
