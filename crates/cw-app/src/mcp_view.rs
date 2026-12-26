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
    pub meshes: Rc<BodyMeshes>,
    pub scene: SceneOrientation,
    pub original: Camera,
    pub camera: Camera,
    pub rect: ViewRect,
    pub selected: Vec<String>,
    pub background: Color32,
    pub edge: Color32,
    pub colors: Vec<Option<[f32; 3]>>,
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
        if !(1..=4096).contains(&width) || !(1..=4096).contains(&height) {
            return Vec::new();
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
        let mut frame = ctx.run_ui(input, |ui| {
            crate::modeling::paint_bodies(
                ui.painter(),
                &self.meshes,
                &self.camera,
                rect,
                Pos2::ZERO,
                &self.selected,
                None,
                self.edge,
                &|i| self.colors.get(i).copied().flatten(),
            );
        });
        // Body painting uses only vertex colors, with no texture uploads.
        frame.textures_delta.clear();
        // Supersample the opaque body triangles and strokes. Averaging
        // premultiplied samples keeps the transparent silhouette clean.
        let scale = if aa { 2 } else { 1 };
        let w = width as usize * scale;
        let h = height as usize * scale;
        let clear = if transparent {
            Color32::TRANSPARENT
        } else {
            self.background
        };
        let mut pixels = vec![clear; w * h];
        for clipped in frame.shapes {
            match clipped.shape {
                egui::Shape::Mesh(mesh) => {
                    for ids in mesh.indices.chunks_exact(3) {
                        let v = [ids[0], ids[1], ids[2]].map(|i| mesh.vertices[i as usize]);
                        let points = v.map(|p| p.pos * scale as f32);
                        fill(&mut pixels, w, points, v[0].color);
                    }
                }
                egui::Shape::Path(path) => {
                    let egui::epaint::ColorMode::Solid(color) = path.stroke.color else {
                        continue;
                    };
                    for pair in path.points.windows(2) {
                        let a = pair[0] * scale as f32;
                        let b = pair[1] * scale as f32;
                        let n =
                            (b - a).normalized().rot90() * (path.stroke.width * scale as f32 * 0.5);
                        fill(&mut pixels, w, [a + n, a - n, b + n], color);
                        fill(&mut pixels, w, [b + n, a - n, b - n], color);
                    }
                }
                _ => {}
            }
        }
        let mut result = Vec::with_capacity(width as usize * height as usize * 4);
        for y in (0..h).step_by(scale) {
            for x in (0..w).step_by(scale) {
                let i = y * w + x;
                let color = if aa {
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
        result
    }
}

// Intersect each pixel-center scan line with the two crossing sides.
// Half-open intervals let adjacent triangles share their common boundary.
fn fill(pixels: &mut [Color32], width: usize, points: [Pos2; 3], color: Color32) {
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
        pixels[row * width + lo..row * width + hi].fill(color);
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
            colors: vec![],
        };
        assert!(view.set_camera_direction("top"));
        let image = view.capture(96, 96, true, true);
        assert_eq!(image.len(), 96 * 96 * 4);
        assert_eq!(image[3], 0);
        assert_eq!(image[(48 * 96 + 48) * 4 + 3], 255);
        assert_eq!(&view.capture(96, 96, false, false)[..4], &[255; 4]);
        view.set_camera_direction("current");
        let args = serde_json::json!({"direction":"iso-top-left"});
        let png = cw_ai_automation::screenshot::run(&args, Some(&mut view));
        assert!(png["base64Data"].as_str().unwrap().starts_with("iVBOR"));
        assert_eq!(view.camera, camera);
    }
}
