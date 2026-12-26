//! Display-only geometry supplied by clients, scoped to an open document.

use crate::camera::{Camera, CameraType};
use crate::documents::OpenDocument;
use crate::viewport::{self, ViewRect};
use cw_design::types::ComponentKey;
use cw_math::{Matrix4, Point3, Vector3, eval::CurveEvaluator};
use cw_render::enums::{BillBoardStyle, CullMode, LineStylePattern};
use cw_render::graphics::{
    ColorEffect, CustomGraphicsCoordinates, CustomGraphicsGroups, Drawable, EntityAttributes,
};
use eframe::egui::{self, Color32, Pos2, Stroke};
use std::rc::Rc;

impl OpenDocument {
    /// Transient graphics for this component, shared by its visible occurrences.
    pub fn custom_graphics(
        &mut self,
        component: ComponentKey,
    ) -> cw_render::ApiResult<&mut CustomGraphicsGroups> {
        self.design()
            .component_name(component)
            .map_err(|e| cw_render::ApiError::bad_call(e.to_string()))?;
        let tree = self.graphics.entry(component).or_default();
        Rc::get_mut(tree)
            .ok_or_else(|| cw_render::ApiError::bad_call("graphics are being displayed"))
    }

    pub(crate) fn paint_graphics(
        &self,
        painter: &egui::Painter,
        camera: &Camera,
        rect: ViewRect,
        origin: Pos2,
        base: Color32,
    ) {
        self.graphics_instances()
            .paint(painter, camera, rect, origin, base);
    }

    pub(crate) fn graphics_instances(&self) -> GraphicsInstances {
        let mut instances = Vec::new();
        if self.graphics.is_empty() {
            return GraphicsInstances(instances);
        }
        let d = self.design();
        let root = d.root_component_key();
        if let Some(tree) = self.graphics.get(&root) {
            instances.push((Rc::clone(tree), Matrix4::IDENTITY));
        }
        if self.graphics.keys().any(|k| *k != root) {
            for path in d.component_all_occurrences(root).unwrap_or_default() {
                if let Ok(component) = d.occurrence_component(&path)
                    && let Some(tree) = self.graphics.get(&component)
                    && d.occurrence_is_visible(&path) == Ok(true)
                    && let Ok(t) = d.occurrence_transform2(&path)
                    && let Ok(m) = Matrix4::from_array(&t)
                {
                    instances.push((Rc::clone(tree), m));
                }
            }
        }
        GraphicsInstances(instances)
    }
}

/// Occurrences share their component's graphics for the duration of one frame.
#[derive(Default)]
pub(crate) struct GraphicsInstances(Vec<(Rc<CustomGraphicsGroups>, Matrix4)>);
impl GraphicsInstances {
    pub(crate) fn paint(
        &self,
        painter: &egui::Painter,
        camera: &Camera,
        rect: ViewRect,
        origin: Pos2,
        base: Color32,
    ) {
        let view = View {
            camera,
            rect,
            origin,
            base,
        };
        let mut draw = Vec::new();
        for (tree, m) in &self.0 {
            view.collect(tree, *m, &mut draw);
        }
        draw.sort_by_key(|item| item.style.priority);
        for item in draw {
            view.paint(painter, item);
        }
    }
}

struct View<'a> {
    camera: &'a Camera,
    rect: ViewRect,
    origin: Pos2,
    base: Color32,
}

#[derive(Clone, Copy)]
struct Style<'a> {
    transform: Matrix4,
    effect: Option<&'a ColorEffect>,
    opacity: f64,
    priority: i32,
}

struct Item<'a> {
    style: Style<'a>,
    data: &'a Drawable,
    cull: CullMode,
}

impl View<'_> {
    fn pixel(&self, p: Point3) -> f64 {
        let size = viewport::pixel_size(self.camera, self.rect);
        if self.camera.camera_type == CameraType::Orthographic {
            return size;
        }
        let depth = (self.camera.eye - p).dot(self.camera.eye_direction());
        size * depth / self.camera.distance()
    }

    fn transform(&self, parent: Matrix4, a: &EntityAttributes) -> Matrix4 {
        let mut m = parent * a.transform;
        let (right, up, back) = self.camera.basis();
        if let Some(board) = a.billboard {
            let (o, x, y, z) = m.get_as_coordinate_system();
            let (u, v, w) = match board.style {
                BillBoardStyle::Screen => (right, up, back),
                BillBoardStyle::Axial => {
                    let axis = board
                        .effective_axis(right)
                        .try_normalized()
                        .unwrap_or(right);
                    let normal = (back - axis * axis.dot(back))
                        .try_normalized()
                        .unwrap_or_else(|| axis.arbitrary_perpendicular());
                    (axis, normal.cross(axis), normal)
                }
                BillBoardStyle::RightReading => {
                    let sign = if x.dot(right) < 0. { -1. } else { 1. };
                    (x.normalized() * sign, y.normalized(), z.normalized() * sign)
                }
            };
            m = Matrix4::from_coordinate_system(o, u * x.length(), v * y.length(), w * z.length());
        }
        if let Some(scale) = a.view_scale {
            let anchor = m * scale.anchor_point();
            let k = self.pixel(anchor) * scale.pixel_scale();
            let (o, x, y, z) = m.get_as_coordinate_system();
            m = Matrix4::from_coordinate_system(anchor + (o - anchor) * k, x * k, y * k, z * k);
        }
        if let Some(place) = a.view_placement {
            let anchor = m * place.anchor_point();
            let pos = place.screen_position(self.rect.width, self.rect.height);
            if let Some([x, y]) = viewport::project(self.camera, self.rect, anchor) {
                let delta = (right * (pos.x - x) + up * (y - pos.y)) * self.pixel(anchor);
                m = Matrix4::from_translation(delta) * m;
            }
        }
        m
    }

    fn collect<'a>(
        &self,
        tree: &'a CustomGraphicsGroups,
        transform: Matrix4,
        out: &mut Vec<Item<'a>>,
    ) {
        let root = Style {
            transform,
            effect: None,
            opacity: 1.,
            priority: 0,
        };
        let mut stack: Vec<_> = (0..tree.count())
            .rev()
            .filter_map(|i| tree.item(i as i32).ok().map(|id| (id, root)))
            .collect();
        while let Some((id, parent)) = stack.pop() {
            let (Ok(a), Ok(data)) = (tree.attributes(id), tree.drawable(id)) else {
                continue;
            };
            if !a.visible {
                continue;
            }
            let (alpha, replace) = a.opacity();
            let style = Style {
                transform: self.transform(parent.transform, a),
                effect: a.color().or(parent.effect),
                opacity: if replace {
                    alpha
                } else {
                    parent.opacity * alpha
                },
                priority: parent.priority.saturating_add(a.depth_priority),
            };
            if let Drawable::Group { children, .. } = data {
                stack.extend(children.iter().rev().map(|&child| (child, style)));
            } else {
                out.push(Item {
                    style,
                    data,
                    cull: a.cull_mode,
                });
            }
        }
    }

    fn project(&self, m: Matrix4, p: Point3) -> Option<Pos2> {
        let [x, y] = viewport::project(self.camera, self.rect, m * p)?;
        let position = self.origin + egui::vec2(x as f32, y as f32);
        position.is_finite().then_some(position)
    }
}

impl View<'_> {
    fn color(
        &self,
        style: Style<'_>,
        vertex: Option<(&CustomGraphicsCoordinates, usize)>,
    ) -> Color32 {
        let mut alpha = style.opacity;
        let rgb = |c: cw_render::host::Color| Color32::from_rgb(c.red, c.green, c.blue);
        let base = match style.effect {
            Some(ColorEffect::Solid(c)) => rgb(*c),
            Some(ColorEffect::ShowThrough { color, opacity }) => {
                alpha *= opacity;
                rgb(*color)
            }
            Some(ColorEffect::BasicMaterial(m)) => {
                alpha *= m.opacity;
                rgb(m.diffuse)
            }
            Some(ColorEffect::Appearance(id)) => crate::materials::libraries()
                .appearances
                .iter()
                .find(|a| a.id == *id)
                .map_or(self.base, |a| {
                    egui::Rgba::from_rgb(a.color[0], a.color[1], a.color[2]).into()
                }),
            Some(ColorEffect::VertexColor) => vertex
                .and_then(|(coords, i)| coords.get_color(i as i32).ok())
                .map_or(self.base, |c| {
                    alpha *= f64::from(c.opacity) / 255.;
                    rgb(c)
                }),
            None => self.base,
        };
        base.gamma_multiply(alpha.clamp(0., 1.) as f32)
    }

    fn triangle(
        &self,
        mesh: &mut egui::Mesh,
        item: &Item<'_>,
        points: [Point3; 3],
        colors: [Color32; 3],
    ) {
        let [Some(a), Some(b), Some(c)] = points.map(|p| self.project(item.style.transform, p))
        else {
            return;
        };
        let area = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
        if area == 0.
            || (item.cull == CullMode::Back && area > 0.)
            || (item.cull == CullMode::Front && area < 0.)
        {
            return;
        }
        let start = mesh.vertices.len() as u32;
        for (p, color) in [a, b, c].into_iter().zip(colors) {
            mesh.colored_vertex(p, color);
        }
        mesh.add_triangle(start, start + 1, start + 2);
    }

    fn paint(&self, painter: &egui::Painter, item: Item<'_>) {
        let style = item.style;
        let color = self.color(style, None);
        let project = |p| self.project(style.transform, p);
        match item.data {
            Drawable::Group { .. } => (),
            Drawable::Mesh(m) => {
                let mut mesh = egui::Mesh::default();
                let points = m.coordinates.points();
                for ids in m.triangles() {
                    self.triangle(
                        &mut mesh,
                        &item,
                        ids.map(|i| points[i]),
                        ids.map(|i| self.color(style, Some((&m.coordinates, i)))),
                    );
                }
                painter.add(egui::Shape::mesh(mesh));
            }
            Drawable::BRepBody(body) => {
                let faces = crate::bodies::BodyMeshes::build(std::slice::from_ref(body.body()));
                let mut mesh = egui::Mesh::default();
                for face in faces.faces {
                    for triangle in face.triangles {
                        self.triangle(&mut mesh, &item, triangle, [color; 3]);
                    }
                }
                painter.add(egui::Shape::mesh(mesh));
            }
            Drawable::Lines(lines) => {
                let points = lines.coordinates.points();
                for strip in lines.polylines() {
                    for pair in strip.windows(2) {
                        if let (Some(a), Some(b)) =
                            (project(points[pair[0]]), project(points[pair[1]]))
                        {
                            let color = self.color(style, Some((&lines.coordinates, pair[0])));
                            segment(
                                painter,
                                [a, b],
                                Stroke::new(lines.weight, color),
                                lines.line_style_pattern,
                                lines.line_style_scale,
                            );
                        }
                    }
                }
            }
            Drawable::PointSet(points) => {
                let vertices = points.coordinates.points();
                for i in points.point_indices() {
                    if let Some(p) = project(vertices[i]) {
                        painter.circle_filled(
                            p,
                            1.,
                            self.color(style, Some((&points.coordinates, i))),
                        );
                    }
                }
            }
            Drawable::Curve(line) => {
                let c = line.curve();
                let Some((lo, hi)) = c.parameter_extents() else {
                    return;
                };
                let mut last = None;
                let n = cw_render::graphics::CURVE_BOX_SAMPLES;
                for i in 0..=n {
                    let t = lo + (hi - lo) * (i as f64 / n as f64);
                    let next = c.point_at(t).ok().and_then(project);
                    if let (Some(a), Some(b)) = (last, next) {
                        segment(
                            painter,
                            [a, b],
                            Stroke::new(line.weight, color),
                            line.line_style_pattern,
                            line.line_style_scale,
                        );
                    }
                    last = next;
                }
            }
            Drawable::Text(t) => {
                let m = style.transform * t.text_transform;
                let p = m * Point3::ORIGIN;
                if let Some(anchor) = self.project(Matrix4::IDENTITY, p) {
                    let height =
                        (t.size() * m.transform_vector(Vector3::Y).length() / self.pixel(p)) as f32;
                    if height.is_finite() && height > 0. {
                        painter.text(
                            anchor,
                            egui::Align2::LEFT_TOP,
                            t.formatted_text(),
                            egui::FontId::proportional(height),
                            color,
                        );
                    }
                }
            }
        }
    }
}

fn segment(
    painter: &egui::Painter,
    p: [Pos2; 2],
    stroke: Stroke,
    pattern: LineStylePattern,
    scale: f32,
) {
    if !stroke.width.is_finite() || stroke.width <= 0. {
        return;
    }
    if pattern == LineStylePattern::Continuous || !scale.is_finite() || scale <= 0. {
        painter.line_segment(p, stroke);
    } else {
        let dash = match pattern {
            LineStylePattern::Dot => stroke.width,
            LineStylePattern::Hidden => 3.,
            _ => 6.,
        };
        let mut a = p[0];
        let mut b = p[1];
        if clip_line(painter.clip_rect(), &mut a, &mut b) {
            painter.extend(egui::Shape::dashed_line(
                &[a, b],
                stroke,
                (dash * scale).max(1.),
                (3. * scale).max(1.),
            ));
        }
    }
}

// Clip before subdividing into dashes, so work is bounded by viewport size.
fn clip_line(rect: egui::Rect, a: &mut Pos2, b: &mut Pos2) -> bool {
    let delta = *b - *a;
    if !delta.is_finite() {
        return false;
    }
    let (mut start, mut end) = (0_f32, 1_f32);
    for (v, d, min, max) in [
        (a.x, delta.x, rect.left(), rect.right()),
        (a.y, delta.y, rect.top(), rect.bottom()),
    ] {
        if d == 0. {
            if v < min || v > max {
                return false;
            }
            continue;
        }
        let x = (min - v) / d;
        let y = (max - v) / d;
        start = start.max(x.min(y));
        end = end.min(x.max(y));
    }
    if end <= start {
        return false;
    }
    *b = *a + delta * end;
    *a += delta * start;
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::documents::Documents;
    use cw_design::Design;
    use cw_math::Point2;
    use cw_render::enums::ViewCorner;
    use cw_render::graphics::{ViewPlacement, ViewScale};
    use cw_render::host::Color;

    const RECT: ViewRect = ViewRect {
        width: 200.,
        height: 100.,
    };

    #[test]
    fn hidden_groups_and_reversed_triangles_do_not_reach_the_viewport() {
        let mut docs = Documents::new();
        docs.add(Design::new_parametric());
        let doc = docs.active_mut().unwrap();
        let root = doc.design().root_component_key();
        let tree = doc.custom_graphics(root).unwrap();
        let group = tree.add();
        let nested = tree.add_group(group).unwrap();
        tree.attributes_mut(group).unwrap().transform = Matrix4::from_translation(Vector3::X);
        tree.set_color(group, Some(ColorEffect::Solid(Color::new(255, 0, 0, 0))))
            .unwrap();
        let coords = CustomGraphicsCoordinates::from_points(&[
            Point3::ORIGIN,
            Point3::ORIGIN + Vector3::X,
            Point3::ORIGIN + Vector3::Y,
        ]);
        tree.add_mesh(nested, Some(&coords), &[0, 1, 2, 0, 2, 1], &[], &[])
            .unwrap();
        let ctx = egui::Context::default();
        let draw = |doc: &OpenDocument| {
            let mut frame = ctx.run_ui(Default::default(), |ui| {
                doc.paint_graphics(
                    ui.painter(),
                    &Camera::create(),
                    RECT,
                    Pos2::ZERO,
                    Color32::WHITE,
                );
            });
            frame.textures_delta.clear();
            frame
                .shapes
                .into_iter()
                .filter_map(|s| match s.shape {
                    egui::Shape::Mesh(m) => Some(m),
                    _ => None,
                })
                .collect::<Vec<_>>()
        };
        let meshes = draw(doc);
        assert_eq!(meshes.len(), 1);
        assert_eq!(meshes[0].indices.len(), 3);
        assert_eq!(meshes[0].vertices[0].pos, egui::pos2(110., 50.));
        assert_eq!(meshes[0].vertices[0].color, Color32::RED);
        doc.custom_graphics(root)
            .unwrap()
            .attributes_mut(group)
            .unwrap()
            .visible = false;
        assert!(draw(doc).is_empty());
        assert!(!doc.is_modified());
    }

    #[test]
    fn screen_scale_and_placement_follow_the_view_corner() {
        let camera = Camera::create();
        let view = View {
            camera: &camera,
            rect: RECT,
            origin: egui::pos2(10., 20.),
            base: Color32::BLACK,
        };
        let mut a = EntityAttributes::default();
        a.view_placement = Some(ViewPlacement::create(
            Point3::ORIGIN,
            ViewCorner::LowerRight,
            Point2::new(30., 25.),
        ));
        a.view_scale = Some(ViewScale::create(4., Point3::ORIGIN).unwrap());
        let transform = view.transform(Matrix4::IDENTITY, &a);
        assert_eq!(
            view.project(transform, Point3::ORIGIN),
            Some(egui::pos2(180., 95.))
        );
        assert_eq!(
            view.project(transform, Point3::ORIGIN + Vector3::Y),
            Some(egui::pos2(180., 91.))
        );
    }
}
