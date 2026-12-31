//! The viewport: projection, navigation, the displayed scene and canvas selection
//! (core-app-ui.md §5.6, §6.7; graphics-display-and-ui-framework.md §4).
//!
//! Screen positions are pixels from the top-left of the viewport, y down. Orthographic
//! cameras map the camera extents onto the viewport; perspective cameras use the perspective
//! angle as the vertical field of view.
//!
//! Navigation under the default scheme (`Fusion360PanZoomOrbitShortcut`): middle drag pans,
//! Shift + middle drag orbits (constrained: about the scene up and the view's right; free:
//! about the view's up and right), Shift + Ctrl + middle drag zooms, and the wheel scales the
//! view by 1 + 0.1 × (delta / 120) per event, keeping the point under the cursor fixed — a
//! forward detent (+120) zooms out by 1.1, a backward one in by 0.9; the reversed-zoom
//! preference negates the delta. With touchpad gestures on, scrolling pans, Shift + scroll
//! orbits and Ctrl + scroll zooms.
//!
//! Selection in the idle select command: a click on an entity replaces the selection,
//! Ctrl+click and Shift+click toggle it, a click on empty canvas and Esc clear it. A window
//! dragged left to right takes only entities wholly inside it, right to left also those it
//! touches; with no modifier the window replaces the selection, Shift adds and Ctrl removes.
//!
//! The default visual style is shaded with visible edges only (2).

use cw_design::Design;
use cw_design::construction::{ConstructionKey, ConstructionKind, OriginItem};
use cw_math::{Point3, Vector3};

use crate::camera::{Camera, CameraType, SceneOrientation};
use crate::selection::{EntityRef, Selection, Selections};

/// `VisualStyles`: shaded with visible edges only.
pub const DEFAULT_VISUAL_STYLE: i32 = 2;

/// The `VisualStyles` member names in enum order (also the arguments of the visual style
/// command).
pub const VISUAL_STYLES: [&str; 6] = [
    "ShadedVisualStyle",
    "ShadedWithHiddenEdgesVisualStyle",
    "ShadedWithVisibleEdgesOnlyVisualStyle",
    "WireframeVisualStyle",
    "WireframeWithHiddenEdgesVisualStyle",
    "WireframeWithVisibleEdgesOnlyVisualStyle",
];

/// The viewport size in pixels.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewRect {
    /// Width.
    pub width: f64,
    /// Height.
    pub height: f64,
}

impl ViewRect {
    /// Width ÷ height.
    #[must_use]
    pub fn aspect(&self) -> f64 {
        if self.height > 0.0 {
            self.width / self.height
        } else {
            1.0
        }
    }
}

/// The model height the viewport shows at the target's depth (cm).
fn view_height(camera: &Camera) -> f64 {
    match camera.get_extents() {
        Ok((_, h)) => h,
        Err(_) => 2.0 * camera.distance() * (camera.perspective_angle() / 2.0).tan(),
    }
}

/// Model units per pixel at the target's depth.
#[must_use]
pub fn pixel_size(camera: &Camera, rect: ViewRect) -> f64 {
    scale(camera, rect)
}

/// Model units per pixel at the target's depth.
fn scale(camera: &Camera, rect: ViewRect) -> f64 {
    view_height(camera) / rect.height.max(1.0)
}

/// Projects a model point to the screen; `None` behind a perspective eye.
#[must_use]
pub fn project(camera: &Camera, rect: ViewRect, p: Point3) -> Option<[f64; 2]> {
    let (right, up, back) = camera.basis();
    let d = camera.target.vector_to(p);
    let (x, y) = (d.dot(right), d.dot(up));
    let s = scale(camera, rect);
    let (x, y) = if camera.camera_type == CameraType::Orthographic {
        (x / s, y / s)
    } else {
        let depth = camera.distance() - d.dot(back);
        if depth <= 1e-9 {
            return None;
        }
        let k = camera.distance() / depth;
        (x * k / s, y * k / s)
    };
    Some([rect.width / 2.0 + x, rect.height / 2.0 - y])
}

/// The model-space ray under a screen point: an origin and a unit direction into the scene.
#[must_use]
pub fn ray(camera: &Camera, rect: ViewRect, px: [f64; 2]) -> (Point3, Vector3) {
    let (right, up, back) = camera.basis();
    let s = scale(camera, rect);
    let (x, y) = (
        (px[0] - rect.width / 2.0) * s,
        (rect.height / 2.0 - px[1]) * s,
    );
    let on_target = camera.target + right * x + up * y;
    if camera.camera_type == CameraType::Orthographic {
        (on_target + back * camera.distance(), -back)
    } else {
        let dir = camera
            .eye
            .vector_to(on_target)
            .try_normalized()
            .unwrap_or(-back);
        (camera.eye, dir)
    }
}

/// The wheel zoom factor of one wheel event (`delta` in eighths of a degree, 120 a detent).
#[must_use]
pub fn wheel_factor(delta: f64, reversed: bool) -> f64 {
    let d = if reversed { -delta } else { delta };
    1.0 + 0.1 * (d / 120.0)
}

/// Scales the view by `factor` (> 1 zooms out) keeping the model point under `cursor`
/// fixed on the screen.
pub fn zoom_at(camera: &mut Camera, rect: ViewRect, factor: f64, cursor: [f64; 2]) {
    if !(factor.is_finite() && factor > 0.0) {
        return;
    }
    let (right, up, _) = camera.basis();
    let s = scale(camera, rect);
    let (cx, cy) = (
        (cursor[0] - rect.width / 2.0) * s,
        (rect.height / 2.0 - cursor[1]) * s,
    );
    let shift = right * (cx * (1.0 - factor)) + up * (cy * (1.0 - factor));
    camera.target += shift;
    camera.eye += shift;
    match camera.get_extents() {
        Ok((w, h)) => {
            let _ = camera.set_extents(w * factor, h * factor);
        }
        Err(_) => {
            let back = camera.eye_direction();
            camera.eye = camera.target + back * (camera.distance() * factor);
        }
    }
}

/// Moves the view by a screen drag (the model follows the pointer).
pub fn pan(camera: &mut Camera, rect: ViewRect, dx: f64, dy: f64) {
    let (right, up, _) = camera.basis();
    let s = scale(camera, rect);
    let shift = right * (-dx * s) + up * (dy * s);
    camera.target += shift;
    camera.eye += shift;
}

fn rotate(v: Vector3, axis: Vector3, angle: f64) -> Vector3 {
    let Some(k) = axis.try_normalized() else {
        return v;
    };
    let (sin, cos) = angle.sin_cos();
    v * cos + k.cross(v) * sin + k * (k.dot(v) * (1.0 - cos))
}

/// The orbit angle per pixel of drag (radians).
pub const ORBIT_RADIANS_PER_PIXEL: f64 = std::f64::consts::PI / 360.0;

/// Orbits the eye around the target by a screen drag. Constrained orbit turns about the
/// scene up (horizontal drag) and the view's right (vertical drag) and keeps the scene up as
/// the camera's up; free orbit turns about the view's own up and right.
pub fn orbit(camera: &mut Camera, scene: &SceneOrientation, dx: f64, dy: f64, constrained: bool) {
    let (right, up, _) = camera.basis();
    let yaw_axis = if constrained { scene.up } else { up };
    let a = -dx * ORBIT_RADIANS_PER_PIXEL;
    let b = -dy * ORBIT_RADIANS_PER_PIXEL;
    let offset = camera.target.vector_to(camera.eye);
    let offset = rotate(offset, yaw_axis, a);
    let right2 = rotate(right, yaw_axis, a);
    let offset = rotate(offset, right2, b);
    let new_up = if constrained {
        scene.up
    } else {
        rotate(rotate(up, yaw_axis, a), right2, b)
    };
    // A constrained orbit stops short of looking straight along the scene up.
    if constrained
        && offset
            .try_normalized()
            .is_some_and(|d| d.dot(scene.up).abs() > 0.9999)
    {
        return;
    }
    camera.eye = camera.target + offset;
    camera.up_vector = new_up;
}

/// What a shown primitive belongs to.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Source {
    /// A selectable control cage entity of the form being edited.
    Form,
    /// A construction plane, axis or point (origin ones included).
    Construction(ConstructionKey),
    /// The layout grid (not selectable).
    Grid,
    /// A curve of a sketch.
    Sketch(cw_design::EntryKey),
    /// A curve in the manufacturing model of a nest sheet (not selectable).
    SheetModel,
    /// A profile of a sketch, by its index in the sketch's profile order.
    Profile(cw_design::EntryKey, usize),
}

/// The shape of a primitive (model coordinates, cm).
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    /// A line segment.
    Line(Point3, Point3),
    /// A point.
    Point(Point3),
    /// A closed outline (a plane's display rectangle).
    Polygon(Vec<Point3>),
}

/// The model points of a shape.
#[must_use]
pub fn shape_points(shape: &Shape) -> Vec<Point3> {
    match shape {
        Shape::Line(a, b) => vec![*a, *b],
        Shape::Point(p) => vec![*p],
        Shape::Polygon(ps) => ps.clone(),
    }
}

/// One displayed primitive.
#[derive(Clone, Debug, PartialEq)]
pub struct Primitive {
    /// The geometry.
    pub shape: Shape,
    /// What it belongs to.
    pub source: Source,
    /// The selectable entity (`None` for decoration).
    pub entity: Option<EntityRef>,
}

fn p3(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

fn v3(a: [f64; 3]) -> Vector3 {
    Vector3::new(a[0], a[1], a[2])
}

/// The half length of an origin axis as shown.
pub const AXIS_HALF_LENGTH: f64 = 10.0;

/// Orbits about `pivot` (Set Orbit Center) instead of the target: the camera turns as
/// [`orbit`] does and the eye and target swing around the pivot with it.
pub fn orbit_about(
    camera: &mut Camera,
    scene: &SceneOrientation,
    dx: f64,
    dy: f64,
    constrained: bool,
    pivot: Option<Point3>,
) {
    let Some(pivot) = pivot else {
        orbit(camera, scene, dx, dy, constrained);
        return;
    };
    let (r0, u0, b0) = camera.basis();
    let off = pivot.vector_to(camera.target);
    let (cr, cu, cb) = (off.dot(r0), off.dot(u0), off.dot(b0));
    let to_pivot = camera.target.vector_to(pivot);
    camera.eye += to_pivot;
    camera.target = pivot;
    orbit(camera, scene, dx, dy, constrained);
    let (r1, u1, b1) = camera.basis();
    let back = r1 * cr + u1 * cu + b1 * cb;
    camera.eye += back;
    camera.target += back;
}

/// The point under a screen position: where its ray meets the plane through the camera
/// target facing the viewer.
#[must_use]
pub fn point_under(camera: &Camera, rect: ViewRect, px: [f64; 2]) -> Point3 {
    let (origin, dir) = ray(camera, rect, px);
    let n = camera.eye_direction();
    let denom = dir.dot(n);
    if denom.abs() < 1e-12 {
        return camera.target;
    }
    let t = origin.vector_to(camera.target).dot(n) / denom;
    origin + dir * t
}

/// The layout grid: `count` cells of `step` cm each way on the ground plane.
#[must_use]
pub fn grid(scene: &SceneOrientation, step: f64, count: i32) -> Vec<Primitive> {
    let right = scene.right();
    let fwd = scene.front;
    let half = step * f64::from(count);
    let mut out = Vec::new();
    for i in -count..=count {
        let t = step * f64::from(i);
        let o = Point3::new(0.0, 0.0, 0.0);
        out.push(Primitive {
            shape: Shape::Line(o + right * t - fwd * half, o + right * t + fwd * half),
            source: Source::Grid,
            entity: None,
        });
        out.push(Primitive {
            shape: Shape::Line(o + fwd * t - right * half, o + fwd * t + right * half),
            source: Source::Grid,
            entity: None,
        });
    }
    out
}

/// The selection entity of a construction entity, shown or not.
#[must_use]
pub fn construction_entity(key: &ConstructionKey) -> EntityRef {
    let category = match key.kind() {
        ConstructionKind::Point => "ConstructionPoints",
        ConstructionKind::Axis => "ConstructionLines",
        ConstructionKind::Plane => "ConstructionPlanes",
    };
    EntityRef::new(category, format!("{key:?}"))
}

/// The construction entity a selection names, shown or not.
#[must_use]
pub fn construction_of(design: &Design, entity: &EntityRef) -> Option<ConstructionKey> {
    if !matches!(
        entity.category(),
        "ConstructionPoints" | "ConstructionLines" | "ConstructionPlanes"
    ) {
        return None;
    }
    let mut keys = design.all_components().into_iter().flat_map(|c| {
        let listed = [
            ConstructionKind::Point,
            ConstructionKind::Axis,
            ConstructionKind::Plane,
        ]
        .into_iter()
        .flat_map(move |kind| design.constructions(c, kind).unwrap_or_default());
        listed.chain(
            OriginItem::PLANES
                .into_iter()
                .filter_map(move |item| design.origin_construction(c, item).ok()),
        )
    });
    keys.find(|k| format!("{k:?}") == entity.id())
}

/// The visible construction geometry of every component of a design.
#[must_use]
pub fn construction_scene(design: &Design) -> Vec<Primitive> {
    let mut out = Vec::new();
    let root = design.root_component_key();
    let mut keys: Vec<ConstructionKey> = Vec::new();
    for kind in [
        ConstructionKind::Point,
        ConstructionKind::Axis,
        ConstructionKind::Plane,
    ] {
        keys.extend(design.constructions(root, kind).unwrap_or_default());
    }
    for item in OriginItem::PLANES {
        if let Ok(k) = design.origin_construction(root, item)
            && !keys.contains(&k)
        {
            keys.push(k);
        }
    }
    for k in keys {
        if !design.construction_is_visible(&k).unwrap_or(false) {
            continue;
        }
        let id = format!("{k:?}");
        let (shape, category) = match k.kind() {
            ConstructionKind::Point => match design.construction_point_geometry(&k) {
                Ok(p) => (Shape::Point(p3(p)), "ConstructionPoints"),
                Err(_) => continue,
            },
            ConstructionKind::Axis => match design.construction_axis_geometry(&k) {
                Ok(a) => {
                    let d =
                        v3(a.direction).try_normalized().unwrap_or(Vector3::X) * AXIS_HALF_LENGTH;
                    (
                        Shape::Line(p3(a.origin) - d, p3(a.origin) + d),
                        "ConstructionLines",
                    )
                }
                Err(_) => continue,
            },
            ConstructionKind::Plane => {
                let (Ok(f), Ok(b)) = (
                    design.construction_plane_geometry(&k),
                    design.construction_display_bounds(&k),
                ) else {
                    continue;
                };
                let (o, u, v) = (p3(f.origin), v3(f.u_direction), v3(f.v_direction));
                let corner = |a: f64, c: f64| o + u * a + v * c;
                (
                    Shape::Polygon(vec![
                        corner(b[0], b[1]),
                        corner(b[2], b[1]),
                        corner(b[2], b[3]),
                        corner(b[0], b[3]),
                    ]),
                    "ConstructionPlanes",
                )
            }
        };
        out.push(Primitive {
            shape,
            source: Source::Construction(k),
            entity: Some(EntityRef::new(category, id)),
        });
    }
    out
}

fn segment_distance(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
    let len2 = dx * dx + dy * dy;
    let t = if len2 > 0.0 {
        (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let (x, y) = (a[0] + t * dx - p[0], a[1] + t * dy - p[1]);
    (x * x + y * y).sqrt()
}

fn inside(p: [f64; 2], poly: &[[f64; 2]]) -> bool {
    let mut odd = false;
    let n = poly.len();
    for i in 0..n {
        let (a, b) = (poly[i], poly[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1]) {
            let x = a[0] + (p[1] - a[1]) / (b[1] - a[1]) * (b[0] - a[0]);
            if p[0] < x {
                odd = !odd;
            }
        }
    }
    odd
}

fn screen_points(camera: &Camera, rect: ViewRect, shape: &Shape) -> Option<Vec<[f64; 2]>> {
    let pts: Vec<Point3> = match shape {
        Shape::Line(a, b) => vec![*a, *b],
        Shape::Point(p) => vec![*p],
        Shape::Polygon(v) => v.clone(),
    };
    pts.into_iter().map(|p| project(camera, rect, p)).collect()
}

/// The pick distance in pixels.
pub const PICK_TOLERANCE: f64 = 5.0;

/// The selectable primitive under a screen point: points first, then lines and plane
/// outlines within [`PICK_TOLERANCE`], then plane interiors; the nearest wins within a kind.
#[must_use]
pub fn pick<'a>(
    prims: &'a [Primitive],
    camera: &Camera,
    rect: ViewRect,
    px: [f64; 2],
) -> Option<&'a Primitive> {
    let mut best: Option<(u8, f64, &Primitive)> = None;
    for prim in prims.iter().filter(|p| p.entity.is_some()) {
        let Some(s) = screen_points(camera, rect, &prim.shape) else {
            continue;
        };
        let hit = match &prim.shape {
            Shape::Point(_) => Some((0, segment_distance(px, s[0], s[0]))),
            Shape::Line(..) => Some((1, segment_distance(px, s[0], s[1]))),
            Shape::Polygon(_) => {
                let edge = (0..s.len())
                    .map(|i| segment_distance(px, s[i], s[(i + 1) % s.len()]))
                    .fold(f64::INFINITY, f64::min);
                if edge <= PICK_TOLERANCE {
                    Some((1, edge))
                } else if inside(px, &s) {
                    Some((2, 0.0))
                } else {
                    None
                }
            }
        };
        let Some((rank, d)) = hit else {
            continue;
        };
        if rank < 2 && d > PICK_TOLERANCE {
            continue;
        }
        if best.is_none_or(|(r, bd, _)| (rank, d) < (r, bd)) {
            best = Some((rank, d, prim));
        }
    }
    best.map(|(_, _, p)| p)
}

/// The selectable primitives a window from `a` to `b` takes: dragged left to right, those
/// wholly inside; right to left, also those it touches.
#[must_use]
pub fn window<'a>(
    prims: &'a [Primitive],
    camera: &Camera,
    rect: ViewRect,
    a: [f64; 2],
    b: [f64; 2],
) -> Vec<&'a Primitive> {
    let crossing = b[0] < a[0];
    let (x0, x1) = (a[0].min(b[0]), a[0].max(b[0]));
    let (y0, y1) = (a[1].min(b[1]), a[1].max(b[1]));
    let inside_box = |p: [f64; 2]| p[0] >= x0 && p[0] <= x1 && p[1] >= y0 && p[1] <= y1;
    let corners = [[x0, y0], [x1, y0], [x1, y1], [x0, y1]];
    prims
        .iter()
        .filter(|p| p.entity.is_some())
        .filter(|prim| {
            let Some(s) = screen_points(camera, rect, &prim.shape) else {
                return false;
            };
            if s.iter().all(|p| inside_box(*p)) {
                return true;
            }
            if !crossing {
                return false;
            }
            if s.iter().any(|p| inside_box(*p)) {
                return true;
            }
            let edges: Vec<([f64; 2], [f64; 2])> = match prim.shape {
                Shape::Point(_) => Vec::new(),
                Shape::Line(..) => vec![(s[0], s[1])],
                Shape::Polygon(_) => (0..s.len()).map(|i| (s[i], s[(i + 1) % s.len()])).collect(),
            };
            let box_edges = [
                (corners[0], corners[1]),
                (corners[1], corners[2]),
                (corners[2], corners[3]),
                (corners[3], corners[0]),
            ];
            edges.iter().any(|(p, q)| {
                box_edges
                    .iter()
                    .any(|(r, t)| segments_cross(*p, *q, *r, *t))
            }) || (matches!(prim.shape, Shape::Polygon(_)) && inside(corners[0], &s))
        })
        .collect()
}

fn segments_cross(p: [f64; 2], q: [f64; 2], r: [f64; 2], s: [f64; 2]) -> bool {
    let orient = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| {
        (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    };
    let (d1, d2) = (orient(r, s, p), orient(r, s, q));
    let (d3, d4) = (orient(p, q, r), orient(p, q, s));
    (d1 * d2 <= 0.0) && (d3 * d4 <= 0.0)
}

/// The modifiers held during a click or window.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Modifiers {
    /// Shift.
    pub shift: bool,
    /// Ctrl (Command on a Mac keyboard).
    pub ctrl: bool,
}

/// Applies a click: an entity replaces the selection, or toggles with Ctrl or Shift; empty
/// canvas clears it.
pub fn click(selection: &mut Selections, hit: Option<Selection>, mods: Modifiers) {
    match hit {
        Some(s) if mods.ctrl || mods.shift => {
            selection.toggle(s);
        }
        Some(s) => selection.replace(s),
        None => {
            selection.clear();
        }
    }
}

/// Applies a window: no modifier replaces the selection, Shift adds, Ctrl (without Shift)
/// removes.
pub fn window_select(selection: &mut Selections, hits: Vec<Selection>, mods: Modifiers) {
    if mods.ctrl && !mods.shift {
        for h in &hits {
            selection.remove(&h.entity);
        }
        return;
    }
    if !mods.shift {
        selection.clear();
    }
    for h in hits {
        selection.add(h);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const RECT: ViewRect = ViewRect {
        width: 800.0,
        height: 600.0,
    };

    fn top_camera() -> Camera {
        let mut c = Camera::create();
        c.set_extents(80.0, 60.0).unwrap();
        c
    }

    #[test]
    fn projection_and_ray_agree() {
        let c = top_camera();
        assert_eq!(
            project(&c, RECT, Point3::new(0.0, 0.0, 0.0)),
            Some([400.0, 300.0])
        );
        let p = project(&c, RECT, Point3::new(10.0, 5.0, 0.0)).unwrap();
        assert!((p[0] - 500.0).abs() < 1e-9 && (p[1] - 250.0).abs() < 1e-9);
        let (o, d) = ray(&c, RECT, [500.0, 250.0]);
        assert!((d - Vector3::new(0.0, 0.0, -1.0)).length() < 1e-12);
        assert!((o.x - 10.0).abs() < 1e-9 && (o.y - 5.0).abs() < 1e-9);
        let mut persp = c;
        persp.camera_type = CameraType::Perspective;
        let q = project(&persp, RECT, Point3::new(0.0, 0.0, 0.0)).unwrap();
        assert!((q[0] - 400.0).abs() < 1e-9);
        assert!(project(&persp, RECT, Point3::new(0.0, 0.0, 20.0)).is_none());
    }

    #[test]
    fn wheel_zoom_keeps_cursor_point() {
        assert!((wheel_factor(120.0, false) - 1.1).abs() < 1e-12);
        assert!((wheel_factor(-120.0, false) - 0.9).abs() < 1e-12);
        assert!((wheel_factor(120.0, true) - 0.9).abs() < 1e-12);
        let mut c = top_camera();
        let cursor = [600.0, 100.0];
        let (before, _) = ray(&c, RECT, cursor);
        zoom_at(&mut c, RECT, 1.1, cursor);
        let (after, _) = ray(&c, RECT, cursor);
        assert!((before.x - after.x).abs() < 1e-9 && (before.y - after.y).abs() < 1e-9);
        assert!((c.get_extents().unwrap().1 - 66.0).abs() < 1e-9);
    }

    #[test]
    fn pan_follows_pointer_and_orbit_keeps_distance() {
        let mut c = top_camera();
        let p = Point3::new(3.0, 4.0, 0.0);
        let s0 = project(&c, RECT, p).unwrap();
        pan(&mut c, RECT, 25.0, -10.0);
        let s1 = project(&c, RECT, p).unwrap();
        assert!((s1[0] - s0[0] - 25.0).abs() < 1e-9 && (s1[1] - s0[1] + 10.0).abs() < 1e-9);
        let scene = SceneOrientation::z_up();
        let mut c = Camera::new_design(&scene, RECT.aspect());
        let d = c.distance();
        orbit(&mut c, &scene, 90.0, 0.0, true);
        assert!((c.distance() - d).abs() < 1e-9);
        assert_eq!(c.up_vector, scene.up);
        // A horizontal constrained orbit keeps the height of the eye.
        let before = Camera::new_design(&scene, RECT.aspect());
        assert!((c.eye.z - before.eye.z).abs() < 1e-9);
        let mut f = before;
        orbit(&mut f, &scene, 30.0, 40.0, false);
        assert!((f.distance() - d).abs() < 1e-9);
    }

    #[test]
    fn origin_scene_picking_and_windows() {
        let d = Design::new_parametric();
        let prims = construction_scene(&d);
        // The origin point and three axes are visible by default; planes follow the
        // design's visibility filters.
        assert!(prims.iter().any(|p| matches!(p.shape, Shape::Point(_))));
        let c = top_camera();
        let hit = pick(&prims, &c, RECT, [401.0, 301.0]).unwrap();
        assert!(matches!(hit.shape, Shape::Point(_)));
        assert_eq!(
            hit.entity.as_ref().unwrap().category(),
            "ConstructionPoints"
        );
        // Left to right around the origin: the point and the Z axis seen end-on, not the
        // X and Y axes running out of the window.
        let lr = window(&prims, &c, RECT, [390.0, 290.0], [410.0, 310.0]);
        assert!(lr.iter().any(|p| matches!(p.shape, Shape::Point(_))));
        for p in &lr {
            let s = screen_points(&c, RECT, &p.shape).unwrap();
            assert!(
                s.iter()
                    .all(|q| (q[0] - 400.0).abs() <= 10.0 && (q[1] - 300.0).abs() <= 10.0)
            );
        }
        // Right to left also takes the axes it crosses.
        let rl = window(&prims, &c, RECT, [410.0, 290.0], [390.0, 310.0]);
        assert!(rl.len() > lr.len());
        assert!(
            grid(&SceneOrientation::z_up(), 1.0, 10)
                .iter()
                .all(|p| p.entity.is_none())
        );
    }

    #[test]
    fn click_and_window_rules() {
        let sel = |id: &str| Selection::new(EntityRef::new("Bodies", id), None);
        let mut s = Selections::new();
        click(&mut s, Some(sel("a")), Modifiers::default());
        click(&mut s, Some(sel("b")), Modifiers::default());
        assert_eq!(s.count(), 1);
        click(
            &mut s,
            Some(sel("a")),
            Modifiers {
                ctrl: true,
                shift: false,
            },
        );
        assert_eq!(s.count(), 2);
        click(
            &mut s,
            Some(sel("a")),
            Modifiers {
                ctrl: false,
                shift: true,
            },
        );
        assert_eq!(s.count(), 1);
        click(&mut s, None, Modifiers::default());
        assert_eq!(s.count(), 0);
        window_select(&mut s, vec![sel("a"), sel("b")], Modifiers::default());
        assert_eq!(s.count(), 2);
        window_select(
            &mut s,
            vec![sel("c")],
            Modifiers {
                shift: true,
                ctrl: false,
            },
        );
        assert_eq!(s.count(), 3);
        window_select(
            &mut s,
            vec![sel("a")],
            Modifiers {
                shift: false,
                ctrl: true,
            },
        );
        assert_eq!(s.count(), 2);
        window_select(&mut s, vec![sel("d")], Modifiers::default());
        assert_eq!(s.count(), 1);
        assert_eq!(
            VISUAL_STYLES[DEFAULT_VISUAL_STYLE as usize],
            "ShadedWithVisibleEdgesOnlyVisualStyle"
        );
    }
}
