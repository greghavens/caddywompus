//! Sketching and the solid features: Create Sketch places a sketch on a selected plane or
//! planar face, Line, 2-Point Rectangle and Center Diameter Circle draw its curves, Finish
//! Sketch ends it, and Extrude, Hole and Circular Pattern add features that build solid
//! bodies through `cw-design` and `cw-features`. The sketch curves, their profiles and the
//! body faces are selectable in the canvas.

pub(crate) mod forms;
mod patterns;
use std::rc::Rc;

use cw_brep::BRepBody;
use cw_design::EntryKey;
use cw_design::geometry::{BodyOperation, PrimitiveShape, ProfileLoop, SketchCurve, SketchPlane};
use cw_math::{Point3, Vector3};
use eframe::egui;

use crate::bodies::BodyMeshes;
use crate::selection::{EntityRef, Selection};
use crate::shell::Shell;
use crate::sketch_constraints::{LineType, Measure};
use crate::viewport::{self, Primitive, Shape, Source, ViewRect};

/// The commands this module runs.
pub const IDS: [&str; 30] = [
    "SketchCreate",
    "SketchStop",
    "DrawPolyline",
    "ShapeRectangleTwoPoint",
    "CircleCenterRadius",
    "Extrude",
    "FusionHoleCommand",
    "PatternCircular",
    "FusionFilletEdgesCommand",
    "FusionChamferCommand",
    "PrimitiveBox",
    "PrimitiveCylinder",
    "PrimitiveSphere",
    "PrimitiveTorus",
    "PatternRectangular",
    "FusionCombineCommand",
    "SketchMidpointLine",
    "ShapeRectangleThreePoint",
    "ShapeRectangleCenter",
    "ShapePolygonCircumscribed",
    "ShapePolygonInscribed",
    "ShapePolygonEdge",
    "CircleTwoPoint",
    "CircleThreePoint",
    "SketchDimension",
    "MirrorCommand",
    "FusionSplitBodyCommand",
    "CircularSketchPatternCommand",
    "RectangularSketchPatternCommand",
    "MirrorSketchCommand",
];

/// Segments drawn for a full circle.
const CIRCLE_SEGMENTS: usize = 64;

/// A drawing tool of the active sketch.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SketchTool {
    /// Line: each click ends a segment that starts at the previous click.
    Line,
    /// 2-Point Rectangle: two opposite corners.
    Rectangle,
    /// Center Diameter Circle: the centre, then a point on the circle.
    Circle,
    /// Midpoint Line: the midpoint, then one end.
    MidpointLine,
    /// 3-Point Rectangle: one edge's two ends, then the opposite side.
    ThreePointRectangle,
    /// Center Rectangle: the centre, then a corner.
    CenterRectangle,
    /// Circumscribed Polygon: the centre, then the middle of a side.
    CircumscribedPolygon,
    /// Inscribed Polygon: the centre, then a corner.
    InscribedPolygon,
    /// Edge Polygon: the two ends of one side.
    EdgePolygon,
    /// 2-Point Circle: the two ends of a diameter.
    TwoPointCircle,
    /// 3-Point Circle: three points on the circle.
    ThreePointCircle,
    /// 3-Point Arc: the start, the end, then a point on the arc.
    ThreePointArc,
    /// Center Point Arc: the centre, the start, then the end.
    CenterArc,
    /// Tangent Arc: from the end of a curve, along it, to a point.
    TangentArc,
    /// Ellipse: the centre, the end of the major axis, then a point on it.
    Ellipse,
    /// Conic Curve: the start, the end, then the apex.
    Conic,
    /// Fit Point Spline: each click a fit point; a click on the last point ends it.
    FitSpline,
    /// Control Point Spline of a degree: each click a control point; a click on the last
    /// point ends it.
    ControlSpline(u32),
    /// Center to Center Slot: the two centres, then the width.
    CenterToCenterSlot,
    /// Overall Slot: the two ends, then the width.
    OverallSlot,
    /// Center Point Slot: the centre, one end's centre, then the width.
    CenterPointSlot,
    /// Three Point Arc Slot: the arc's start, end and a point on it, then the width.
    ThreePointArcSlot,
    /// Center Point Arc Slot: the arc's centre, start and end, then the width.
    CenterPointArcSlot,
    /// Text: a click places the Text dialog's text.
    Text,
}

/// The sides of a new polygon.
const POLYGON_SIDES: usize = 6;

impl SketchTool {
    /// The tool of a sketch command.
    fn of(id: &str) -> Option<Self> {
        Some(match id {
            "DrawPolyline" => Self::Line,
            "ShapeRectangleTwoPoint" => Self::Rectangle,
            "CircleCenterRadius" => Self::Circle,
            "SketchMidpointLine" => Self::MidpointLine,
            "ShapeRectangleThreePoint" => Self::ThreePointRectangle,
            "ShapeRectangleCenter" => Self::CenterRectangle,
            "ShapePolygonCircumscribed" => Self::CircumscribedPolygon,
            "ShapePolygonInscribed" => Self::InscribedPolygon,
            "ShapePolygonEdge" => Self::EdgePolygon,
            "CircleTwoPoint" => Self::TwoPointCircle,
            "CircleThreePoint" => Self::ThreePointCircle,
            _ => return None,
        })
    }

    /// The clicks the tool takes (the line takes any number).
    const fn clicks(self) -> usize {
        match self {
            Self::ThreePointRectangle
            | Self::ThreePointCircle
            | Self::ThreePointArc
            | Self::CenterArc
            | Self::Ellipse
            | Self::Conic
            | Self::CenterToCenterSlot
            | Self::OverallSlot
            | Self::CenterPointSlot => 3,
            Self::ThreePointArcSlot | Self::CenterPointArcSlot => 4,
            Self::Text => 1,
            _ => 2,
        }
    }

    /// Whether the tool's curves come from the sketch layer's other creators.
    const fn uses_creators(self) -> bool {
        matches!(
            self,
            Self::ThreePointArc
                | Self::CenterArc
                | Self::TangentArc
                | Self::Ellipse
                | Self::Conic
                | Self::FitSpline
                | Self::ControlSpline(_)
                | Self::CenterToCenterSlot
                | Self::OverallSlot
                | Self::CenterPointSlot
                | Self::ThreePointArcSlot
                | Self::CenterPointArcSlot
                | Self::Text
        )
    }
}

/// What a finished tool adds: a closed chain of lines, one line or one circle.
enum ToolShape {
    Closed(Vec<[f64; 2]>),
    Line([f64; 2], [f64; 2]),
    Circle([f64; 2], f64),
}

/// The shape a tool makes from its clicks (the last one may be the pointer).
fn tool_shape(tool: SketchTool, p: &[[f64; 2]]) -> Option<ToolShape> {
    let sub = |a: [f64; 2], b: [f64; 2]| [a[0] - b[0], a[1] - b[1]];
    let add = |a: [f64; 2], b: [f64; 2]| [a[0] + b[0], a[1] + b[1]];
    let len = |a: [f64; 2]| a[0].hypot(a[1]);
    let polygon = |c: [f64; 2], corner: [f64; 2]| {
        let d = sub(corner, c);
        let (r, a0) = (len(d), d[1].atan2(d[0]));
        (0..POLYGON_SIDES)
            .map(|k| {
                #[allow(clippy::cast_precision_loss)]
                let a = a0 + std::f64::consts::TAU * k as f64 / POLYGON_SIDES as f64;
                [c[0] + r * a.cos(), c[1] + r * a.sin()]
            })
            .collect::<Vec<_>>()
    };
    Some(match (tool, p) {
        (SketchTool::Rectangle, [a, b]) => {
            ToolShape::Closed(vec![*a, [b[0], a[1]], *b, [a[0], b[1]]])
        }
        (SketchTool::Circle, [c, e]) => ToolShape::Circle(*c, len(sub(*e, *c))),
        (SketchTool::MidpointLine, [m, e]) => ToolShape::Line(sub(add(*m, *m), *e), *e),
        (SketchTool::ThreePointRectangle, [a, b]) => ToolShape::Line(*a, *b),
        (SketchTool::ThreePointRectangle, [a, b, c]) => {
            let ab = sub(*b, *a);
            let l = len(ab);
            if l <= 1e-12 {
                return None;
            }
            let n = [-ab[1] / l, ab[0] / l];
            let h = sub(*c, *a);
            let k = h[0] * n[0] + h[1] * n[1];
            let off = [n[0] * k, n[1] * k];
            ToolShape::Closed(vec![*a, *b, add(*b, off), add(*a, off)])
        }
        (SketchTool::CenterRectangle, [c, e]) => {
            let d = sub(*e, *c);
            ToolShape::Closed(vec![
                [c[0] - d[0], c[1] - d[1]],
                [c[0] + d[0], c[1] - d[1]],
                [c[0] + d[0], c[1] + d[1]],
                [c[0] - d[0], c[1] + d[1]],
            ])
        }
        (SketchTool::InscribedPolygon, [c, e]) => ToolShape::Closed(polygon(*c, *e)),
        (SketchTool::CircumscribedPolygon, [c, m]) => {
            // The pointer is the middle of a side: the corners lie further out.
            #[allow(clippy::cast_precision_loss)]
            let half = std::f64::consts::PI / POLYGON_SIDES as f64;
            let d = sub(*m, *c);
            let (r, a) = (len(d) / half.cos(), d[1].atan2(d[0]) + half);
            ToolShape::Closed(polygon(*c, [c[0] + r * a.cos(), c[1] + r * a.sin()]))
        }
        (SketchTool::EdgePolygon, [a, b]) => {
            // The polygon lies to the left of the side from the first click to the second.
            #[allow(clippy::cast_precision_loss)]
            let half = std::f64::consts::PI / POLYGON_SIDES as f64;
            let ab = sub(*b, *a);
            let l = len(ab);
            if l <= 1e-12 {
                return None;
            }
            let apothem = l / 2.0 / half.tan();
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let c = add(mid, [-ab[1] / l * apothem, ab[0] / l * apothem]);
            ToolShape::Closed(polygon(c, *a))
        }
        (SketchTool::TwoPointCircle, [a, b]) => ToolShape::Circle(
            [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0],
            len(sub(*b, *a)) / 2.0,
        ),
        (SketchTool::ThreePointCircle, [a, b]) => ToolShape::Line(*a, *b),
        (SketchTool::ThreePointCircle, [a, b, c]) => {
            let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
            if d.abs() <= 1e-12 {
                return None;
            }
            let s = |p: [f64; 2]| p[0] * p[0] + p[1] * p[1];
            let x = (s(*a) * (b[1] - c[1]) + s(*b) * (c[1] - a[1]) + s(*c) * (a[1] - b[1])) / d;
            let y = (s(*a) * (c[0] - b[0]) + s(*b) * (a[0] - c[0]) + s(*c) * (b[0] - a[0])) / d;
            ToolShape::Circle([x, y], len(sub(*a, [x, y])))
        }
        _ => return None,
    })
}

/// The sketch being edited.
#[derive(Clone, Debug, PartialEq)]
pub struct SketchSession {
    /// The sketch entry.
    pub sketch: EntryKey,
    /// Its plane.
    pub plane: SketchPlane,
    /// The tool in use.
    pub tool: Option<SketchTool>,
    /// The points the tool has taken so far, in sketch space (cm).
    pub points: Vec<[f64; 2]>,
    /// The line type of what is drawn next.
    pub line_type: LineType,
    /// The curve or point being dragged, and where the pointer took it.
    pub drag: Option<(cw_design::sketch_geometry::SketchItem, [f64; 2])>,
    /// The dimension whose value is being typed, and the text.
    pub dimension: Option<(cw_design::ParamKey, String)>,
}

/// What a new sketch is placed on.
#[derive(Clone, Debug, PartialEq)]
enum PlaceOn {
    /// A construction plane (origin planes included).
    Plane(cw_design::construction::ConstructionKey),
    /// A planar face's plane.
    Face(SketchPlane),
}

/// An open feature command.
#[derive(Clone, Debug, PartialEq)]
pub enum FeatureDialog {
    /// Create Sketch waits for a plane or planar face.
    CreateSketch,
    /// Extrude.
    Extrude {
        /// The Distance field.
        distance: String,
        /// The Operation.
        operation: BodyOperation,
    },
    /// Hole.
    Hole {
        /// The Diameter field.
        diameter: String,
        /// The Depth field.
        depth: String,
    },
    /// Fillet: a constant-radius edge set.
    Fillet {
        /// The Radius field.
        radius: String,
    },
    /// Chamfer: an equal-distance edge set.
    Chamfer {
        /// The Distance field.
        distance: String,
    },
    /// Box, Cylinder, Sphere or Torus on a plane.
    Primitive {
        /// The shape.
        shape: PrimitiveShape,
        /// The size fields, in the order of the shape's roles.
        values: Vec<String>,
        /// The Operation.
        operation: BodyOperation,
    },
    /// Combine: the first selected body is the target, the others the tools.
    Combine {
        /// Join, Cut or Intersect.
        operation: BodyOperation,
        /// Keep Tools.
        keep_tools: bool,
    },
    /// Sketch Dimension of the selected curves and points.
    SketchDimension {
        /// The value as typed; empty takes the measured one.
        value: String,
        /// What is measured, where the selection leaves a choice.
        measure: Measure,
        /// Where the text was placed in the sketch; it picks the sector of an angle.
        text: Option<[f64; 2]>,
    },
    /// A circular pattern of sketch curves about a point of the sketch.
    SketchCircularPattern {
        /// The centre's X and Y, as typed.
        center: [String; 2],
        /// The Quantity field.
        quantity: String,
        /// The Angle field.
        angle: String,
    },
    /// A rectangular pattern of sketch curves along the sketch's X and Y.
    SketchRectangularPattern {
        /// The Quantity fields.
        quantity: [String; 2],
        /// The Distance fields.
        distance: [String; 2],
    },
    /// A mirror of sketch curves across a selected sketch line.
    SketchMirror,
    /// Mirror whole solids or timeline features across a plane.
    Mirror,
    /// Split Body: the first selected body by the selected plane or planar face.
    SplitBody,
    /// Rectangular Pattern.
    RectangularPattern {
        /// The Quantity fields of the two directions.
        quantity: [String; 2],
        /// The Distance fields of the two directions.
        distance: [String; 2],
    },
    /// Circular Pattern.
    CircularPattern {
        /// The Quantity field.
        quantity: String,
        /// The Angle field.
        angle: String,
    },
}

/// The selection id of a sketch curve.
pub(crate) fn curve_id(sketch: EntryKey, index: usize) -> String {
    format!("curve:{sketch:?}:{index}")
}

/// The selection id of a sketch profile.
pub(crate) fn profile_id(sketch: EntryKey, index: usize) -> String {
    format!("profile:{sketch:?}:{index}")
}

/// The selection id of a body face.
pub(crate) fn face_id(body: usize, face: usize) -> String {
    format!("face:{body}:{face}")
}

/// The selection id of a body edge.
pub(crate) fn edge_id(body: usize, edge: usize) -> String {
    format!("edge:{body}:{edge}")
}

/// Screen distance (px) within which a vertex is picked.
const VERTEX_PICK_PIXELS: f64 = 6.0;

/// The body vertex under a screen point.
#[must_use]
pub fn pick_vertex(
    meshes: &BodyMeshes,
    camera: &crate::camera::Camera,
    rect: ViewRect,
    px: [f64; 2],
) -> Option<Selection> {
    let mut best: Option<(usize, f64)> = None;
    for (i, p) in meshes.vertices.iter().enumerate() {
        if let Some(q) = viewport::project(camera, rect, *p) {
            let d = ((q[0] - px[0]).powi(2) + (q[1] - px[1]).powi(2)).sqrt();
            if d <= VERTEX_PICK_PIXELS && best.is_none_or(|(_, b)| d < b) {
                best = Some((i, d));
            }
        }
    }
    let (i, _) = best?;
    Some(Selection::new(
        EntityRef::new(
            "Vertices",
            format!(
                "vertex:{}:{}",
                meshes.vertex_bodies[i], meshes.vertex_ids[i]
            ),
        ),
        None,
    ))
}

/// Screen distance (px) within which an edge is picked.
const EDGE_PICK_PIXELS: f64 = 5.0;

/// The body edge under a screen point.
#[must_use]
pub fn pick_edge(
    meshes: &BodyMeshes,
    camera: &crate::camera::Camera,
    rect: ViewRect,
    px: [f64; 2],
) -> Option<Selection> {
    let mut best: Option<(usize, f64)> = None;
    for (i, polyline) in meshes.edges.iter().enumerate() {
        let pts: Vec<[f64; 2]> = polyline
            .iter()
            .filter_map(|p| viewport::project(camera, rect, *p))
            .collect();
        for w in pts.windows(2) {
            let d = segment_distance(px, w[0], w[1]);
            if d <= EDGE_PICK_PIXELS && best.is_none_or(|(_, b)| d < b) {
                best = Some((i, d));
            }
        }
    }
    let (i, _) = best?;
    let category = if meshes.edges[i].len() == 2 {
        "LinearEdges"
    } else {
        "CircularEdges"
    };
    Some(Selection::new(
        EntityRef::new(category, edge_id(meshes.edge_bodies[i], meshes.edge_ids[i])),
        None,
    ))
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

fn p3(a: [f64; 3]) -> Point3 {
    Point3::new(a[0], a[1], a[2])
}

fn circle_points(center: [f64; 2], radius: f64) -> Vec<[f64; 2]> {
    (0..CIRCLE_SEGMENTS)
        .map(|i| {
            #[allow(clippy::cast_precision_loss)]
            let t = std::f64::consts::TAU * i as f64 / CIRCLE_SEGMENTS as f64;
            [center[0] + radius * t.cos(), center[1] + radius * t.sin()]
        })
        .collect()
}

fn loop_points(l: &ProfileLoop) -> Vec<[f64; 2]> {
    match l {
        ProfileLoop::Polygon(p) => p.clone(),
        ProfileLoop::Circle { center, radius } => circle_points(*center, *radius),
        ProfileLoop::Spans(_) => l.points(),
    }
}

/// The sketches of the design before the marker that are visible.
pub(crate) fn live_sketches(design: &cw_design::Design) -> Vec<EntryKey> {
    placed_sketches(design)
        .into_iter()
        // The open sketch shows even when it is hidden.
        .filter(|k| {
            design.open_sketch() == Some(*k) || design.sketch_is_visible(*k).unwrap_or(true)
        })
        .collect()
}

/// The sketches of the design before the marker, shown or not: what a selection can name.
pub(crate) fn placed_sketches(design: &cw_design::Design) -> Vec<EntryKey> {
    crate::timeline::bar(design)
        .items
        .iter()
        .filter(|i| {
            i.kind == Some(cw_design::types::EntryKind::Sketch)
                && !i.is_rolled_back
                && !i.is_suppressed
        })
        .map(|i| i.key)
        .collect()
}

/// Point markers for bosses and snap fits, including unconstrained points
/// and the centres of arcs. The parting plane follows the live sketch.
pub(crate) fn plastic_positions(design: &cw_design::Design) -> Vec<(EntryKey, usize, Primitive)> {
    let mut positions = Vec::new();
    for k in live_sketches(design) {
        let Ok(plane) = design.sketch_shapes(k).map(|g| g.plane) else {
            continue;
        };
        for id in design.sketch_point_ids(k).unwrap_or_default() {
            let Ok(p) = design.sketch_point(k, id) else {
                continue;
            };
            let q = p.geometry();
            let marker = Primitive {
                shape: Shape::Point(p3(plane.to_world([q.x, q.y]))),
                source: Source::Sketch(k),
                entity: Some(EntityRef::new("SketchPoints", format!("point:{k:?}:{id}"))),
            };
            positions.push((k, id, marker));
        }
    }
    positions
}

/// Draws sketch curves that are not in the design yet.
pub(crate) fn paint_curves(
    painter: &egui::Painter,
    camera: &crate::camera::Camera,
    rect: ViewRect,
    origin: egui::Pos2,
    plane: &SketchPlane,
    curves: &[SketchCurve],
    color: egui::Color32,
) {
    for curve in curves {
        let points = match curve {
            SketchCurve::Line { start, end } => vec![*start, *end],
            SketchCurve::Circle { center, radius } => {
                let mut ring = circle_points(*center, *radius);
                ring.push(ring[0]);
                ring
            }
            SketchCurve::Polyline(p) => p.clone(),
        };
        #[allow(clippy::cast_possible_truncation)]
        let screen: Option<Vec<egui::Pos2>> = points
            .iter()
            .map(|q| {
                viewport::project(camera, rect, p3(plane.to_world(*q)))
                    .map(|s| egui::pos2(origin.x + s[0] as f32, origin.y + s[1] as f32))
            })
            .collect();
        if let Some(s) = screen {
            painter.add(egui::Shape::line(s, egui::Stroke::new(1.0, color)));
        }
    }
}

/// The curves and profiles of the visible sketches.
#[must_use]
pub fn sketch_scene(design: &cw_design::Design) -> Vec<Primitive> {
    let mut out = Vec::new();
    for key in live_sketches(design) {
        let Ok(geometry) = design.sketch_shapes(key) else {
            continue;
        };
        let plane = geometry.plane;
        let world = |p: [f64; 2]| p3(plane.to_world(p));
        let shown = design.sketch_shown(key).unwrap_or_default();
        for (i, profile) in geometry.profiles.iter().enumerate() {
            let pts: Vec<Point3> = loop_points(&profile.outer).into_iter().map(world).collect();
            if pts.len() >= 3 {
                out.push(Primitive {
                    shape: Shape::Polygon(pts),
                    source: Source::Profile(key, i),
                    entity: Some(EntityRef::new("Profiles", profile_id(key, i))),
                });
            }
        }
        for (i, curve) in geometry.curves.iter().enumerate() {
            if shown.hidden.contains(&i) {
                continue;
            }
            let entity = Some(EntityRef::new("SketchCurves", curve_id(key, i)));
            match curve {
                SketchCurve::Line { start, end } => out.push(Primitive {
                    shape: Shape::Line(world(*start), world(*end)),
                    source: Source::Sketch(key),
                    entity,
                }),
                SketchCurve::Circle { center, radius } => {
                    let pts = circle_points(*center, *radius);
                    for j in 0..pts.len() {
                        out.push(Primitive {
                            shape: Shape::Line(world(pts[j]), world(pts[(j + 1) % pts.len()])),
                            source: Source::Sketch(key),
                            entity: entity.clone(),
                        });
                    }
                }
                SketchCurve::Polyline(pts) => {
                    for w in pts.windows(2) {
                        out.push(Primitive {
                            shape: Shape::Line(world(w[0]), world(w[1])),
                            source: Source::Sketch(key),
                            entity: entity.clone(),
                        });
                    }
                }
            }
        }
        for (id, at) in shown.points {
            out.push(Primitive {
                shape: Shape::Point(world(at)),
                source: Source::Sketch(key),
                entity: Some(EntityRef::new(
                    "SketchPoints",
                    format!("point:{key:?}:{id}"),
                )),
            });
        }
    }
    out
}

/// The face picked under a screen point, as a selection with its hit point.
#[must_use]
pub fn pick_face(
    meshes: &BodyMeshes,
    camera: &crate::camera::Camera,
    rect: ViewRect,
    px: [f64; 2],
) -> Option<Selection> {
    let (origin, dir) = viewport::ray(camera, rect, px);
    let (face, hit) = meshes.pick(origin, dir)?;
    let category = if face.plane.is_some() {
        "PlanarFaces"
    } else {
        "Faces"
    };
    Some(Selection::new(
        EntityRef::new(category, face_id(face.body, face.face)),
        Some([hit.x, hit.y, hit.z]),
    ))
}

/// The selected axes and directions: point and direction.
pub(crate) fn selected_axes(shell: &Shell) -> Vec<([f64; 3], [f64; 3])> {
    patterns::selected_axes(shell)
}

impl Shell {
    /// The meshes of the active design's solid bodies, rebuilt only when the bodies change.
    /// The meshes of the active design's bodies placed in the design: each body at each
    /// occurrence of its component (moved by the storyboard in the Animation workspace).
    pub(crate) fn body_meshes(&mut self) -> Rc<BodyMeshes> {
        if let Some(flat) = self.flat_meshes() {
            return flat;
        }

        if let Some(meshes) = self
            .app
            .documents
            .active_mut()
            .and_then(crate::manufacturing::sheet_models::meshes)
        {
            return meshes;
        }

        let raw = self.raw_body_meshes();
        let placements = self.body_placements(&raw);
        if let Some((cached, key, meshes)) = &self.placed_meshes
            && Rc::ptr_eq(cached, &raw)
            && *key == placements
        {
            return meshes.clone();
        }
        let meshes = Rc::new(raw.placed(&placements));
        self.placed_meshes = Some((raw, placements, meshes.clone()));
        meshes
    }

    /// [`Self::body_meshes`] with the hidden bodies too, for what a selection names: the
    /// inputs of a feature stay its inputs while their body is hidden.
    pub(crate) fn selectable_meshes(&mut self) -> Rc<BodyMeshes> {
        let shown = self.body_meshes();
        let raw = self.raw_body_meshes();
        let mut placements = self.body_placements(&raw);
        // The flat pattern and the sheet models show other bodies than the design's.
        let replaced = self
            .placed_meshes
            .as_ref()
            .is_none_or(|(of, _, placed)| !Rc::ptr_eq(of, &raw) || !Rc::ptr_eq(placed, &shown));
        if replaced || !placements.iter().any(Vec::is_empty) {
            return shown;
        }
        let Some(doc) = self.app.documents.active() else {
            return shown;
        };
        let design = doc.design();
        let root = design.root_component_key();
        let paths = design.component_all_occurrences(root).unwrap_or_default();
        for (at, owner) in placements.iter_mut().zip(design.solid_body_components()) {
            if !at.is_empty() {
                continue;
            }
            if owner == root {
                at.push(cw_math::Matrix4::IDENTITY.as_array());
            } else if let Some(t) = paths
                .iter()
                .find(|p| design.occurrence_component(*p) == Ok(owner))
                .and_then(|p| design.occurrence_transform2(p).ok())
            {
                at.push(t);
            }
        }
        Rc::new(raw.placed(&placements))
    }

    /// The meshes of the active design's bodies in their own coordinates.
    pub(crate) fn raw_body_meshes(&mut self) -> Rc<BodyMeshes> {
        let Some(doc) = self.app.documents.active() else {
            return Rc::new(BodyMeshes::default());
        };
        let bodies = doc.design().solid_bodies();
        if let Some((cached, meshes)) = &self.meshes
            && Rc::ptr_eq(cached, &bodies)
        {
            return meshes.clone();
        }
        let meshes = Rc::new(BodyMeshes::build(&bodies));
        self.meshes = Some((bodies, meshes.clone()));
        meshes
    }

    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_modeling_command(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        match id {
            "SketchCreate" => self.feature_dialog = Some(FeatureDialog::CreateSketch),
            "SketchStop" => self.finish_sketch(),
            "SketchDimension" => {
                self.feature_dialog = Some(FeatureDialog::SketchDimension {
                    value: String::new(),
                    measure: Measure::Default,
                    text: None,
                });
            }
            other if SketchTool::of(other).is_some() => {
                let Some(tool) = SketchTool::of(other) else {
                    return true;
                };
                match &mut self.sketch {
                    Some(s) => {
                        s.tool = Some(tool);
                        s.points.clear();
                    }
                    None => {
                        // The product asks for a sketch plane first.
                        self.pending_tool = Some(tool);
                        self.feature_dialog = Some(FeatureDialog::CreateSketch);
                    }
                }
            }
            "Extrude" => {
                let has_bodies = self
                    .app
                    .documents
                    .active()
                    .is_some_and(|d| !d.design().solid_bodies().is_empty());
                self.feature_dialog = Some(FeatureDialog::Extrude {
                    distance: "0".to_owned(),
                    operation: if has_bodies {
                        BodyOperation::Join
                    } else {
                        BodyOperation::NewBody
                    },
                });
            }
            "FusionHoleCommand" => {
                // The product starts a hole at 0.2 cm for both.
                let unit = crate::grid_dialogs::active_unit(self).unit();
                let start = short(unit.from_internal(0.2));
                self.feature_dialog = Some(FeatureDialog::Hole {
                    diameter: start.clone(),
                    depth: start,
                });
            }
            "PrimitiveBox" | "PrimitiveCylinder" | "PrimitiveSphere" | "PrimitiveTorus" => {
                let shape = match id {
                    "PrimitiveBox" => PrimitiveShape::Box,
                    "PrimitiveCylinder" => PrimitiveShape::Cylinder,
                    "PrimitiveSphere" => PrimitiveShape::Sphere,
                    _ => PrimitiveShape::Torus,
                };
                let has_bodies = self
                    .app
                    .documents
                    .active()
                    .is_some_and(|d| !d.design().solid_bodies().is_empty());
                self.feature_dialog = Some(FeatureDialog::Primitive {
                    shape,
                    values: vec!["0".to_owned(); shape.roles().len()],
                    operation: if has_bodies {
                        BodyOperation::Join
                    } else {
                        BodyOperation::NewBody
                    },
                });
            }
            "FusionFilletEdgesCommand" => {
                self.feature_dialog = Some(FeatureDialog::Fillet {
                    radius: "0".to_owned(),
                });
            }
            "FusionChamferCommand" => {
                self.feature_dialog = Some(FeatureDialog::Chamfer {
                    distance: "0".to_owned(),
                });
            }
            "FusionCombineCommand" => {
                self.feature_dialog = Some(FeatureDialog::Combine {
                    operation: BodyOperation::Join,
                    keep_tools: false,
                });
            }
            "MirrorCommand" => self.feature_dialog = Some(FeatureDialog::Mirror),
            "CircularSketchPatternCommand" => {
                self.feature_dialog = Some(FeatureDialog::SketchCircularPattern {
                    center: ["0".to_owned(), "0".to_owned()],
                    quantity: "3".to_owned(),
                    angle: "360 deg".to_owned(),
                });
            }
            "RectangularSketchPatternCommand" => {
                self.feature_dialog = Some(FeatureDialog::SketchRectangularPattern {
                    quantity: ["2".to_owned(), "1".to_owned()],
                    distance: ["0".to_owned(), "0".to_owned()],
                });
            }
            "MirrorSketchCommand" => self.feature_dialog = Some(FeatureDialog::SketchMirror),
            "FusionSplitBodyCommand" => self.feature_dialog = Some(FeatureDialog::SplitBody),
            "PatternRectangular" => {
                self.feature_dialog = Some(FeatureDialog::RectangularPattern {
                    quantity: ["2".to_owned(), "1".to_owned()],
                    distance: ["0".to_owned(), "0".to_owned()],
                });
            }
            _ => {
                self.feature_dialog = Some(FeatureDialog::CircularPattern {
                    quantity: "3".to_owned(),
                    angle: "360 deg".to_owned(),
                });
            }
        }
        true
    }

    /// Where a click at a screen point places the text of the dimension being made: once
    /// what is picked can be measured.
    pub(crate) fn dimension_place(&self, rect: ViewRect, px: [f64; 2]) -> Option<[f64; 2]> {
        let Some(FeatureDialog::SketchDimension { measure, .. }) = &self.feature_dialog else {
            return None;
        };
        crate::sketch_constraints::dimension(&self.picked_items(), *measure, &self.centerlines())
            .ok()?;
        let session = self.sketch.as_ref()?;
        let doc = self.app.documents.active()?;
        plane_point(&session.plane, &doc.camera, rect, px)
    }

    /// The sketch tool takes a click at a screen point; returns whether it did.
    pub(crate) fn sketch_click(&mut self, rect: ViewRect, px: [f64; 2]) -> bool {
        if self.click_edit.is_some() {
            let at = self.sketch.as_ref().and_then(|s| {
                let doc = self.app.documents.active()?;
                plane_point(&s.plane, &doc.camera, rect, px)
            });
            return match at {
                Some(p) => self.click_edit_at(rect, p),
                None => true,
            };
        }
        if let Some(tool) = self.sketch.as_ref().and_then(|s| s.tool)
            && tool.uses_creators()
        {
            self.creator_click(tool, rect, px);
            return true;
        }
        let Some((sketch, plane)) = self.sketch.as_ref().map(|s| (s.sketch, s.plane)) else {
            return false;
        };
        if self.sketch.as_ref().is_some_and(|s| s.tool.is_none()) {
            return false;
        }
        let Some(p) = self
            .app
            .documents
            .active()
            .and_then(|d| plane_point(&plane, &d.camera, rect, px))
        else {
            return true;
        };
        let p = self.snapped(&plane, sketch, rect, px, p);
        let Some(session) = self.sketch.as_mut() else {
            return false;
        };
        let Some(tool) = session.tool else {
            return false;
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return false;
        };
        session.points.push(p);
        let line_type = session.line_type;
        let pts = session.points.clone();
        let curves: Vec<SketchCurve> = match (tool, pts.as_slice()) {
            (SketchTool::Line, [.., a, b]) => {
                // A click on the chain's first point closes it.
                let first = pts[0];
                let close = pts.len() > 2 && near(*b, first, &doc.camera, rect);
                let end = if close { first } else { *b };
                if close {
                    session.points.clear();
                }
                vec![SketchCurve::Line { start: *a, end }]
            }
            (SketchTool::Line, _) => Vec::new(),
            _ if pts.len() < tool.clicks() => Vec::new(),
            _ => {
                session.points.clear();
                let key = session.sketch;
                match tool_shape(tool, &pts) {
                    Some(ToolShape::Closed(corners)) => {
                        if let Err(e) = crate::sketch_constraints::in_line_type(
                            doc.design_mut(),
                            key,
                            line_type,
                            "create polygon",
                            |d| d.add_sketch_closed_polyline(key, &corners).map(drop),
                        ) {
                            self.status = e;
                        }
                        return true;
                    }
                    Some(ToolShape::Line(a, b)) => vec![SketchCurve::Line { start: a, end: b }],
                    Some(ToolShape::Circle(center, radius)) => {
                        vec![SketchCurve::Circle { center, radius }]
                    }
                    None => Vec::new(),
                }
            }
        };
        let key = session.sketch;
        if let Err(e) =
            crate::sketch_constraints::add_tool_curves(doc.design_mut(), key, &curves, line_type)
        {
            self.status = e;
        }
        true
    }

    /// A click of a tool whose curves come from the sketch layer's other creators.
    fn creator_click(&mut self, tool: SketchTool, rect: ViewRect, px: [f64; 2]) {
        let Some(p) = self.sketch.as_ref().and_then(|s| {
            let doc = self.app.documents.active()?;
            plane_point(&s.plane, &doc.camera, rect, px)
        }) else {
            return;
        };
        let p = match self.sketch.as_ref().map(|s| (s.plane, s.sketch)) {
            Some((plane, sketch)) => self.snapped(&plane, sketch, rect, px, p),
            None => p,
        };
        let camera = match self.app.documents.active() {
            Some(d) => d.camera,
            None => return,
        };
        let Some(session) = self.sketch.as_mut() else {
            return;
        };
        let key = session.sketch;
        let line_type = session.line_type;
        let curves = match tool {
            SketchTool::Text => {
                let made = self.text_input(p);
                if made.is_none() {
                    self.status = "Text: type the text in the dialog first".to_owned();
                }
                made.map(|c| vec![c])
            }
            SketchTool::FitSpline | SketchTool::ControlSpline(_) => {
                // A click on the last point ends the spline.
                let ends = session
                    .points
                    .last()
                    .is_some_and(|last| near(*last, p, &camera, rect));
                if ends {
                    let pts = std::mem::take(&mut session.points);
                    let made = crate::sketch_tools::tool_curves(tool, &pts, None);
                    if made.is_none() {
                        self.status = "The spline needs more points".to_owned();
                    }
                    made
                } else {
                    session.points.push(p);
                    None
                }
            }
            _ => {
                session.points.push(p);
                if session.points.len() < tool.clicks() {
                    None
                } else {
                    let pts = std::mem::take(&mut session.points);
                    let tangent = if tool == SketchTool::TangentArc {
                        self.tangent_for(pts[0], rect)
                    } else {
                        None
                    };
                    let made = crate::sketch_tools::tool_curves(tool, &pts, tangent);
                    if made.is_none() {
                        self.status = "Those points make no curve".to_owned();
                    }
                    made
                }
            }
        };
        let Some(curves) = curves else {
            return;
        };
        let label = match tool {
            SketchTool::Text => "create text",
            SketchTool::FitSpline | SketchTool::ControlSpline(_) => "create spline",
            SketchTool::Ellipse => "create ellipse",
            SketchTool::Conic => "create conic",
            SketchTool::CenterToCenterSlot
            | SketchTool::OverallSlot
            | SketchTool::CenterPointSlot
            | SketchTool::ThreePointArcSlot
            | SketchTool::CenterPointArcSlot => "create slot",
            _ => "create arc",
        };
        if let Some(doc) = self.app.documents.active_mut()
            && let Err(e) = crate::sketch_constraints::in_line_type(
                doc.design_mut(),
                key,
                line_type,
                label,
                |d| {
                    crate::sketch_constraints::add_creator_curves(
                        d,
                        key,
                        &curves,
                        label,
                        tool == SketchTool::TangentArc,
                    )
                },
            )
        {
            self.status = e;
        }
    }

    /// Draws the rubber band of the sketch tool from its last point to the pointer.
    pub(crate) fn sketch_preview(
        &self,
        painter: &egui::Painter,
        origin: egui::Pos2,
        rect: ViewRect,
        hover: Option<[f64; 2]>,
        color: egui::Color32,
    ) {
        let (Some(session), Some(px)) = (&self.sketch, hover) else {
            return;
        };
        let (Some(tool), Some(last)) = (session.tool, session.points.last()) else {
            return;
        };
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let camera = doc.camera;
        let Some(p) = plane_point(&session.plane, &camera, rect, px) else {
            return;
        };
        let mut taken = session.points.clone();
        taken.push(p);
        if tool.uses_creators() {
            let tangent = if tool == SketchTool::TangentArc {
                self.tangent_for(taken[0], rect)
            } else {
                None
            };
            let runs = crate::sketch_tools::tool_curves(tool, &taken, tangent)
                .map(|c| crate::sketch_tools::preview_points(&c))
                .unwrap_or_else(|| vec![taken.clone()]);
            for run in runs {
                #[allow(clippy::cast_possible_truncation)]
                let screen: Option<Vec<egui::Pos2>> = run
                    .iter()
                    .map(|q| {
                        viewport::project(&camera, rect, p3(session.plane.to_world(*q)))
                            .map(|s| egui::pos2(origin.x + s[0] as f32, origin.y + s[1] as f32))
                    })
                    .collect();
                if let Some(s) = screen {
                    painter.add(egui::Shape::line(s, egui::Stroke::new(1.0, color)));
                }
            }
            return;
        }
        let pts: Vec<[f64; 2]> = match tool {
            SketchTool::Line => vec![*last, p],
            _ => match tool_shape(tool, &taken) {
                Some(ToolShape::Closed(mut c)) => {
                    c.push(c[0]);
                    c
                }
                Some(ToolShape::Line(a, b)) => vec![a, b],
                Some(ToolShape::Circle(c, r)) => {
                    let mut c = circle_points(c, r);
                    c.push(c[0]);
                    c
                }
                None => vec![*last, p],
            },
        };
        #[allow(clippy::cast_possible_truncation)]
        let screen: Option<Vec<egui::Pos2>> = pts
            .iter()
            .map(|q| {
                viewport::project(&camera, rect, p3(session.plane.to_world(*q)))
                    .map(|s| egui::pos2(origin.x + s[0] as f32, origin.y + s[1] as f32))
            })
            .collect();
        if let Some(s) = screen {
            painter.add(egui::Shape::line(s, egui::Stroke::new(1.0, color)));
        }
    }

    pub(crate) fn selected_sketch_points(&self) -> Vec<(EntryKey, usize)> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let mut selected = Vec::new();
        for k in placed_sketches(doc.design()) {
            for id in doc.design().sketch_point_ids(k).unwrap_or_default() {
                let name = format!("point:{k:?}:{id}");
                if doc.selection.iter().any(|s| s.entity.id() == name) {
                    selected.push((k, id));
                }
            }
        }
        for (k, i) in self.selected_sketch_path() {
            if let Ok(id) = doc
                .design()
                .sketch_point_id(k, cw_design::sketch_geometry::SketchPointRef::Center(i))
                && !selected.contains(&(k, id))
            {
                selected.push((k, id));
            }
        }
        selected
    }

    /// Selected path segments in pick order. Arc and circle strokes share
    /// a single curve handle, independent of display tessellation.
    pub(crate) fn selected_sketch_path(&self) -> Vec<(EntryKey, usize)> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let mut by_id = std::collections::HashMap::new();
        for key in placed_sketches(doc.design()) {
            if let Ok(curves) = doc.design().sketch_curves(key) {
                for (_, index, _, _) in curves {
                    by_id.insert(curve_id(key, index), (key, index));
                }
            }
        }
        doc.selection
            .iter()
            .filter_map(|s| by_id.get(s.entity.id()).copied())
            .collect()
    }

    /// The selected sketch profiles: (sketch, profile index).
    pub(crate) fn selected_profiles(&self) -> Vec<(EntryKey, usize)> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let mut by_id = std::collections::HashMap::new();
        for key in placed_sketches(doc.design()) {
            for i in 0..doc
                .design()
                .sketch_shapes(key)
                .map_or(0, |g| g.profiles.len())
            {
                by_id.insert(profile_id(key, i), (key, i));
            }
        }
        doc.selection
            .iter()
            .filter_map(|s| by_id.get(s.entity.id()).copied())
            .collect()
    }

    /// The body and face of each selected planar face, in the order of
    /// [`Self::selected_planar_faces`].
    fn selected_face_places(&mut self) -> Vec<(usize, usize)> {
        let meshes = self.selectable_meshes();
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        doc.selection
            .iter()
            .filter_map(|s| {
                meshes
                    .faces
                    .iter()
                    .find(|f| f.plane.is_some() && face_id(f.body, f.face) == s.entity.id())
                    .map(|f| (f.body, f.face))
            })
            .collect()
    }

    /// The selected planar faces: (hit point, outward normal).
    fn selected_planar_faces(&mut self) -> Vec<([f64; 3], [f64; 3])> {
        let meshes = self.selectable_meshes();
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        doc.selection
            .iter()
            .filter_map(|s| {
                let face = meshes
                    .faces
                    .iter()
                    .find(|f| face_id(f.body, f.face) == s.entity.id())?;
                let (on, n) = face.plane?;
                if let Some(plane) = self.stored_plane(s) {
                    return Some((plane.origin, plane.normal()));
                }
                let at = s.point.unwrap_or([on.x, on.y, on.z]);
                Some((at, [n.x, n.y, n.z]))
            })
            .collect()
    }

    /// The starting hole size (cm) for the first selected planar face, with a third of the
    /// face's box diagonal.
    fn first_hole_size(&mut self) -> Option<(f64, f64)> {
        let meshes = self.body_meshes();
        let rect = self.rect;
        let pixels = (self.window_width as i64 / 10) as f64;
        let doc = self.app.documents.active()?;
        let picked = doc.selection.iter().find_map(|s| {
            meshes
                .faces
                .iter()
                .find(|f| f.plane.is_some() && face_id(f.body, f.face) == s.entity.id())
        })?;
        let size = viewport::pixel_size(&doc.camera, rect) * pixels;
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        for p in picked.triangles.iter().flatten() {
            for (i, v) in [p.x, p.y, p.z].into_iter().enumerate() {
                lo[i] = lo[i].min(v);
                hi[i] = hi[i].max(v);
            }
        }
        let diagonal = (0..3).map(|i| (hi[i] - lo[i]).powi(2)).sum::<f64>().sqrt();
        Some((size, diagonal / 3.0))
    }

    /// The design's distance increment in display units: the fixed Set Increments value, or
    /// the snap ruler's adaptive step.
    pub(crate) fn snap_increment(&self) -> f64 {
        let unit = crate::grid_dialogs::active_unit(self);
        let grid = &self.app.preferences.grid;
        self.snap
            .increment(grid.fixed_increments.then(|| grid.distance_increment(unit)))
    }

    /// The selected timeline features.
    fn selected_features(&self) -> Vec<EntryKey> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let picked: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        crate::timeline::bar(doc.design())
            .items
            .iter()
            .filter(|i| matches!(i.kind, Some(cw_design::types::EntryKind::Feature(_))))
            .filter(|i| picked.contains(&crate::shell::timeline_entity_id(i.key)))
            .map(|i| i.key)
            .collect()
    }

    /// The selected construction plane, or the plane of the first selected planar face.
    fn selected_sketch_plane(&mut self) -> Option<PlaceOn> {
        let faces = self.selected_planar_faces();
        let doc = self.app.documents.active()?;
        for s in doc.selection.iter() {
            // One that stands for a stored plane gives that, and no link to itself.
            if let Some(plane) = self.stored_plane(s) {
                return Some(PlaceOn::Face(plane));
            }
            let Some(k) = viewport::construction_of(doc.design(), &s.entity) else {
                continue;
            };
            if k.kind() == cw_design::construction::ConstructionKind::Plane {
                return Some(PlaceOn::Plane(k.clone()));
            }
        }
        faces
            .first()
            .and_then(|(at, n)| SketchPlane::from_normal(*at, *n))
            .or(self.held_plane())
            .map(PlaceOn::Face)
    }

    /// The selected axis: a construction axis, a straight edge or a sketch line.
    pub(crate) fn selected_axis(&self) -> Option<cw_design::RevolveAxisInput> {
        patterns::selected_axis(self)
    }

    /// The selected curves of the sketch being edited, by creation index, in selection
    /// order.
    pub(crate) fn selected_curves(&self) -> Vec<usize> {
        let (Some(session), Some(doc)) = (&self.sketch, self.app.documents.active()) else {
            return Vec::new();
        };
        let prefix = format!("curve:{:?}:", session.sketch);
        doc.selection
            .iter()
            .filter_map(|s| s.entity.id().strip_prefix(prefix.as_str())?.parse().ok())
            .collect()
    }

    /// The shapes of curves of the sketch being edited.
    pub(crate) fn curve_shapes(&self, curves: &[usize]) -> Vec<(usize, SketchCurve)> {
        let (Some(session), Some(doc)) = (&self.sketch, self.app.documents.active()) else {
            return Vec::new();
        };
        let Ok(shapes) = doc.design().sketch_shapes(session.sketch) else {
            return Vec::new();
        };
        curves
            .iter()
            .filter_map(|i| shapes.curves.get(*i).map(|c| (*i, c.clone())))
            .collect()
    }

    /// Removes the selected constraints, dimensions or curves of the sketch being edited;
    /// returns whether any was selected.
    pub(crate) fn delete_selected_curves(&mut self) -> bool {
        let marks = self.delete_selected_marks();
        let curves = self.selected_curves();
        let Some(key) = self.sketch.as_ref().map(|s| s.sketch) else {
            return false;
        };
        if curves.is_empty() {
            return marks;
        }
        if let Some(doc) = self.app.documents.active_mut() {
            match doc.design_mut().delete_sketch_curves(key, &curves) {
                Ok(()) => {
                    doc.selection.clear();
                }
                Err(e) => self.status = format!("Delete: {}", e.message()),
            }
        }
        true
    }

    /// The bodies of the selected faces, edges and vertices, in selection order, each
    /// once.
    pub(crate) fn selected_bodies(&self) -> Vec<usize> {
        let mut out = Vec::new();
        if let Some(doc) = self.app.documents.active() {
            for s in doc.selection.iter() {
                let mut parts = s.entity.id().split(':');
                if matches!(parts.next(), Some("face" | "edge" | "vertex" | "body"))
                    && let Some(b) = parts.next().and_then(|b| b.parse::<usize>().ok())
                    && !out.contains(&b)
                {
                    out.push(b);
                }
            }
        }
        out
    }

    /// Starts editing a new sketch on `plane`, looking at it: one undo step.
    fn start_sketch(&mut self, on: PlaceOn) {
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let design = doc.design_mut();
        design.begin_transaction("create sketch");
        let added = match &on {
            PlaceOn::Plane(k) => design.add_sketch_on_plane(None, k),
            PlaceOn::Face(plane) => design.add_sketch_on_frame(None, *plane),
        }
        .and_then(|key| design.edit_sketch_entry(key).map(|()| key));
        match added {
            Ok(key) => {
                design.commit_transaction();
                doc.selection.clear();
                self.enter_sketch(key);
            }
            Err(e) => {
                let _ = design.abort_transaction();
                self.status = e.message().to_owned();
            }
        }
    }

    /// Opens a finished sketch for editing, looking at it. The timeline rolls so that the
    /// sketch is the last live item.
    pub(crate) fn edit_sketch(&mut self, key: EntryKey) -> Result<(), String> {
        if self.sketch.as_ref().is_some_and(|s| s.sketch == key) {
            return Ok(());
        }
        let doc = self
            .app
            .documents
            .active_mut()
            .ok_or_else(|| "no design is open".to_owned())?;
        doc.design_mut()
            .edit_sketch_entry(key)
            .map_err(|e| e.message().to_owned())?;
        doc.selection.clear();
        self.sketch = None;
        self.enter_sketch(key);
        Ok(())
    }

    /// The session of the sketch the design has open, looking at it.
    fn enter_sketch(&mut self, key: EntryKey) {
        self.sync_sketch();
        let Some(session) = self.sketch.as_mut().filter(|s| s.sketch == key) else {
            return;
        };
        session.tool = self.pending_tool.take();
        let n = session.plane.normal();
        let normal = Vector3::new(n[0], n[1], n[2]);
        let look_at = self.app.preferences.design.auto_look_at_sketch
            != cw_design::preferences::AutoLookAtSketch::Off;
        if look_at && let Some(doc) = self.app.documents.active() {
            let to = crate::canvas::look_along(&doc.camera, &doc.scene, normal);
            self.transition_to(to);
        }
    }

    /// Makes the sketch session the active design's open sketch.
    pub(crate) fn sync_sketch(&mut self) {
        let open = self.app.documents.active().and_then(|d| {
            let key = d.design().open_sketch()?;
            Some((key, d.design().sketch_shapes(key).ok()?.plane))
        });
        match (open, self.sketch.as_mut()) {
            (Some((key, plane)), Some(s)) if s.sketch == key => s.plane = plane,
            (Some((key, plane)), _) => {
                self.sketch = Some(SketchSession {
                    sketch: key,
                    plane,
                    tool: None,
                    points: Vec::new(),
                    line_type: LineType::Normal,
                    drag: None,
                    dimension: None,
                });
            }
            (None, Some(_)) => {
                self.sketch = None;
                self.sketch_edit = None;
                self.click_edit = None;
            }
            (None, None) => {}
        }
    }

    /// Finish Sketch: the timeline rolls back to where it was before the sketch opened, and
    /// the features after the sketch compute.
    pub(crate) fn finish_sketch(&mut self) {
        if let Some(doc) = self.app.documents.active_mut()
            && let Err(e) = doc.design_mut().finish_sketch()
        {
            self.status = e.message().to_owned();
        }
        self.sync_sketch();
    }

    /// Draws the open feature command in the command dialog palette and applies it on OK.
    pub(crate) fn feature_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.feature_dialog.take() else {
            return;
        };
        if dialog == FeatureDialog::CreateSketch {
            if let Some(plane) = self.selected_sketch_plane() {
                self.start_sketch(plane);
                return;
            }
            if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
                self.pending_tool = None;
                return;
            }
            self.status = "Select a construction plane or planar face for the sketch".to_owned();
            self.feature_dialog = Some(dialog);
            return;
        }
        // The product sizes a hole when a face is picked while its diameter is zero: the
        // model length of a tenth of the main window's width in pixels at the picked point,
        // rounded to the snap increment; the depth takes the rounded diameter; a diameter
        // over a third of the face's box diagonal becomes that third, rounded.
        if let FeatureDialog::Hole { diameter, depth } = &mut dialog
            && diameter.trim().parse::<f64>().is_ok_and(|d| d.abs() < 1e-6)
            && let Some((size, third)) = self.first_hole_size()
        {
            let unit = crate::grid_dialogs::active_unit(self);
            let increment = self.snap_increment();
            let mut d = crate::snap::round_off(unit, increment, size);
            if third < d {
                d = crate::snap::round_off(unit, increment, third);
            }
            *diameter = short(unit.unit().from_internal(d));
            depth.clone_from(diameter);
        }
        let DialogInputs {
            profiles,
            faces,
            pattern,
            picked_bodies,
            split_body,
            split_plane,
            curves,
            edges,
            placement,
            ..
        } = self.dialog_inputs();
        let items = self.picked_items();
        let centerlines = self.centerlines();
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let title = dialog_title(&dialog);
        let heading = self.dialog_heading(&title);
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(heading).size(11.0))
            .id(egui::Id::unique("feature-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("feature-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| match &mut dialog {
                        FeatureDialog::Extrude {
                            distance,
                            operation,
                        } => {
                            ui.label("Profiles");
                            ui.label(selection_text(profiles.len()));
                            ui.end_row();
                            ui.label("Distance");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(distance);
                                ui.label(&unit);
                            });
                            ui.end_row();
                            ui.label("Operation");
                            egui::ComboBox::from_id_salt("extrude-operation")
                                .selected_text(operation_label(*operation))
                                .show_ui(ui, |ui| {
                                    for op in [
                                        BodyOperation::Join,
                                        BodyOperation::Cut,
                                        BodyOperation::Intersect,
                                        BodyOperation::NewBody,
                                    ] {
                                        ui.selectable_value(operation, op, operation_label(op));
                                    }
                                });
                            ui.end_row();
                        }
                        FeatureDialog::Hole { diameter, depth } => {
                            ui.label("Face");
                            ui.label(selection_text(faces.len()));
                            ui.end_row();
                            ui.label("Depth");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(depth);
                                ui.label(&unit);
                            });
                            ui.end_row();
                            ui.label("Diameter");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(diameter);
                                ui.label(&unit);
                            });
                            ui.end_row();
                        }
                        FeatureDialog::SketchDimension { value, measure, .. } => {
                            ui.label("Sketch Geometry");
                            ui.label(selection_text(items.len()));
                            ui.end_row();
                            let found = crate::sketch_constraints::dimension(
                                &items,
                                *measure,
                                &centerlines,
                            );
                            let choices = found.as_ref().map_or(&[][..], |d| d.choices);
                            if !choices.is_empty() {
                                if !choices.iter().any(|(m, _)| m == measure) {
                                    *measure = Measure::Default;
                                }
                                ui.label("Type");
                                let name = |m: Measure| {
                                    choices.iter().find(|(c, _)| *c == m).map_or("", |c| c.1)
                                };
                                egui::ComboBox::from_id_salt("dimension-type")
                                    .selected_text(name(*measure))
                                    .show_ui(ui, |ui| {
                                        for (m, text) in choices {
                                            ui.selectable_value(measure, *m, *text);
                                        }
                                    });
                                ui.end_row();
                            }
                            ui.label("Value");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(value);
                                ui.label(if found.is_ok_and(|d| d.angle) {
                                    "deg"
                                } else {
                                    unit.as_str()
                                });
                            });
                            ui.end_row();
                        }
                        FeatureDialog::Combine {
                            operation,
                            keep_tools,
                        } => {
                            ui.label("Target Body");
                            ui.label(selection_text(picked_bodies.len().min(1)));
                            ui.end_row();
                            ui.label("Tool Bodies");
                            ui.label(selection_text(picked_bodies.len().saturating_sub(1)));
                            ui.end_row();
                            ui.label("Operation");
                            egui::ComboBox::from_id_salt("combine-operation")
                                .selected_text(operation_label(*operation))
                                .show_ui(ui, |ui| {
                                    for op in [
                                        BodyOperation::Join,
                                        BodyOperation::Cut,
                                        BodyOperation::Intersect,
                                    ] {
                                        ui.selectable_value(operation, op, operation_label(op));
                                    }
                                });
                            ui.end_row();
                            ui.label("Keep Tools");
                            ui.checkbox(keep_tools, "");
                            ui.end_row();
                        }
                        FeatureDialog::SketchCircularPattern {
                            center,
                            quantity,
                            angle,
                        } => {
                            ui.label("Objects");
                            ui.label(selection_text(curves.len()));
                            ui.end_row();
                            ui.label("Center Point");
                            ui.horizontal(|ui| {
                                ui.add(
                                    egui::TextEdit::singleline(&mut center[0]).desired_width(60.0),
                                );
                                ui.add(
                                    egui::TextEdit::singleline(&mut center[1]).desired_width(60.0),
                                );
                                ui.label(&unit);
                            });
                            ui.end_row();
                            ui.label("Quantity");
                            ui.text_edit_singleline(quantity);
                            ui.end_row();
                            ui.label("Angle");
                            ui.text_edit_singleline(angle);
                            ui.end_row();
                        }
                        FeatureDialog::SketchRectangularPattern { quantity, distance } => {
                            ui.label("Objects");
                            ui.label(selection_text(curves.len()));
                            ui.end_row();
                            for k in 0..2 {
                                ui.label(format!("Direction {}", k + 1));
                                ui.label(if k == 0 { "X" } else { "Y" });
                                ui.end_row();
                                ui.label("Quantity");
                                ui.text_edit_singleline(&mut quantity[k]);
                                ui.end_row();
                                ui.label("Distance");
                                ui.horizontal(|ui| {
                                    ui.text_edit_singleline(&mut distance[k]);
                                    ui.label(&unit);
                                });
                                ui.end_row();
                            }
                        }
                        FeatureDialog::SketchMirror => {
                            ui.label("Objects");
                            ui.label(selection_text(curves.len().saturating_sub(1)));
                            ui.end_row();
                            ui.label("Mirror Line");
                            ui.label(selection_text(usize::from(!curves.is_empty())));
                            ui.end_row();
                        }
                        FeatureDialog::SplitBody => {
                            ui.label("Body to Split");
                            ui.label(selection_text(split_body.len().min(1)));
                            ui.end_row();
                            ui.label("Splitting Tool");
                            ui.label(selection_text(usize::from(split_plane.is_some())));
                            ui.end_row();
                        }
                        FeatureDialog::Mirror => {
                            ui.label("Objects");
                            ui.label(selection_text(pattern.count()));
                            ui.end_row();
                            ui.label("Mirror Plane");
                            ui.label(selection_text(usize::from(placement.is_some())));
                            ui.end_row();
                        }
                        FeatureDialog::RectangularPattern { quantity, distance } => {
                            ui.label("Objects");
                            ui.label(selection_text(pattern.count()));
                            ui.end_row();
                            for k in 0..2 {
                                ui.label(format!("Direction {}", k + 1));
                                ui.label(selection_text(usize::from(pattern.has_direction(k))));
                                ui.end_row();
                                ui.label("Quantity");
                                ui.text_edit_singleline(&mut quantity[k]);
                                ui.end_row();
                                ui.label("Distance");
                                ui.horizontal(|ui| {
                                    ui.text_edit_singleline(&mut distance[k]);
                                    ui.label(&unit);
                                });
                                ui.end_row();
                            }
                        }
                        FeatureDialog::CircularPattern { quantity, angle } => {
                            ui.label("Objects");
                            ui.label(selection_text(pattern.count()));
                            ui.end_row();
                            ui.label("Axis");
                            ui.label(selection_text(usize::from(pattern.has_direction(0))));
                            ui.end_row();
                            ui.label("Angle");
                            ui.text_edit_singleline(angle);
                            ui.end_row();
                            ui.label("Quantity");
                            ui.text_edit_singleline(quantity);
                            ui.end_row();
                        }
                        FeatureDialog::Primitive {
                            shape,
                            values,
                            operation,
                        } => {
                            ui.label("Placement");
                            ui.label(if placement.is_some() {
                                "1 selected"
                            } else {
                                "Select"
                            });
                            ui.end_row();
                            let labels: &[&str] = match shape {
                                PrimitiveShape::Box => &["Length", "Width", "Height"],
                                PrimitiveShape::Cylinder => &["Diameter", "Height"],
                                PrimitiveShape::Sphere => &["Diameter"],
                                PrimitiveShape::Torus => &["Diameter", "Torus Diameter"],
                            };
                            for (label, value) in labels.iter().zip(values.iter_mut()) {
                                ui.label(*label);
                                ui.horizontal(|ui| {
                                    ui.text_edit_singleline(value);
                                    ui.label(&unit);
                                });
                                ui.end_row();
                            }
                            ui.label("Operation");
                            egui::ComboBox::from_id_salt("primitive-operation")
                                .selected_text(operation_label(*operation))
                                .show_ui(ui, |ui| {
                                    for op in [
                                        BodyOperation::Join,
                                        BodyOperation::Cut,
                                        BodyOperation::Intersect,
                                        BodyOperation::NewBody,
                                    ] {
                                        ui.selectable_value(operation, op, operation_label(op));
                                    }
                                });
                            ui.end_row();
                        }
                        FeatureDialog::Fillet { radius } => {
                            ui.label("Edges");
                            ui.label(selection_text(edges.len()));
                            ui.end_row();
                            ui.label("Radius");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(radius);
                                ui.label(&unit);
                            });
                            ui.end_row();
                        }
                        FeatureDialog::Chamfer { distance } => {
                            ui.label("Edges");
                            ui.label(selection_text(edges.len()));
                            ui.end_row();
                            ui.label("Distance");
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(distance);
                                ui.label(&unit);
                            });
                            ui.end_row();
                        }
                        FeatureDialog::CreateSketch => {}
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    ok |= ui.button("OK").clicked();
                });
            });
        if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            cancel = true;
        }
        if cancel {
            return;
        }
        if !ok {
            self.feature_dialog = Some(dialog);
            return;
        }
        if let Err(message) = self.apply_feature_dialog(&dialog) {
            self.status = format!("{title}: {message}");
            self.feature_dialog = Some(dialog);
        }
    }

    /// What the open feature command reads from the selection.
    fn dialog_inputs(&mut self) -> DialogInputs {
        let profiles = self.selected_profiles();
        let mut faces = self.selected_planar_faces();
        if faces.is_empty()
            && let Some(plane) = self.held_plane()
        {
            faces.push((plane.origin, plane.normal()));
        }
        let pattern = patterns::Selection::capture(self);
        let picked_bodies = self.selected_bodies();
        // Split Body: a selected construction plane is the tool, else the last selected
        // planar face; the body is the first selected one apart from that face's.
        let (split_body, split_plane) = {
            let tool_face = if matches!(self.selected_sketch_plane(), Some(PlaceOn::Plane(_))) {
                None
            } else {
                self.app.documents.active().and_then(|d| {
                    d.selection
                        .iter()
                        .filter(|s| s.entity.id().starts_with("face:"))
                        .last()
                        .map(|s| s.entity.id().to_owned())
                })
            };
            let plane = match self.selected_sketch_plane() {
                Some(PlaceOn::Plane(k)) => self.app.documents.active().and_then(|d| {
                    d.design()
                        .construction_plane_geometry(&k)
                        .ok()
                        .map(|f| SketchPlane {
                            origin: f.origin,
                            x_axis: f.u_direction,
                            y_axis: f.v_direction,
                        })
                }),
                place => self
                    .selected_planar_faces()
                    .last()
                    .and_then(|(at, n)| SketchPlane::from_normal(*at, *n))
                    .or(match place {
                        Some(PlaceOn::Face(plane)) => Some(plane),
                        _ => self.held_plane(),
                    }),
            };
            let bodies: Vec<usize> = self
                .app
                .documents
                .active()
                .map(|d| {
                    let mut out = Vec::new();
                    for s in d.selection.iter() {
                        let id = s.entity.id();
                        if Some(id) == tool_face.as_deref()
                            && out.is_empty()
                            && d.selection.iter().count() > 1
                        {
                            continue;
                        }
                        if let Some(b) = crate::select_tools::body_of(id)
                            && !out.contains(&b)
                        {
                            out.push(b);
                        }
                    }
                    out
                })
                .unwrap_or_default();
            (bodies, plane)
        };
        let curves = self.selected_curves();
        let sketch_key = self.sketch.as_ref().map(|s| s.sketch);
        let curve_shapes = self.curve_shapes(&curves);
        let edges: Vec<String> = self
            .app
            .documents
            .active()
            .map(|d| {
                d.selection
                    .iter()
                    .filter(|s| s.entity.categories().iter().any(|c| c == "Edges"))
                    .map(|s| s.entity.id().to_owned())
                    .collect()
            })
            .unwrap_or_default();
        let selected_plane = self.selected_sketch_plane();
        let placement: Option<SketchPlane> = match &selected_plane {
            Some(PlaceOn::Face(plane)) => Some(*plane),
            Some(PlaceOn::Plane(k)) => self.app.documents.active().and_then(|d| {
                d.design()
                    .construction_plane_geometry(k)
                    .ok()
                    .map(|f| SketchPlane {
                        origin: f.origin,
                        x_axis: f.u_direction,
                        y_axis: f.v_direction,
                    })
            }),
            None => None,
        };
        DialogInputs {
            profiles,
            faces,
            pattern,
            picked_bodies,
            split_body,
            split_plane,
            curves,
            sketch_key,
            curve_shapes,
            edges,
            selected_plane,
            placement,
        }
    }

    /// Applies a feature command's dialog to the selection; the selection clears when it
    /// succeeds. While a feature is being edited the dialog changes that feature.
    pub(crate) fn apply_feature_dialog(&mut self, dialog: &FeatureDialog) -> Result<(), String> {
        let DialogInputs {
            profiles,
            faces,
            pattern,
            picked_bodies,
            split_body,
            split_plane,
            curves: _,
            sketch_key,
            curve_shapes,
            edges,
            selected_plane,
            placement,
        } = self.dialog_inputs();
        let length_unit = crate::grid_dialogs::active_unit(self).unit();
        let unit = length_unit.to_string();
        let keep = self.kept_roles();
        let items = self.picked_items();
        let centerlines = self.centerlines();
        let face_places = self.selected_face_places();
        let with_unit = |t: &str| {
            let t = t.trim();
            if t.parse::<f64>().is_ok() {
                format!("{t} {unit}")
            } else {
                t.to_owned()
            }
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return Err("no design is open".to_owned());
        };
        let design = doc.design_mut();
        let blend = |design: &mut cw_design::Design, chamfer: bool, size: &str| {
            if edges.is_empty() {
                return Err("Select edges".to_owned());
            }
            let slots = edges
                .iter()
                .map(|id| {
                    let (body, edge) = id.strip_prefix("edge:")?.split_once(':')?;
                    Some((body.parse::<usize>().ok()?, edge.parse::<usize>().ok()?))
                })
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| "Select straight edges between flat faces".to_owned())?;
            let input = cw_design::EdgeGroup {
                slots,
                size: size.to_owned(),
                tangent: true,
            };
            design
                .blend_solid_edges(&[input], chamfer, true)
                .map(|_| ())
                .map_err(|e| e.message().to_owned())
        };
        design.redefine_feature(&keep, |design| match dialog {
            FeatureDialog::Extrude {
                distance,
                operation,
            } => {
                if profiles.is_empty() {
                    Err("Select a profile".to_owned())
                } else {
                    profiles.iter().try_for_each(|(sketch, i)| {
                        design
                            .add_extrude_simple(
                                *sketch,
                                *i,
                                &with_unit(distance),
                                operation.api_value(),
                            )
                            .map(|_| ())
                            .map_err(|e| e.message().to_owned())
                    })
                }
            }
            FeatureDialog::Hole { diameter, depth } => {
                if faces.is_empty() {
                    Err("Select a planar face".to_owned())
                } else {
                    faces.iter().enumerate().try_for_each(|(i, (at, n))| {
                        design
                            .add_hole_on(
                                face_places.get(i).copied(),
                                *at,
                                [-n[0], -n[1], -n[2]],
                                &with_unit(diameter),
                                &with_unit(depth),
                            )
                            .map(|_| ())
                            .map_err(|e| e.message().to_owned())
                    })
                }
            }
            FeatureDialog::SketchDimension {
                value,
                measure,
                text: placed,
            } => {
                let key = sketch_key.ok_or_else(|| "edit a sketch first".to_owned())?;
                let found = crate::sketch_constraints::dimension(&items, *measure, &centerlines)
                    .map_err(|need| format!("Select {need}"))?;
                let text = match value.trim() {
                    "" => String::new(),
                    t if found.angle && t.parse::<f64>().is_ok() => format!("{t} deg"),
                    t => with_unit(t),
                };
                let input = placed.map_or(found.input, |at| {
                    crate::sketch_constraints::placed(found.input, at)
                });
                crate::sketch_dims::taken(design, |design| {
                    design.add_sketch_dimension_between(key, input, &text)
                })
            }
            FeatureDialog::Combine {
                operation,
                keep_tools,
            } => match picked_bodies.split_first() {
                Some((target, tools)) if !tools.is_empty() => design
                    .add_combine(*target, tools, operation.api_value(), *keep_tools)
                    .map(|_| ())
                    .map_err(|e| e.message().to_owned()),
                _ => Err("Select a target body and tool bodies".to_owned()),
            },
            FeatureDialog::SketchCircularPattern {
                center,
                quantity,
                angle,
            } => {
                let unit_cm = |v: f64| length_unit.to_internal(v);
                let parse = |t: &str| t.trim().parse::<f64>().ok();
                match (
                    sketch_key,
                    parse(&center[0]),
                    parse(&center[1]),
                    parse(quantity).map(f64::round),
                    angle_degrees(angle),
                ) {
                    (Some(key), Some(cx), Some(cy), Some(n), Some(a)) if n >= 2.0 => {
                        let c = [unit_cm(cx), unit_cm(cy)];
                        let full = (a.abs() - 360.0).abs() < 1e-9;
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        let n = n as usize;
                        #[allow(clippy::cast_precision_loss)]
                        let step = (a / if full { n as f64 } else { (n - 1) as f64 }).to_radians();
                        let mut copies = Vec::new();
                        for k in 1..n {
                            #[allow(clippy::cast_precision_loss)]
                            let t = step * k as f64;
                            let turn = |p: [f64; 2]| {
                                let (dx, dy) = (p[0] - c[0], p[1] - c[1]);
                                [
                                    c[0] + dx * t.cos() - dy * t.sin(),
                                    c[1] + dx * t.sin() + dy * t.cos(),
                                ]
                            };
                            copies.extend(curve_shapes.iter().map(|(_, s)| map_curve(s, &turn)));
                        }
                        add_curves(design, key, &copies)
                    }
                    _ => Err(
                        "Select curves and enter a centre, a quantity of 2 or more and an angle"
                            .to_owned(),
                    ),
                }
            }
            FeatureDialog::SketchRectangularPattern { quantity, distance } => {
                let unit_cm = |v: f64| length_unit.to_internal(v);
                let parse = |t: &str| t.trim().parse::<f64>().ok();
                match (
                    sketch_key,
                    parse(&quantity[0]).map(f64::round),
                    parse(&quantity[1]).map(f64::round),
                    parse(&distance[0]),
                    parse(&distance[1]),
                ) {
                    (Some(key), Some(nu), Some(nv), Some(du), Some(dv))
                        if nu >= 1.0 && nv >= 1.0 =>
                    {
                        let step =
                            |d: f64, n: f64| if n > 1.5 { unit_cm(d) / (n - 1.0) } else { 0.0 };
                        let (su, sv) = (step(du, nu), step(dv, nv));
                        let mut copies = Vec::new();
                        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                        for i in 0..nu as usize {
                            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                            for j in 0..nv as usize {
                                if i == 0 && j == 0 {
                                    continue;
                                }
                                #[allow(clippy::cast_precision_loss)]
                                let (ox, oy) = (su * i as f64, sv * j as f64);
                                let shift = |p: [f64; 2]| [p[0] + ox, p[1] + oy];
                                copies
                                    .extend(curve_shapes.iter().map(|(_, s)| map_curve(s, &shift)));
                            }
                        }
                        add_curves(design, key, &copies)
                    }
                    _ => Err("Select curves and enter quantities and distances".to_owned()),
                }
            }
            FeatureDialog::SketchMirror => match (sketch_key, curve_shapes.split_last()) {
                (Some(key), Some(((_, SketchCurve::Line { start, end }), rest)))
                    if !rest.is_empty() =>
                {
                    let (a, b) = (*start, *end);
                    let d = [b[0] - a[0], b[1] - a[1]];
                    let l2 = d[0] * d[0] + d[1] * d[1];
                    if l2 <= 1e-24 {
                        Err("The mirror line has no length".to_owned())
                    } else {
                        let flip = |p: [f64; 2]| {
                            let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / l2;
                            let f = [a[0] + d[0] * t, a[1] + d[1] * t];
                            [2.0 * f[0] - p[0], 2.0 * f[1] - p[1]]
                        };
                        let copies: Vec<SketchCurve> =
                            rest.iter().map(|(_, s)| map_curve(s, &flip)).collect();
                        add_curves(design, key, &copies)
                    }
                }
                _ => Err("Select the curves, then the mirror line last".to_owned()),
            },
            FeatureDialog::SplitBody => match (split_body.first(), split_plane) {
                (Some(b), Some(plane)) => design
                    .add_split_body(*b, plane.origin, plane.normal())
                    .map(|_| ())
                    .map_err(|e| e.message().to_owned()),
                _ => Err("Select a body and a splitting plane".to_owned()),
            },
            FeatureDialog::Mirror
            | FeatureDialog::RectangularPattern { .. }
            | FeatureDialog::CircularPattern { .. } => pattern
                .apply(design, dialog, selected_plane, placement, with_unit)
                .map(|_| ()),
            FeatureDialog::Primitive {
                shape,
                values,
                operation,
            } => match placement {
                None => Err("Select a plane or planar face".to_owned()),
                Some(plane) => {
                    let texts: Vec<String> = values.iter().map(|v| with_unit(v)).collect();
                    let refs: Vec<&str> = texts.iter().map(String::as_str).collect();
                    design
                        .add_primitive(*shape, plane, &refs, operation.api_value())
                        .map(|_| ())
                        .map_err(|e| e.message().to_owned())
                }
            },
            FeatureDialog::Fillet { radius } => blend(design, false, &with_unit(radius)),
            FeatureDialog::Chamfer { distance } => blend(design, true, &with_unit(distance)),
            FeatureDialog::CreateSketch => Ok(()),
        })?;
        doc.selection.clear();
        Ok(())
    }
}

/// What the open feature command reads from the selection.
struct DialogInputs {
    /// The sketch profiles.
    profiles: Vec<(EntryKey, usize)>,
    /// The planar faces: point and outward normal.
    faces: Vec<([f64; 3], [f64; 3])>,
    /// The objects and directions of a pattern or mirror.
    pattern: patterns::Selection,
    /// The bodies of the selected faces, edges and vertices.
    picked_bodies: Vec<usize>,
    /// The bodies Split Body splits.
    split_body: Vec<usize>,
    /// The plane it splits them by.
    split_plane: Option<SketchPlane>,
    /// The curves of the open sketch.
    curves: Vec<usize>,
    /// The open sketch.
    sketch_key: Option<EntryKey>,
    /// The shapes of the curves.
    curve_shapes: Vec<(usize, SketchCurve)>,
    /// The ids of the selected body edges.
    edges: Vec<String>,
    /// The selected plane or planar face.
    selected_plane: Option<PlaceOn>,
    /// The frame of that plane.
    placement: Option<SketchPlane>,
}

/// The title of a feature command's dialog.
fn dialog_title(dialog: &FeatureDialog) -> String {
    crate::labels::label(match dialog {
        FeatureDialog::Extrude { .. } => "Extrude",
        FeatureDialog::Hole { .. } => "FusionHoleCommand",
        FeatureDialog::Fillet { .. } => "FusionFilletEdgesCommand",
        FeatureDialog::Chamfer { .. } => "FusionChamferCommand",
        FeatureDialog::RectangularPattern { .. } => "PatternRectangular",
        FeatureDialog::Mirror => "MirrorCommand",
        FeatureDialog::SketchCircularPattern { .. } => "CircularSketchPatternCommand",
        FeatureDialog::SketchRectangularPattern { .. } => "RectangularSketchPatternCommand",
        FeatureDialog::SketchMirror => "MirrorSketchCommand",
        FeatureDialog::SplitBody => "FusionSplitBodyCommand",
        FeatureDialog::Combine { .. } => "FusionCombineCommand",
        FeatureDialog::SketchDimension { .. } => "SketchDimension",
        FeatureDialog::Primitive { shape, .. } => match shape {
            PrimitiveShape::Box => "PrimitiveBox",
            PrimitiveShape::Cylinder => "PrimitiveCylinder",
            PrimitiveShape::Sphere => "PrimitiveSphere",
            PrimitiveShape::Torus => "PrimitiveTorus",
        },
        _ => "PatternCircular",
    })
}

/// A sketch curve with its points moved by `f` (a circle keeps its radius; `f` must keep
/// distances).
fn map_curve(c: &SketchCurve, f: &dyn Fn([f64; 2]) -> [f64; 2]) -> SketchCurve {
    match c {
        SketchCurve::Line { start, end } => SketchCurve::Line {
            start: f(*start),
            end: f(*end),
        },
        SketchCurve::Circle { center, radius } => SketchCurve::Circle {
            center: f(*center),
            radius: *radius,
        },
        SketchCurve::Polyline(p) => SketchCurve::Polyline(p.iter().map(|q| f(*q)).collect()),
    }
}

/// Adds sketch curves as one undo step.
fn add_curves(
    design: &mut cw_design::Design,
    key: EntryKey,
    curves: &[SketchCurve],
) -> Result<(), String> {
    let curves: Vec<SketchCurve> = curves
        .iter()
        .filter(|c| !matches!(c, SketchCurve::Polyline(_)))
        .cloned()
        .collect();
    design
        .add_sketch_curves(key, &curves)
        .map(|_| ())
        .map_err(|e| e.message().to_owned())
}

/// An angle as typed in degrees (a bare number, or with `deg`).
fn angle_degrees(t: &str) -> Option<f64> {
    t.trim().trim_end_matches("deg").trim().parse().ok()
}

/// A value with at most three decimals and no trailing zeros.
pub(crate) fn short(v: f64) -> String {
    format!("{v:.3}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .to_owned()
}

const fn operation_label(op: BodyOperation) -> &'static str {
    match op {
        BodyOperation::Join => "Join",
        BodyOperation::Cut => "Cut",
        BodyOperation::Intersect => "Intersect",
        BodyOperation::NewBody => "New Body",
    }
}

fn selection_text(n: usize) -> String {
    if n == 0 {
        "Select".to_owned()
    } else {
        format!("{n} selected")
    }
}

/// Where the ray under a screen point meets a sketch plane, in sketch space.
pub(crate) fn plane_point(
    plane: &SketchPlane,
    camera: &crate::camera::Camera,
    rect: ViewRect,
    px: [f64; 2],
) -> Option<[f64; 2]> {
    let (o, d) = viewport::ray(camera, rect, px);
    let n = plane.normal();
    let n = Vector3::new(n[0], n[1], n[2]);
    let denom = d.dot(n);
    if denom.abs() < 1e-12 {
        return None;
    }
    let t = o.vector_to(p3(plane.origin)).dot(n) / denom;
    let w = o + d * t;
    Some(plane.to_sketch([w.x, w.y, w.z]))
}

/// Whether two sketch points are within the pick tolerance of each other on the screen.
fn near(a: [f64; 2], b: [f64; 2], camera: &crate::camera::Camera, rect: ViewRect) -> bool {
    let tol = viewport::PICK_TOLERANCE * 2.0 * viewport::pixel_size(camera, rect);
    (a[0] - b[0]).hypot(a[1] - b[1]) <= tol
}

/// The type of the cached meshes: the bodies they were built from and the meshes.
pub type MeshCache = Option<(Rc<Vec<BRepBody>>, Rc<BodyMeshes>)>;

/// The placed meshes last built: from which raw meshes, with which placements.
pub type PlacedMeshCache = Option<(Rc<BodyMeshes>, Vec<Vec<[f64; 16]>>, Rc<BodyMeshes>)>;
