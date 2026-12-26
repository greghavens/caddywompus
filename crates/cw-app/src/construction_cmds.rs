//! The construction commands besides Offset Plane and Midplane: planes at an angle,
//! tangent, perpendicular, through two edges, through three points and along a path;
//! axes through a cylinder, normal to a face, through two planes, through two points and
//! through an edge; points at a vertex, through two edges, through three planes, at a
//! centre, at an edge and a plane and along a path. Each runs in the command dialog
//! palette: its selection fields fill from the selection in order, and OK adds the
//! construction as one undo step.
//!
//! Body faces, edges and vertices reach the design as references by value (their surface,
//! curve or position), so the construction keeps where it was made.

use cw_brep::BRepBody;
use cw_design::construction::{
    ConstructionEntity, CurveGeometry, EdgeRef, FaceRef, PathDistanceType, PlaneFrame,
    SurfaceGeometry, VertexRef,
};
use cw_design::{DesignError, ErrorCode, ValueInput};
use cw_geom::{Curve3D, Surface};
use eframe::egui;

use crate::shell::Shell;
use crate::viewport::{self, Source};

/// What a construction makes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Plane,
    Axis,
    Point,
}

/// The value field of a command, if any.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Value {
    None,
    /// An angle (degrees when a bare number is typed).
    Angle,
    /// A fraction of a path's length, 0 to 1.
    Proportion,
}

/// One command: its id, what it makes, its selection fields and its value field.
struct Spec {
    id: &'static str,
    kind: Kind,
    fields: &'static [&'static str],
    value: Value,
}

const SPECS: [Spec; 17] = [
    Spec {
        id: "ConstructionPlaneAtAngleCommand",
        kind: Kind::Plane,
        fields: &["Edge"],
        value: Value::Angle,
    },
    Spec {
        id: "ConstructionTangentPlaneCommand",
        kind: Kind::Plane,
        fields: &["Face"],
        value: Value::Angle,
    },
    Spec {
        id: "ConstructionPlanePerpendicularToPlaneCommand",
        kind: Kind::Plane,
        fields: &["Face", "Object"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPlaneFromTwoEdgesCommand",
        kind: Kind::Plane,
        fields: &["Edge 1", "Edge 2"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPlaneFromThreePointsCommand",
        kind: Kind::Plane,
        fields: &["Point 1", "Point 2", "Point 3"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPlaneAlongPathCommand",
        kind: Kind::Plane,
        fields: &["Path"],
        value: Value::Proportion,
    },
    Spec {
        id: "ConstructionAxisThroughCylinderCommand",
        kind: Kind::Axis,
        fields: &["Face"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionAxisNormalToFaceCommand",
        kind: Kind::Axis,
        fields: &["Face", "Point"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionAxisFromTwoPlanesCommand",
        kind: Kind::Axis,
        fields: &["Plane 1", "Plane 2"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionAxisThroughTwoPointsCommand",
        kind: Kind::Axis,
        fields: &["Point 1", "Point 2"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionAxisThroughEdgeCommand",
        kind: Kind::Axis,
        fields: &["Edge"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPointFromPointCommand",
        kind: Kind::Point,
        fields: &["Point"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPointThroughTwoEdgesCommand",
        kind: Kind::Point,
        fields: &["Edge 1", "Edge 2"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPointFromThreePlanesCommand",
        kind: Kind::Point,
        fields: &["Plane 1", "Plane 2", "Plane 3"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPointFromCircleOrSphereCommand",
        kind: Kind::Point,
        fields: &["Face/Edge"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPointAtEdgeAndPlaneCommand",
        kind: Kind::Point,
        fields: &["Edge", "Plane"],
        value: Value::None,
    },
    Spec {
        id: "ConstructionPointAlongPathCommand",
        kind: Kind::Point,
        fields: &["Path"],
        value: Value::Proportion,
    },
];

/// The commands this module runs.
pub const IDS: [&str; 17] = [
    SPECS[0].id,
    SPECS[1].id,
    SPECS[2].id,
    SPECS[3].id,
    SPECS[4].id,
    SPECS[5].id,
    SPECS[6].id,
    SPECS[7].id,
    SPECS[8].id,
    SPECS[9].id,
    SPECS[10].id,
    SPECS[11].id,
    SPECS[12].id,
    SPECS[13].id,
    SPECS[14].id,
    SPECS[15].id,
    SPECS[16].id,
];

/// An open construction dialog: the command and its value as typed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ConstructionDialog {
    id: &'static str,
    value: String,
}

fn spec(id: &str) -> Option<&'static Spec> {
    SPECS.iter().find(|s| s.id == id)
}

impl Shell {
    /// Opens the dialog of `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_construction_command(&mut self, id: &str) -> bool {
        let Some(spec) = spec(id) else {
            return false;
        };
        self.construction_dialog = Some(ConstructionDialog {
            id: spec.id,
            value: "0".to_owned(),
        });
        true
    }

    /// Draws the open construction dialog in the command dialog palette.
    pub(crate) fn construction_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.construction_dialog.take() else {
            return;
        };
        let Some(spec) = spec(dialog.id) else {
            return;
        };
        let picked = selected_entities(self);
        let title = crate::labels::label(spec.id);
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.0))
            .id(egui::Id::unique("construction-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("construction-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        for (i, field) in spec.fields.iter().enumerate() {
                            ui.label(*field);
                            ui.label(if i < picked.len() {
                                "1 selected"
                            } else {
                                "Select"
                            });
                            ui.end_row();
                        }
                        match spec.value {
                            Value::None => {}
                            Value::Angle => {
                                ui.label("Angle");
                                ui.horizontal(|ui| {
                                    ui.text_edit_singleline(&mut dialog.value);
                                    ui.label("deg");
                                });
                                ui.end_row();
                            }
                            Value::Proportion => {
                                ui.label("Distance");
                                ui.text_edit_singleline(&mut dialog.value);
                                ui.end_row();
                            }
                        }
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
            self.construction_dialog = Some(dialog);
            return;
        }
        match self.add_construction(spec, &dialog.value, &picked) {
            Ok(()) => {
                if let Some(doc) = self.app.documents.active_mut() {
                    doc.selection.clear();
                }
            }
            Err(e) => {
                self.status = format!("{title}: {}", e.message());
                self.construction_dialog = Some(dialog);
            }
        }
    }

    fn add_construction(
        &mut self,
        spec: &Spec,
        value: &str,
        picked: &[ConstructionEntity],
    ) -> Result<(), DesignError> {
        if picked.len() < spec.fields.len() {
            return Err(DesignError::new(
                ErrorCode::BadApiCall,
                format!("Select {}", spec.fields[picked.len()]),
            ));
        }
        let Some(doc) = self.app.documents.active_mut() else {
            return Ok(());
        };
        let design = doc.design_mut();
        let root = design.active_component();
        let value = value.trim();
        let angle = ValueInput::Expression(if value.parse::<f64>().is_ok() {
            format!("{value} deg")
        } else {
            value.to_owned()
        });
        let fraction = ValueInput::Expression(value.to_owned());
        let p = |i: usize| &picked[i];
        match spec.kind {
            Kind::Plane => {
                let mut input = design.create_construction_plane_input(root, None)?;
                match spec.id {
                    "ConstructionPlaneAtAngleCommand" => {
                        input.set_by_angle(design, p(0), &angle, None)?;
                    }
                    "ConstructionTangentPlaneCommand" => {
                        input.set_by_tangent(design, p(0), &angle, None)?;
                    }
                    "ConstructionPlanePerpendicularToPlaneCommand" => {
                        input.set_by_perpendicular_to_plane(
                            design,
                            p(0),
                            None,
                            Some(p(1)),
                            false,
                        )?;
                    }
                    "ConstructionPlaneFromTwoEdgesCommand" => {
                        input.set_by_two_edges(design, p(0), p(1))?;
                    }
                    "ConstructionPlaneFromThreePointsCommand" => {
                        input.set_by_three_points(design, p(0), p(1), p(2))?;
                    }
                    _ => {
                        input.set_by_path(
                            design,
                            p(0),
                            PathDistanceType::Proportional,
                            &fraction,
                        )?;
                    }
                }
                design.add_construction_plane(&input)?;
            }
            Kind::Axis => {
                let mut input = design.create_construction_axis_input(root, None)?;
                match spec.id {
                    "ConstructionAxisThroughCylinderCommand" => {
                        input.set_by_circular_face(design, p(0))?;
                    }
                    "ConstructionAxisNormalToFaceCommand" => {
                        input.set_by_normal_to_face_at_point(design, p(0), p(1))?;
                    }
                    "ConstructionAxisFromTwoPlanesCommand" => {
                        input.set_by_two_planes(design, p(0), p(1))?;
                    }
                    "ConstructionAxisThroughTwoPointsCommand" => {
                        input.set_by_two_points(design, p(0), p(1))?;
                    }
                    _ => {
                        input.set_by_edge(design, p(0))?;
                    }
                }
                design.add_construction_axis(&input)?;
            }
            Kind::Point => {
                let mut input = design.create_construction_point_input(root, None)?;
                match spec.id {
                    "ConstructionPointFromPointCommand" => {
                        input.set_by_point(design, p(0))?;
                    }
                    "ConstructionPointThroughTwoEdgesCommand" => {
                        input.set_by_two_edges(design, p(0), p(1))?;
                    }
                    "ConstructionPointFromThreePlanesCommand" => {
                        input.set_by_three_planes(design, p(0), p(1), p(2))?;
                    }
                    "ConstructionPointFromCircleOrSphereCommand" => {
                        input.set_by_center(design, p(0))?;
                    }
                    "ConstructionPointAtEdgeAndPlaneCommand" => {
                        input.set_by_edge_plane(design, p(0), p(1))?;
                    }
                    _ => {
                        input.set_by_path(
                            design,
                            p(0),
                            PathDistanceType::Proportional,
                            &fraction,
                        )?;
                    }
                }
                design.add_construction_point(&input)?;
            }
        }
        Ok(())
    }
}

/// The selected construction entities of the active design, in selection order: its
/// construction planes, axes and points, and body faces, edges and vertices.
pub(crate) fn selected_entities(shell: &Shell) -> Vec<ConstructionEntity> {
    let Some(doc) = shell.app.documents.active() else {
        return Vec::new();
    };
    let design = doc.design();
    let prims = viewport::construction_scene(design);
    let bodies = design.solid_bodies();
    doc.selection
        .iter()
        .filter_map(|s| {
            let id = s.entity.id();
            if let Some(k) = prims
                .iter()
                .find(|p| p.entity.as_ref().is_some_and(|e| e.id() == id))
                .and_then(|p| match &p.source {
                    Source::Construction(k) => Some(k.clone()),
                    _ => None,
                })
            {
                return Some(ConstructionEntity::Construction(k));
            }
            body_entity(&bodies, id)
        })
        .collect()
}

/// A body face (`face:b:f`), edge (`edge:b:e`) or vertex (`vertex:b:v`) as a construction
/// reference by value.
#[must_use]
pub fn body_entity(bodies: &[BRepBody], id: &str) -> Option<ConstructionEntity> {
    let mut parts = id.split(':');
    let kind = parts.next()?;
    let b: usize = parts.next()?.parse().ok()?;
    let n: usize = parts.next()?.parse().ok()?;
    let body = bodies.get(b)?;
    let topo = body.topology();
    let index = u32::try_from(n).ok()?;
    match kind {
        "face" => {
            let face_id = *body.faces().get(n)?;
            let face = topo.face(face_id)?;
            let reversed = body.is_param_reversed(face_id);
            let surface = surface_geometry(&face.surface)?;
            let points = crate::bodies::face_points(body, face_id);
            let centroid = mean(&points)?;
            let on = points.first().copied().unwrap_or(centroid);
            Some(ConstructionEntity::Face(FaceRef {
                body: None,
                id: index,
                surface,
                reversed,
                point_on_face: on,
                centroid,
                axial_extent: None,
                edge_ids: Vec::new(),
                boundary: Vec::new(),
                context: Vec::new(),
            }))
        }
        "edge" => {
            let edge_id = *body.edges().get(n)?;
            let edge = topo.edge(edge_id)?;
            let (a, z) = (topo.vertex(edge.start)?.point, topo.vertex(edge.end)?.point);
            Some(ConstructionEntity::Edge(EdgeRef {
                body: None,
                id: index,
                curve: curve_geometry(edge.curve.as_ref()?, [a.x, a.y, a.z], [z.x, z.y, z.z])?,
                context: Vec::new(),
            }))
        }
        "vertex" => {
            let v = topo.vertex(*body.vertices().get(n)?)?;
            Some(ConstructionEntity::Vertex(VertexRef {
                body: None,
                id: index,
                point: [v.point.x, v.point.y, v.point.z],
                context: Vec::new(),
            }))
        }
        _ => None,
    }
}

fn mean(points: &[[f64; 3]]) -> Option<[f64; 3]> {
    if points.is_empty() {
        return None;
    }
    #[allow(clippy::cast_precision_loss)]
    let n = points.len() as f64;
    let mut s = [0.0; 3];
    for p in points {
        for k in 0..3 {
            s[k] += p[k] / n;
        }
    }
    Some(s)
}

fn v3(v: cw_math::Vector3) -> [f64; 3] {
    [v.x, v.y, v.z]
}

fn p3(p: cw_math::Point3) -> [f64; 3] {
    [p.x, p.y, p.z]
}

/// The construction form of a kernel surface (planes, cylinders, cones, spheres and
/// tori).
fn surface_geometry(surface: &Surface) -> Option<SurfaceGeometry> {
    Some(match surface {
        Surface::Plane(plane) => {
            let n = plane.normal();
            let u = plane.u_direction();
            let v = n.cross(u);
            SurfaceGeometry::Plane(PlaneFrame::from_axes(p3(plane.origin()), v3(u), v3(v))?)
        }
        Surface::Cylinder(c) => {
            let (o, a, r) = c.get_data();
            SurfaceGeometry::Cylinder {
                origin: p3(o),
                axis: v3(a),
                radius: r,
            }
        }
        Surface::Cone(c) => {
            let (o, a, r, h) = c.get_data();
            SurfaceGeometry::Cone {
                origin: p3(o),
                axis: v3(a),
                radius: r,
                half_angle: h,
            }
        }
        Surface::Sphere(s) => {
            let (o, r) = s.get_data();
            SurfaceGeometry::Sphere {
                center: p3(o),
                radius: r,
            }
        }
        Surface::Torus(t) => {
            let (o, a, major, minor) = t.get_data();
            SurfaceGeometry::Torus {
                center: p3(o),
                axis: v3(a),
                major_radius: major,
                minor_radius: minor,
            }
        }
        _ => return None,
    })
}

/// The construction form of a kernel edge curve between its end points (lines, arcs and
/// circles).
fn curve_geometry(curve: &Curve3D, start: [f64; 3], end: [f64; 3]) -> Option<CurveGeometry> {
    Some(match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => CurveGeometry::Line { start, end },
        Curve3D::Circle(c) => {
            let (center, normal, radius) = c.get_data();
            CurveGeometry::Circle {
                center: p3(center),
                normal: v3(normal),
                reference: v3(c.reference_vector()),
                radius,
            }
        }
        Curve3D::Arc(a) => {
            let (center, normal, reference, radius, start_angle, end_angle) = a.get_data();
            CurveGeometry::Arc {
                center: p3(center),
                normal: v3(normal),
                reference: v3(reference),
                radius,
                start_angle,
                end_angle,
            }
        }
        _ => return None,
    })
}
