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

#[cfg(test)]
impl ConstructionDialog {
    /// Types the value.
    pub(crate) fn set_value(&mut self, value: &str) {
        self.value = value.to_owned();
    }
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
        let heading = self.dialog_heading(&title);
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(egui::RichText::new(heading).size(11.0))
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
        if let Err(message) = self.apply_construction_dialog(&dialog) {
            self.status = format!("{title}: {message}");
            self.construction_dialog = Some(dialog);
        }
    }

    /// Applies a construction dialog to the selection; the selection clears when it
    /// succeeds. While a plane, axis or point is being edited the dialog changes it.
    pub(crate) fn apply_construction_dialog(
        &mut self,
        dialog: &ConstructionDialog,
    ) -> Result<(), String> {
        let spec = spec(dialog.id).ok_or("unknown construction command")?;
        let picked = selected_entities(self);
        let doc = self.app.documents.active_mut().ok_or("no design is open")?;
        doc.design_mut().redefine_feature(&[], |design| {
            add_construction(design, spec, &dialog.value, &picked)
                .map_err(|e| e.message().to_owned())
        })?;
        doc.selection.clear();
        Ok(())
    }

    /// Opens the dialog that makes a plane, axis or point with the inputs of its
    /// definition; the entities among them that are there to select.
    pub(crate) fn refill_construction(
        &mut self,
        setting: &cw_design::construction::defs::DefinitionSetting,
    ) -> Result<Vec<crate::selection::Selection>, String> {
        use cw_design::construction::defs::DefinitionSetting as D;
        use cw_design::construction::input::{
            AxisSetting as A, PlaneSetting as P, PointSetting as Q,
        };
        let text = |v: &ValueInput| match v {
            ValueInput::Expression(e) => e.clone(),
            ValueInput::Real(r) => r.to_string(),
            ValueInput::Boolean(b) => b.to_string(),
        };
        let none = || "0".to_owned();
        let (id, inputs, value) = match setting {
            D::Plane(P::Offset { planar, offset }) => {
                self.design_dialog = Some(crate::design_cmds::DesignDialog::OffsetPlane {
                    distance: text(offset),
                });
                return Ok(self.entity_picks(&[planar]));
            }
            D::Plane(P::TwoPlanes { one, two }) => {
                self.design_dialog = Some(crate::design_cmds::DesignDialog::Midplane);
                return Ok(self.entity_picks(&[one, two]));
            }
            D::Plane(P::Angle { linear, angle, .. }) => {
                ("ConstructionPlaneAtAngleCommand", vec![linear], text(angle))
            }
            D::Plane(P::AngleOnCurvedFace { face, angle, .. }) => {
                ("ConstructionPlaneAtAngleCommand", vec![face], text(angle))
            }
            D::Plane(P::Tangent { face, angle, .. }) => {
                ("ConstructionTangentPlaneCommand", vec![face], text(angle))
            }
            D::Plane(P::PerpendicularToPlane {
                planar,
                reference: Some(reference),
                ..
            }) => (
                "ConstructionPlanePerpendicularToPlaneCommand",
                vec![planar, reference],
                none(),
            ),
            D::Plane(P::TwoEdges { one, two }) => (
                "ConstructionPlaneFromTwoEdgesCommand",
                vec![one, two],
                none(),
            ),
            D::Plane(P::ThreePoints { one, two, three }) => (
                "ConstructionPlaneFromThreePointsCommand",
                vec![one, two, three],
                none(),
            ),
            D::Plane(P::Path {
                path,
                distance_type: PathDistanceType::Proportional,
                distance,
            }) => (
                "ConstructionPlaneAlongPathCommand",
                vec![path],
                text(distance),
            ),
            D::Axis(A::CircularFace(face)) => {
                ("ConstructionAxisThroughCylinderCommand", vec![face], none())
            }
            D::Axis(A::NormalToFaceAtPoint { face, point }) => (
                "ConstructionAxisNormalToFaceCommand",
                vec![face, point],
                none(),
            ),
            D::Axis(A::TwoPlanes { one, two }) => (
                "ConstructionAxisFromTwoPlanesCommand",
                vec![one, two],
                none(),
            ),
            D::Axis(A::TwoPoints { one, two }) => (
                "ConstructionAxisThroughTwoPointsCommand",
                vec![one, two],
                none(),
            ),
            D::Axis(A::Edge(edge)) => ("ConstructionAxisThroughEdgeCommand", vec![edge], none()),
            D::Point(Q::Point(point)) => ("ConstructionPointFromPointCommand", vec![point], none()),
            D::Point(Q::TwoEdges { one, two }) => (
                "ConstructionPointThroughTwoEdgesCommand",
                vec![one, two],
                none(),
            ),
            D::Point(Q::ThreePlanes { one, two, three }) => (
                "ConstructionPointFromThreePlanesCommand",
                vec![one, two, three],
                none(),
            ),
            D::Point(Q::Center(entity)) => (
                "ConstructionPointFromCircleOrSphereCommand",
                vec![entity],
                none(),
            ),
            D::Point(Q::EdgePlane { edge, plane }) => (
                "ConstructionPointAtEdgeAndPlaneCommand",
                vec![edge, plane],
                none(),
            ),
            D::Point(Q::Path {
                path,
                distance_type: PathDistanceType::Proportional,
                distance,
            }) => (
                "ConstructionPointAlongPathCommand",
                vec![path],
                text(distance),
            ),
            _ => return Err("the dialog cannot show how this was made".to_owned()),
        };
        let picks = self.entity_picks(&inputs);
        self.construction_dialog = Some(ConstructionDialog { id, value });
        Ok(picks)
    }

    /// The selections of construction inputs: construction entities, and the body faces,
    /// edges and vertices that are the ones the input names.
    fn entity_picks(&self, inputs: &[&ConstructionEntity]) -> Vec<crate::selection::Selection> {
        use crate::selection::{EntityRef, Selection};
        use cw_design::construction::PathMember;
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let design = doc.design();
        let scene = viewport::construction_scene(design);
        let bodies = design.solid_bodies();
        let find = |wanted: &ConstructionEntity| {
            bodies.iter().enumerate().find_map(|(b, body)| {
                let kinds = [
                    ("face", "PlanarFaces", body.faces().len()),
                    ("edge", "LinearEdges", body.edges().len()),
                    ("vertex", "Vertices", body.vertices().len()),
                ];
                kinds.into_iter().find_map(|(kind, category, count)| {
                    (0..count)
                        .map(|i| format!("{kind}:{b}:{i}"))
                        .find_map(|id| {
                            (body_entity(&bodies, &id).as_ref() == Some(wanted))
                                .then(|| Selection::new(EntityRef::new(category, id), None))
                        })
                })
            })
        };
        inputs
            .iter()
            .filter_map(|input| match input {
                ConstructionEntity::Construction(k) => scene
                    .iter()
                    .find(|p| p.source == Source::Construction(k.clone()))
                    .and_then(|p| p.entity.clone())
                    .map(|e| Selection::new(e, None)),
                ConstructionEntity::Path(members) => match members.as_slice() {
                    [PathMember::Edge(e)] => find(&ConstructionEntity::Edge(e.clone())),
                    _ => None,
                },
                other => find(other),
            })
            .collect()
    }
}

fn add_construction(
    design: &mut cw_design::Design,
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
                    input.set_by_perpendicular_to_plane(design, p(0), None, Some(p(1)), false)?;
                }
                "ConstructionPlaneFromTwoEdgesCommand" => {
                    input.set_by_two_edges(design, p(0), p(1))?;
                }
                "ConstructionPlaneFromThreePointsCommand" => {
                    input.set_by_three_points(design, p(0), p(1), p(2))?;
                }
                _ => {
                    input.set_by_path(design, p(0), PathDistanceType::Proportional, &fraction)?;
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
                    input.set_by_path(design, p(0), PathDistanceType::Proportional, &fraction)?;
                }
            }
            design.add_construction_point(&input)?;
        }
    }
    Ok(())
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
