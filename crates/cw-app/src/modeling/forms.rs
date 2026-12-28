//! Control cage edits live in the active document until Finish Form.
//! The timeline records the complete edit as one feature operation.
use super::*;
use cw_math::{Matrix4, Point3, Vector3};
use cw_tspline::{
    BodiesOwner, EditFormInput, Entity, FormFeatureHandle, FormSubdivideInput, ShapeInput,
    TsplineBodies, TsplineError,
};

const START: &str = "TSplineBaseFeatureCreationCommand";
pub(crate) const FINISH: &str = "TSplineBaseFeatureStop";
const MOVE: &str = "TSplineEditCommand";
const EXTRUDE: &str = "TSplineExtrudeCommand";
const SUBDIVIDE: &str = "TSplineSubsetCmd";
const INSERT_EDGE: &str = "TSplineInsertEdgeCommand";
const INSERT_POINT: &str = "TSplineInsertPointCommand";
const ADD_FACE: &str = "TSplineAppendFaceCommand";
const FREEZE: &str = "TSplineFreezeCmd";
const THAW: &str = "TSplineUnFreezeCmd";
const CREASE: &str = "TSplineCreasedEdgeCommand";
const UNCREASE: &str = "TSplineUnCreaseEdgeCmd";
const BOX: &str = "TSplinePrimitiveBoxCommand";
const CYLINDER: &str = "TSplinePrimitiveCylinderCommand";
const PLANE: &str = "TSplinePrimitivePlaneCommand";
const TORUS: &str = "TSplinePrimitiveTorusCommand";
const BALL: &str = "TSplinePrimitiveQuadBallCommand";
const SPHERE: &str = "TSplinePrimitiveSphereCommand";
pub(crate) const IDS: &[&str] = &[
    START,
    FINISH,
    MOVE,
    EXTRUDE,
    SUBDIVIDE,
    INSERT_EDGE,
    INSERT_POINT,
    ADD_FACE,
    FREEZE,
    THAW,
    CREASE,
    UNCREASE,
    BOX,
    CYLINDER,
    PLANE,
    TORUS,
    BALL,
    SPHERE,
];

pub(crate) struct Session {
    feature: Option<EntryKey>,
    owner: cw_design::ComponentKey,
    bodies: TsplineBodies,
    dialog: Option<Dialog>,
    undo: Vec<Change>,
    redo: Vec<Change>,
}

// The kernel groups manager calls across bodies. A desktop command can
// also append a primitive or group several single-edge transactions.
struct Change {
    command: &'static str,
    transactions: usize,
    detached: Option<Box<cw_tspline::TsplineBody>>,
}

struct Dialog {
    command: &'static str,
    values: Vec<f64>,
    counts: Vec<u32>,
    fraction: f64,
    exact: bool,
}

fn lengths(id: &str) -> &'static [&'static str] {
    match id {
        BOX => &["Length", "Width", "Height"],
        PLANE => &["Length", "Width"],
        CYLINDER => &["Diameter", "Height"],
        BALL | SPHERE => &["Diameter"],
        TORUS => &["Major Diameter", "Minor Diameter"],
        MOVE | EXTRUDE => &["X Distance", "Y Distance", "Z Distance"],
        _ => &[],
    }
}
fn counts(id: &str) -> &'static [&'static str] {
    match id {
        BOX => &["Length Faces", "Width Faces", "Height Faces"],
        PLANE | SUBDIVIDE => &["Length Faces", "Width Faces"],
        CYLINDER => &["Diameter Faces", "Height Faces"],
        SPHERE => &["Longitude Faces", "Latitude Faces"],
        BALL => &["Faces"],
        TORUS => &["Major Faces", "Minor Faces"],
        _ => &[],
    }
}
fn failed(e: TsplineError) -> String {
    e.message().to_owned()
}
fn accepted((ok, error): (bool, Option<TsplineError>)) -> Result<(), String> {
    if let Some(e) = error {
        return Err(failed(e));
    }
    if ok {
        Ok(())
    } else {
        Err("The form edit was rejected".into())
    }
}
impl Dialog {
    fn new(command: &'static str) -> Self {
        let counts = match command {
            CYLINDER => vec![8, 2],
            SPHERE => vec![8, 4],
            TORUS => vec![8, 4],
            _ => vec![2; counts(command).len()],
        };
        Self {
            command,
            values: vec![0.; lengths(command).len()],
            counts,
            fraction: 0.5,
            exact: false,
        }
    }
    fn shape(
        &self,
        b: &TsplineBodies,
        plane: SketchPlane,
        unit: f64,
    ) -> Result<ShapeInput, String> {
        let [x, y, z] = plane.origin;
        let origin = Some(Point3::new(x, y, z));
        let [x, y, z] = plane.x_axis;
        let axis = Some(Vector3::new(x, y, z));
        let [x, y, z] = plane.y_axis;
        let up = Some(Vector3::new(x, y, z));
        let v = |i: usize| self.values[i] * unit;
        let n = &self.counts;
        let (input, valid) = match self.command {
            BOX => {
                let mut q = b
                    .create_box_input(origin, axis, up, v(0), v(1), v(2))
                    .map_err(failed)?;
                let ok = q.set_x_face_count(n[0])
                    && q.set_y_face_count(n[1])
                    && q.set_z_face_count(n[2]);
                (ShapeInput::Box(q), ok)
            }
            PLANE => {
                let mut q = b
                    .create_plane_input(origin, axis, up, v(0), v(1))
                    .map_err(failed)?;
                let ok = q.set_x_face_count(n[0]) && q.set_y_face_count(n[1]);
                (ShapeInput::Plane(q), ok)
            }
            CYLINDER => {
                let mut q = b
                    .create_cylinder_input(origin, axis, up, v(0) / 2., v(1))
                    .map_err(failed)?;
                let ok = q.set_radial_face_count(n[0]) && q.set_length_face_count(n[1]);
                (ShapeInput::Cylinder(q), ok)
            }
            SPHERE => {
                let mut q = b
                    .create_sphere_input(origin, axis, up, v(0) / 2.)
                    .map_err(failed)?;
                let ok = q.set_longitude_face_count(n[0]) && q.set_latitude_face_count(n[1]);
                (ShapeInput::Sphere(q), ok)
            }
            TORUS => {
                let mut q = b
                    .create_torus_input(origin, axis, up, v(0) / 2., v(1) / 2.)
                    .map_err(failed)?;
                let ok = q.set_major_face_count(n[0]) && q.set_minor_face_count(n[1]);
                (ShapeInput::Torus(q), ok)
            }
            BALL => {
                let mut q = b
                    .create_quadball_input(origin, axis, up, v(0) / 2.)
                    .map_err(failed)?;
                let ok = q.set_face_count(n[0]);
                (ShapeInput::Quadball(q), ok)
            }
            _ => unreachable!(),
        };
        if !valid {
            return Err("Invalid face count".into());
        }
        Ok(input)
    }
}

pub(crate) fn scene(session: &Session) -> Vec<Primitive> {
    let mut out = Vec::new();
    for (i, body) in session.bodies.bodies().iter().enumerate() {
        if !body.is_visible() {
            continue;
        }
        let c = body.cage();
        let mut add = |shape, filter, kind, index| {
            out.push(Primitive {
                source: Source::Form,
                shape,
                entity: Some(EntityRef::new(filter, format!("form:{i}:{kind}:{index}"))),
            });
        };
        for v in c.vertices() {
            add(
                Shape::Point(v.position()),
                "TSplineVertices",
                "v",
                v.id().index(),
            )
        }
        for e in c.edges() {
            if let (Some(a), Some(b)) = (c.vertex(e.start()), c.vertex(e.end())) {
                add(
                    Shape::Line(a.position(), b.position()),
                    "TSplineEdges",
                    "e",
                    e.id().index(),
                );
            }
        }
        for f in c.faces() {
            let points = f
                .vertices()
                .iter()
                .filter_map(|&id| c.vertex(id).map(|v| v.position()))
                .collect();
            add(Shape::Polygon(points), "TSplineFaces", "f", f.id().index());
        }
    }
    out
}

impl Session {
    pub(crate) fn modified(&self) -> bool {
        !self.undo.is_empty()
    }

    pub(crate) fn history_label(&self, undo: bool) -> Option<String> {
        let list = if undo { &self.undo } else { &self.redo };
        list.last()
            .map(|change| crate::labels::label(change.command))
    }
    pub(crate) fn history(&mut self, undo: bool) -> bool {
        let (from, to) = if undo {
            (&mut self.undo, &mut self.redo)
        } else {
            (&mut self.redo, &mut self.undo)
        };
        let Some(mut change) = from.pop() else {
            return false;
        };
        if change.transactions == 0 {
            if undo {
                change.detached = self.bodies.pop_body().map(Box::new);
            } else if let Some(b) = change.detached.take() {
                self.bodies
                    .restore_body(*b)
                    .expect("body belongs to this form session");
            }
        } else {
            for _ in 0..change.transactions {
                if undo {
                    self.bodies.undo();
                } else {
                    self.bodies.redo();
                }
            }
        }
        to.push(change);
        true
    }
    fn selected(&self, sel: &crate::selection::Selections) -> Result<Vec<Entity>, String> {
        let mut entities = Vec::new();
        for choice in sel.iter() {
            let Some(id) = choice.entity.id().strip_prefix("form:") else {
                continue;
            };
            let mut fields = id.split(':');
            let Some(b) = fields
                .next()
                .and_then(|n| n.parse::<usize>().ok())
                .and_then(|i| self.bodies.bodies().get(i))
            else {
                continue;
            };
            let kind = fields.next();
            let Some(slot) = fields.next().and_then(|n| n.parse().ok()) else {
                continue;
            };
            let c = b.cage();
            let e = match kind {
                Some("v") => c.vertex_id(slot).map(Entity::vertex),
                Some("e") => c.edge_id(slot).map(Entity::edge),
                Some("f") => c.face_id(slot).map(Entity::face),
                _ => None,
            };
            if let Some(e) = e {
                entities.push(e)
            }
        }
        if entities.is_empty() {
            return Err("Select control cage entities".into());
        }
        Ok(entities)
    }
    fn apply(
        &mut self,
        dialog: &Dialog,
        plane: Option<SketchPlane>,
        unit: f64,
        selection: &crate::selection::Selections,
    ) -> Result<(), String> {
        let mut transactions = 1;
        match dialog.command {
            MOVE | EXTRUDE => {
                let entities = self.selected(selection)?;
                let [x, y, z] = std::array::from_fn(|i| dialog.values[i] * unit);
                let mut input =
                    EditFormInput::new(entities, Matrix4::from_translation(Vector3::new(x, y, z)))
                        .map_err(failed)?;
                input.is_extrude = dialog.command == EXTRUDE;
                accepted(self.bodies.manager().edit_form(&input))
            }
            SUBDIVIDE => {
                let faces = self.selected(selection)?;
                let input = FormSubdivideInput::new(faces, dialog.counts[0], dialog.counts[1])
                    .map_err(failed)?;
                accepted(self.bodies.manager().subdivide(&input))
            }
            INSERT_EDGE => {
                let edges = self.selected(selection)?;
                let mut input =
                    cw_tspline::FormInsertEdgeInput::new(edges, dialog.fraction).map_err(failed)?;
                input.set_insertion_mode_value(i32::from(dialog.exact));
                let (created, error) = self.bodies.manager().insert_edge(&input);
                accepted((!created.is_empty(), error))
            }
            INSERT_POINT => {
                let picks = self.selected(selection)?;
                let mut input = cw_tspline::FormInsertPointInput::new();
                input.set_insertion_mode_value(i32::from(dialog.exact));
                let mut manager = self.bodies.manager();
                for e in picks {
                    let result = match e.target {
                        cw_tspline::EntityTarget::Edge(_) => {
                            input.add_edge_point_at_fraction(&manager, &e, dialog.fraction)
                        }
                        cw_tspline::EntityTarget::Vertex(_) => input.add_vertex(&manager, &e),
                        _ => return Err("Select edges or vertices".into()),
                    };
                    accepted(result)?;
                }
                let (created, error) = manager.insert_point(&input);
                accepted((!created.is_empty(), error))
            }
            ADD_FACE => {
                let corners = self
                    .selected(selection)?
                    .into_iter()
                    .map(|e| match e.target {
                        cw_tspline::EntityTarget::Vertex(id) => {
                            Ok(cw_tspline::FaceCorner::Vertex(id))
                        }
                        _ => Err("Select cage vertices"),
                    })
                    .collect::<Result<Vec<_>, _>>()?;
                let input = cw_tspline::FormAddFaceInput::new(corners).map_err(failed)?;
                let (face, error) = self.bodies.manager().add_face(&input);
                accepted((face.is_some(), error))
            }
            CREASE | UNCREASE | FREEZE | THAW => {
                let picks = self.selected(selection)?;
                let mut actions = Vec::new();
                for e in picks {
                    let i = self
                        .bodies
                        .bodies()
                        .iter()
                        .position(|b| match e.target {
                            cw_tspline::EntityTarget::Edge(edge) => b.edge(edge).is_some(),
                            cw_tspline::EntityTarget::Face(face)
                                if matches!(dialog.command, FREEZE | THAW) =>
                            {
                                b.face(face).is_some()
                            }
                            cw_tspline::EntityTarget::Vertex(v)
                                if matches!(dialog.command, FREEZE | THAW) =>
                            {
                                b.vertex(v).is_some()
                            }
                            _ => false,
                        })
                        .ok_or("Invalid control cage selection")?;
                    actions.push((i, e.target));
                }
                transactions = actions.len();
                for (i, target) in actions {
                    let b = &mut self.bodies.bodies_mut()[i];
                    if matches!(dialog.command, FREEZE | THAW) {
                        accepted(b.set_is_immobilized(target, dialog.command == FREEZE))?;
                    } else if let cw_tspline::EntityTarget::Edge(edge) = target {
                        accepted(b.set_edge_is_creased(edge, dialog.command == CREASE))?;
                    }
                }
                Ok(())
            }
            _ => {
                transactions = 0;
                let shape = dialog.shape(
                    &self.bodies,
                    plane.ok_or("Select a plane or planar face")?,
                    unit,
                )?;
                self.bodies
                    .add_by_shape_input(Some(&shape))
                    .map_err(failed)?;
                Ok(())
            }
        }?;
        if !self.redo.is_empty() {
            self.redo.clear();
            self.bodies.discard_redo();
        }
        self.undo.push(Change {
            command: dialog.command,
            transactions,
            detached: None,
        });
        Ok(())
    }
    pub(crate) fn finish(&self, d: &mut cw_design::Design) -> Result<(), String> {
        if !self.modified() {
            return Ok(());
        }
        d.finish_form_edit(self.owner, self.feature, &self.bodies)
            .map_err(|e| e.message().to_owned())
    }

    pub(crate) fn recovery_design(
        &self,
        design: &cw_design::Design,
    ) -> cw_design::DesignResult<cw_design::Design> {
        design.snapshot_with_form(self.owner, self.feature, &self.bodies)
    }
}
impl Shell {
    pub(crate) fn editing_form(&self) -> bool {
        self.app
            .documents
            .active()
            .is_some_and(|d| d.form.is_some())
    }

    fn start_form(&mut self) -> Result<(), String> {
        let selected = self.selected_features();
        let Some(doc) = self.app.documents.active_mut() else {
            return Err("Open a design".into());
        };
        if doc.form.is_some() {
            return Ok(());
        }
        let d = doc.design();
        let feature = selected.into_iter().find(|&key| {
            matches!(
                d.entry_kind(key),
                Some(cw_design::types::EntryKind::Feature(
                    cw_features::FeatureClass::Form
                ))
            )
        });
        let bodies = match feature {
            None if d.design_type() == cw_design::DesignType::Direct => d
                .component_forms(d.active_component())
                .map_err(|e| e.message().to_owned())?,
            Some(k) => d.form_bodies(k).map_err(|e| e.message().to_owned())?,
            None => TsplineBodies::new(
                cw_tspline::Design::new(false),
                BodiesOwner::FormFeature(FormFeatureHandle::new(1)),
            ),
        };
        doc.form = Some(Session {
            feature,
            owner: d.active_component(),
            bodies,
            dialog: None,
            undo: Vec::new(),
            redo: Vec::new(),
        });
        doc.selection.clear();
        self.tab
            .insert("FusionSolidEnvironment".to_owned(), "FormTab".to_owned());
        Ok(())
    }
    pub(crate) fn run_form_command(&mut self, id: &str) -> bool {
        let Some(&command) = IDS.iter().find(|&&c| c == id) else {
            return false;
        };
        if let Err(message) = self.form_command(command) {
            self.status = format!("{}: {message}", crate::labels::label(id));
        }
        true
    }
    fn form_command(&mut self, command: &'static str) -> Result<(), String> {
        if command == START || (command == MOVE && !self.editing_form()) {
            self.start_form()?;
        }
        if command == START {
            return Ok(());
        }
        let doc = self.app.documents.active_mut().ok_or("Open a design")?;
        if command == FINISH {
            return doc.finish_form();
        }
        let mut form = doc.form.take().ok_or("Create or edit a form first")?;
        let result = match command {
            CREASE | UNCREASE | FREEZE | THAW | ADD_FACE => {
                let r = form.apply(&Dialog::new(command), None, 1., &doc.selection);
                if r.is_ok() {
                    doc.selection.clear();
                }
                r
            }
            _ => {
                form.dialog = Some(Dialog::new(command));
                Ok(())
            }
        };
        doc.form = Some(form);
        result
    }
    fn form_placement(&mut self) -> Option<SketchPlane> {
        match self.selected_sketch_plane()? {
            PlaceOn::Face(plane) => Some(plane),
            PlaceOn::Plane(key) => {
                let frame = self
                    .app
                    .documents
                    .active()?
                    .design()
                    .construction_plane_geometry(&key)
                    .ok()?;
                Some(SketchPlane {
                    origin: frame.origin,
                    x_axis: frame.u_direction,
                    y_axis: frame.v_direction,
                })
            }
        }
    }
    pub(crate) fn form_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self
            .app
            .documents
            .active_mut()
            .and_then(|d| d.form.as_mut()?.dialog.take())
        else {
            return;
        };
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let plane = self.form_placement();
        let title = crate::labels::label(dialog.command);
        let mut ok = false;
        let mut cancel = false;
        egui::Window::new(title.as_str())
            .id(egui::Id::unique("form-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                egui::Grid::new("form-fields")
                    .num_columns(2)
                    .show(ui, |ui| {
                        if matches!(
                            dialog.command,
                            MOVE | EXTRUDE | SUBDIVIDE | INSERT_EDGE | INSERT_POINT
                        ) {
                            ui.label("Entities");
                            let n = self
                                .app
                                .documents
                                .active()
                                .unwrap()
                                .selection
                                .iter()
                                .filter(|s| s.entity.id().starts_with("form:"))
                                .count();
                            ui.label(format!("{n} selected"));
                        } else {
                            ui.label("Placement");
                            ui.label(if plane.is_some() {
                                "1 selected"
                            } else {
                                "Select"
                            });
                        }
                        ui.end_row();
                        if matches!(dialog.command, INSERT_EDGE | INSERT_POINT) {
                            ui.label("Distance");
                            let min = if dialog.command == INSERT_EDGE {
                                -1.
                            } else {
                                0.
                            };
                            ui.add(
                                egui::DragValue::new(&mut dialog.fraction)
                                    .speed(0.01)
                                    .range(min..=1.),
                            );
                            ui.end_row();
                            ui.label("Exact");
                            ui.checkbox(&mut dialog.exact, "");
                            ui.end_row();
                        }
                        for (label, x) in lengths(dialog.command).iter().zip(&mut dialog.values) {
                            ui.label(*label);
                            ui.add(
                                egui::DragValue::new(x)
                                    .speed(0.1)
                                    .suffix(format!(" {unit}")),
                            );
                            ui.end_row();
                        }
                        for (label, n) in counts(dialog.command).iter().zip(&mut dialog.counts) {
                            ui.label(*label);
                            ui.add(
                                egui::DragValue::new(n)
                                    .range(1..=if dialog.command == SUBDIVIDE { 8 } else { 1024 }),
                            );
                            ui.end_row();
                        }
                    });
                ui.horizontal(|ui| {
                    ok = ui.button("OK").clicked();
                    cancel = ui.button("Cancel").clicked();
                });
            });
        if cancel || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            return;
        }
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let Some(form) = doc.form.as_mut() else {
            return;
        };
        if ok {
            match form.apply(&dialog, plane, unit.to_internal(1.), &doc.selection) {
                Ok(()) => {
                    doc.selection.clear();
                    return;
                }
                Err(e) => self.status = format!("{title}: {e}"),
            }
        }
        form.dialog = Some(dialog);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    #[test]
    fn direct_forms_reopen_in_the_active_component() {
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .set_design_type(cw_design::DesignType::Direct)
            .unwrap();
        shell.form_command(START).unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        let mut input = Dialog::new(PLANE);
        input.values.fill(2.);
        input.counts.fill(1);
        doc.form
            .as_mut()
            .unwrap()
            .apply(&input, Some(SketchPlane::XY), 1., &doc.selection)
            .unwrap();
        shell.form_command(FINISH).unwrap();
        assert_eq!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .design()
                .solid_bodies()
                .len(),
            1
        );
        shell.form_command(START).unwrap();
        let doc = shell.app.documents.active().unwrap();
        assert_eq!(doc.form.as_ref().unwrap().bodies.count(), 1);
        shell.form_command(FINISH).unwrap();
        assert!(shell.app.undo().unwrap());
        assert!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .design()
                .solid_bodies()
                .is_empty()
        );
    }
    fn app() -> Shell {
        let mut s = Shell::new(Application::start(None));
        assert!(s.run_form_command(START));
        assert!(s.editing_form(), "{}", s.status);
        s
    }
    #[test]
    fn primitive_controls_drive_all_six_factories() {
        let mut shell = app();
        let doc = shell.app.documents.active_mut().unwrap();
        let session = doc.form.as_mut().unwrap();
        for command in [BOX, CYLINDER, PLANE, SPHERE, TORUS, BALL] {
            let mut dialog = Dialog::new(command);
            dialog.values.fill(6.);
            if command == TORUS {
                dialog.values[1] = 1.;
            }
            let scene_count = session.bodies.count();
            session
                .apply(&dialog, Some(SketchPlane::XY), 0.1, &doc.selection)
                .unwrap_or_else(|e| panic!("{command}: {e}"));
            assert_eq!(session.bodies.count(), scene_count + 1);
        }
    }
    #[test]
    fn recovery_keeps_the_last_good_cage_when_the_edit_target_changes() {
        let mut shell = Shell::new(Application::start(None));
        let design = shell.app.documents.active_mut().unwrap().design_mut();
        let child = design
            .add_new_component(
                design.root_component_key(),
                cw_design::types::translation(1., 0., 0.),
            )
            .unwrap();
        design.activate_occurrence(child).unwrap();
        shell.form_command(START).unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        let id = doc.id();
        let mut dialog = Dialog::new(PLANE);
        dialog.values = vec![2., 3.];
        dialog.counts.fill(1);
        doc.form
            .as_mut()
            .unwrap()
            .apply(&dialog, Some(SketchPlane::XY), 1., &doc.selection)
            .unwrap();
        doc.design_mut().activate_root_component().unwrap();
        let tmp = tempfile::tempdir().unwrap();
        shell.start_recovery(Some(crate::recovery::Recovery::start(tmp.path()).unwrap()));
        shell.backup_now();
        assert!(shell.status.contains("pending form"));
        let main = crate::recovery_ui::backup_key(id);
        let pending = format!("{main}-partial");
        let file = |shell: &Shell, key: &str| {
            shell
                .recovery
                .as_ref()
                .unwrap()
                .backup_file(key)
                .map(std::path::Path::to_path_buf)
        };
        let initial = cw_design::Document::import_f3d(&file(&shell, &pending).unwrap()).unwrap();
        assert_eq!(initial.design().all_components().len(), 2);
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_user_parameter("width", &cw_design::ValueInput::Real(3.), "cm", "")
            .unwrap();
        shell.backup_now();
        let latest = cw_design::Document::import_f3d(&file(&shell, &pending).unwrap()).unwrap();
        assert_eq!(latest.design().user_parameters().len(), 1);

        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .activate_occurrence(child)
            .unwrap();
        shell.backup_now();
        assert!(file(&shell, &pending).is_none());
        let path = file(&shell, &main).unwrap();
        let saved = cw_design::Document::import_f3d(&path).unwrap();
        let d = saved.design();
        assert_ne!(d.active_component(), d.root_component_key());
        let key = crate::timeline::bar(d).items.last().unwrap().key;
        assert_eq!(d.form_bodies(key).unwrap().count(), 1);
        let before = std::fs::read(&path).unwrap();
        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .activate_root_component()
            .unwrap();
        shell.backup_now();
        assert_eq!(std::fs::read(file(&shell, &main).unwrap()).unwrap(), before);
        assert!(file(&shell, &pending).is_some_and(|p| p.is_file()));
        shell
            .app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .activate_occurrence(child)
            .unwrap();
        shell.backup_now();
        assert!(file(&shell, &pending).is_none());
    }

    #[test]
    fn saving_a_pending_form_archives_the_edited_control_net() {
        let mut shell = app();
        let doc = shell.app.documents.active_mut().unwrap();
        let mut dialog = Dialog::new(PLANE);
        dialog.values = vec![10., 12.];
        dialog.counts.fill(1);
        doc.form
            .as_mut()
            .unwrap()
            .apply(&dialog, Some(SketchPlane::XY), 0.1, &doc.selection)
            .unwrap();
        assert!(doc.is_modified());
        assert!(doc.undo().unwrap());
        assert_eq!(doc.form.as_ref().unwrap().bodies.count(), 0);
        assert!(doc.redo().unwrap());
        let id = doc.id();
        let tmp = tempfile::tempdir().unwrap();
        shell.start_recovery(Some(crate::recovery::Recovery::start(tmp.path()).unwrap()));
        shell.backup_now();
        let live = shell.app.documents.active().unwrap();
        assert!(live.form.as_ref().unwrap().modified());
        assert!(crate::timeline::bar(live.design()).items.is_empty());
        let backup = shell
            .recovery
            .as_ref()
            .unwrap()
            .backup_file(&crate::recovery_ui::backup_key(id))
            .unwrap()
            .to_path_buf();
        let recovered = cw_design::Document::import_f3d(&backup).unwrap();
        let d = recovered.design();
        let key = crate::timeline::bar(d).items.last().unwrap().key;
        assert_eq!(d.form_bodies(key).unwrap().count(), 1);

        let path = tmp.path().join("plane.cw");
        shell.app.documents.save_as(id, &path, "").unwrap();
        let doc = shell.app.documents.active().unwrap();
        assert!(doc.form.is_none());
        let key = crate::timeline::bar(doc.design()).items.last().unwrap().key;
        assert_eq!(doc.design().form_bodies(key).unwrap().count(), 1);
        assert!(!doc.is_modified());
        drop(shell);
        let saved = cw_design::Document::open(&path).unwrap();
        let d = saved.design();
        let key = crate::timeline::bar(d).items.last().unwrap().key;
        assert_eq!(d.form_bodies(key).unwrap().count(), 1);
    }
    #[test]
    fn subdivide_then_undo_recovers_the_picked_face() {
        let mut shell = app();
        let doc = shell.app.documents.active_mut().unwrap();
        let form = doc.form.as_mut().unwrap();
        let mut dialog = Dialog::new(PLANE);
        dialog.values = vec![8., 8.];
        dialog.counts.fill(1);
        form.apply(&dialog, Some(SketchPlane::XY), 1., &doc.selection)
            .unwrap();
        let pick = scene(form)
            .into_iter()
            .find(|p| matches!(p.shape, Shape::Polygon(_)))
            .unwrap();
        doc.selection
            .add(Selection::new(pick.entity.unwrap(), None));
        form.apply(&Dialog::new(FREEZE), None, 1., &doc.selection)
            .unwrap();
        form.apply(&Dialog::new(THAW), None, 1., &doc.selection)
            .unwrap();
        let subdivide = Dialog::new(SUBDIVIDE);
        form.apply(&subdivide, None, 1., &doc.selection).unwrap();
        assert_eq!(form.bodies.bodies()[0].cage().face_count(), 4);
        assert!(form.history(true));
        assert_eq!(form.bodies.bodies()[0].cage().face_count(), 1);
        assert!(form.history(false));
        assert_eq!(form.bodies.bodies()[0].cage().face_count(), 4);
    }
    #[test]
    fn control_cage_edits_are_one_document_operation() {
        let mut shell = app();
        let doc = shell.app.documents.active_mut().unwrap();
        let form = doc.form.as_mut().unwrap();
        let mut dialog = Dialog::new(BOX);
        dialog.values = vec![20., 30., 40.];
        dialog.counts.fill(1);
        assert!(form.apply(&dialog, None, 0.1, &doc.selection).is_err());
        assert_eq!(form.bodies.count(), 0);
        form.apply(&dialog, Some(SketchPlane::XY), 0.1, &doc.selection)
            .unwrap();
        let net = scene(form);
        assert_eq!(net.len(), 26);
        for p in &net {
            if matches!(p.shape, Shape::Line(..)) {
                doc.selection
                    .add(Selection::new(p.entity.clone().unwrap(), None));
            }
        }
        assert_eq!(doc.selection.iter().count(), 12);
        shell.form_command(CREASE).unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        let form = doc.form.as_mut().unwrap();
        assert!(
            form.bodies.bodies()[0]
                .cage()
                .edges()
                .all(|e| e.is_creased())
        );
        let point = net
            .iter()
            .find(|p| matches!(p.shape, Shape::Point(_)))
            .unwrap();
        doc.selection
            .add(Selection::new(point.entity.clone().unwrap(), None));
        let mut shift = Dialog::new(MOVE);
        shift.values[0] = 3.;
        form.apply(&shift, None, 0.1, &doc.selection).unwrap();
        assert_ne!(scene(form)[0].shape, net[0].shape);
        form.history(true);
        assert_eq!(scene(form)[0].shape, net[0].shape);
        assert!(form.history(true));
        assert!(
            form.bodies.bodies()[0]
                .cage()
                .edges()
                .all(|e| !e.is_creased())
        );
        assert!(form.history(true));
        assert_eq!(form.bodies.count(), 0);
        assert!(form.history(false));
        assert!(form.history(false));
        assert!(
            form.bodies.bodies()[0]
                .cage()
                .edges()
                .all(|e| e.is_creased())
        );
        assert!(doc.design().solid_bodies().is_empty());
        shell.form_command(FINISH).unwrap();
        assert!(!shell.editing_form());
        let doc = shell.app.documents.active().unwrap();
        let bodies = doc.design().solid_bodies();
        assert_eq!(bodies.len(), 1);
        assert!((bodies[0].volume(1e-6).unwrap() - 24.).abs() < 1e-5);
        let feature = crate::timeline::bar(doc.design()).items.last().unwrap().key;
        let doc = shell.app.documents.active_mut().unwrap();
        doc.selection.add(Selection::new(
            EntityRef::new("Features", crate::shell::timeline_entity_id(feature)),
            None,
        ));
        shell.form_command(START).unwrap();
        let doc = shell.app.documents.active_mut().unwrap();
        assert_eq!(doc.form.as_ref().unwrap().feature, Some(feature));
        assert_eq!(doc.form.as_ref().unwrap().bodies.count(), 1);
        shell.form_command(FINISH).unwrap();
        assert!(shell.app.undo().unwrap());
        assert!(
            shell
                .app
                .documents
                .active()
                .unwrap()
                .design()
                .solid_bodies()
                .is_empty()
        );
    }
}
