//! The Select panel's tools: the drag modes (Window Selection, Freeform Selection, Paint
//! Selection), the selection priorities (bodies, faces, edges or components first),
//! Invert Selection and Select By Size.
//!
//! A body is picked as `body:b` (category `SolidBodies`); with body or component
//! priority a click on a face picks its body.

use eframe::egui;

use crate::bodies::BodyMeshes;
use crate::camera::Camera;
use crate::selection::{EntityRef, Selection};
use crate::shell::Shell;
use crate::viewport::{self, ViewRect};

/// How a drag selects.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DragMode {
    /// A rectangle (left to right: inside; right to left: crossing).
    #[default]
    Window,
    /// A freehand outline: what lies inside it.
    Freeform,
    /// What the pointer passes over.
    Paint,
}

/// Which kind of entity a click picks first.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Priority {
    /// Vertices, then edges, then faces (no priority set).
    #[default]
    None,
    /// Whole bodies.
    Body,
    /// Faces.
    Face,
    /// Edges.
    Edge,
    /// Components (whole bodies, as each body belongs to one component).
    Component,
}

/// The commands this module runs.
pub const IDS: [&str; 11] = [
    "selectWindow",
    "selectFreeForm",
    "selectPaint",
    "SelectBodyPriorityCommand",
    "SelectFacePriorityCommand",
    "SelectEdgePriorityCommand",
    "SelectComponentPriorityCommand",
    "SelectByInvertCommand",
    "FusionSelectBodiesBySizeCommand",
    "SelectCommand",
    "SelectByNameCommand",
];

/// The open Select By Size dialog: the size range as typed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct SizeDialog {
    /// The smallest size.
    pub min: String,
    /// The largest size.
    pub max: String,
}

/// The selection id of a body.
#[must_use]
pub fn body_id(body: usize) -> String {
    format!("body:{body}")
}

/// The body of a face, edge, vertex or body selection id.
#[must_use]
pub fn body_of(id: &str) -> Option<usize> {
    let mut parts = id.split(':');
    match parts.next()? {
        "face" | "edge" | "vertex" | "body" => parts.next()?.parse().ok(),
        _ => None,
    }
}

impl Shell {
    /// Runs the command `id` when it is one of [`IDS`]; returns whether it was.
    pub(crate) fn run_select_command(&mut self, id: &str) -> bool {
        match id {
            "selectWindow" | "SelectCommand" => self.drag_mode = DragMode::Window,
            "selectFreeForm" => self.drag_mode = DragMode::Freeform,
            "selectPaint" => self.drag_mode = DragMode::Paint,
            "SelectBodyPriorityCommand" => self.toggle_priority(Priority::Body),
            "SelectFacePriorityCommand" => self.toggle_priority(Priority::Face),
            "SelectEdgePriorityCommand" => self.toggle_priority(Priority::Edge),
            "SelectComponentPriorityCommand" => self.toggle_priority(Priority::Component),
            "SelectByInvertCommand" => self.invert_selection(),
            "SelectByNameCommand" => self.name_dialog = Some(String::new()),
            "FusionSelectBodiesBySizeCommand" => {
                self.size_dialog = Some(SizeDialog {
                    min: "0".to_owned(),
                    max: "1000".to_owned(),
                });
            }
            _ => return false,
        }
        true
    }

    fn toggle_priority(&mut self, p: Priority) {
        self.priority = if self.priority == p {
            Priority::None
        } else {
            p
        };
    }

    /// Selects every entity of the kinds selected now that is not selected, and
    /// deselects the others (faces when nothing is selected).
    fn invert_selection(&mut self) {
        let meshes = self.raw_body_meshes();
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let picked: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let kind = picked
            .first()
            .and_then(|id| id.split(':').next())
            .unwrap_or("face")
            .to_owned();
        let all = every(&meshes, &kind);
        doc.selection.clear();
        for s in all {
            if !picked.iter().any(|p| p == s.entity.id()) {
                doc.selection.add(s);
            }
        }
    }

    /// Draws the open Select By Size dialog: bodies whose largest box side lies in the
    /// range are selected.
    pub(crate) fn size_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut dialog) = self.size_dialog.take() else {
            return;
        };
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let (mut ok, mut cancel) = (false, false);
        let title = crate::labels::label("FusionSelectBodiesBySizeCommand");
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.0))
            .id(egui::Id::unique("size-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("size-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        for (label, value) in
                            [("Minimum", &mut dialog.min), ("Maximum", &mut dialog.max)]
                        {
                            ui.label(label);
                            ui.horizontal(|ui| {
                                ui.text_edit_singleline(value);
                                ui.label(unit.to_string());
                            });
                            ui.end_row();
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel |= ui.button("Cancel").clicked();
                    ok |= ui.button("OK").clicked();
                });
            });
        if cancel || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            return;
        }
        if !ok {
            self.size_dialog = Some(dialog);
            return;
        }
        let (Ok(min), Ok(max)) = (
            dialog.min.trim().parse::<f64>(),
            dialog.max.trim().parse::<f64>(),
        ) else {
            self.status = format!("{title}: enter two numbers");
            self.size_dialog = Some(dialog);
            return;
        };
        let (min, max) = (unit.to_internal(min), unit.to_internal(max));
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let bodies = doc.design().solid_bodies();
        doc.selection.clear();
        for (i, b) in bodies.iter().enumerate() {
            let bb = b.bounding_box();
            let size = (bb.max.x - bb.min.x)
                .max(bb.max.y - bb.min.y)
                .max(bb.max.z - bb.min.z);
            if size >= min && size <= max {
                doc.selection.add(body_selection(i));
            }
        }
    }
}

impl Shell {
    /// Draws the open Select By Name dialog: the named objects of the design, filtered by
    /// the text typed; a click selects one (Shift adds it).
    pub(crate) fn name_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut filter) = self.name_dialog.take() else {
            return;
        };
        let Some(tree) = self.browser_tree() else {
            return;
        };
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let browser_entities = crate::shell::BrowserEntities::new(doc.design());
        let items: Vec<(String, EntityRef)> = tree
            .walk()
            .into_iter()
            .filter_map(|(_, n)| {
                browser_entities
                    .resolve(&n.kind)
                    .map(|e| (n.label.clone(), e))
            })
            .collect();
        let needle = filter.to_lowercase();
        let mut picked: Option<(EntityRef, bool)> = None;
        let mut close = false;
        let title = crate::labels::label("SelectByNameCommand");
        egui::Window::new(egui::RichText::new(title.to_uppercase()).size(11.0))
            .id(egui::Id::unique("name-dialog"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                ui.add(egui::TextEdit::singleline(&mut filter).hint_text("Name"));
                egui::ScrollArea::vertical()
                    .max_height(260.0)
                    .show(ui, |ui| {
                        for (label, e) in &items {
                            if !needle.is_empty() && !label.to_lowercase().contains(&needle) {
                                continue;
                            }
                            let r = ui.selectable_label(false, label);
                            if r.clicked() {
                                picked = Some((e.clone(), ui.input(|i| i.modifiers.shift)));
                            }
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    close |= ui.button("Close").clicked();
                });
            });
        if let Some((e, add)) = picked
            && let Some(doc) = self.app.documents.active_mut()
        {
            if !add {
                doc.selection.clear();
            }
            doc.selection.add(Selection::new(e, None));
        }
        if close || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            return;
        }
        self.name_dialog = Some(filter);
    }
}

/// A body as a selection.
#[must_use]
pub fn body_selection(body: usize) -> Selection {
    Selection::new(EntityRef::new("SolidBodies", body_id(body)), None)
}

/// Every pickable entity of a kind (`face`, `edge`, `vertex` or `body`).
fn every(meshes: &BodyMeshes, kind: &str) -> Vec<Selection> {
    let mut out = Vec::new();
    match kind {
        "edge" => {
            for i in 0..meshes.edges.len() {
                let id = format!("edge:{}:{}", meshes.edge_bodies[i], meshes.edge_ids[i]);
                out.push(Selection::new(EntityRef::new("LinearEdges", id), None));
            }
        }
        "vertex" => {
            for i in 0..meshes.vertices.len() {
                let id = format!(
                    "vertex:{}:{}",
                    meshes.vertex_bodies[i], meshes.vertex_ids[i]
                );
                out.push(Selection::new(EntityRef::new("Vertices", id), None));
            }
        }
        "body" => {
            let mut seen = Vec::new();
            for f in &meshes.faces {
                if !seen.contains(&f.body) {
                    seen.push(f.body);
                    out.push(body_selection(f.body));
                }
            }
        }
        _ => {
            for f in &meshes.faces {
                let id = format!("face:{}:{}", f.body, f.face);
                out.push(Selection::new(EntityRef::new("Faces", id), None));
            }
        }
    }
    out
}

/// The body faces and edges a window or outline takes: inside it entirely, or touching
/// it for a crossing window. `inside` tells whether a screen point lies in the area.
#[must_use]
pub fn area_hits(
    meshes: &BodyMeshes,
    camera: &Camera,
    rect: ViewRect,
    crossing: bool,
    inside: &dyn Fn([f64; 2]) -> bool,
) -> Vec<Selection> {
    let test = |points: &mut dyn Iterator<Item = cw_math::Point3>| {
        let mut any = false;
        let mut all = true;
        for p in points {
            match viewport::project(camera, rect, p) {
                Some(q) if inside(q) => any = true,
                _ => all = false,
            }
        }
        if crossing { any } else { any && all }
    };
    let mut out = Vec::new();
    for f in &meshes.faces {
        if test(&mut f.triangles.iter().flatten().copied()) {
            let id = format!("face:{}:{}", f.body, f.face);
            out.push(Selection::new(EntityRef::new("Faces", id), None));
        }
    }
    for i in 0..meshes.edges.len() {
        if test(&mut meshes.edges[i].iter().copied()) {
            let id = format!("edge:{}:{}", meshes.edge_bodies[i], meshes.edge_ids[i]);
            out.push(Selection::new(EntityRef::new("LinearEdges", id), None));
        }
    }
    out
}

/// Whether a point lies inside a closed outline (even-odd rule).
#[must_use]
pub fn in_outline(outline: &[[f64; 2]], p: [f64; 2]) -> bool {
    let n = outline.len();
    let mut inside = false;
    for i in 0..n {
        let (a, b) = (outline[i], outline[(i + 1) % n]);
        if (a[1] > p[1]) != (b[1] > p[1])
            && p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
        {
            inside = !inside;
        }
    }
    inside
}

/// A pick made under a priority: with body or component priority a face, edge or vertex
/// picks its body; face priority keeps faces; edge priority keeps edges.
#[must_use]
pub fn prioritised(
    priority: Priority,
    hit: Option<Selection>,
    face: Option<Selection>,
    edge: Option<Selection>,
) -> Option<Selection> {
    match priority {
        Priority::None => hit,
        Priority::Face => face.or(hit),
        Priority::Edge => edge.or(hit),
        Priority::Body | Priority::Component => {
            match hit.as_ref().and_then(|h| body_of(h.entity.id())) {
                Some(b) => Some(body_selection(b)),
                None => hit,
            }
        }
    }
}
