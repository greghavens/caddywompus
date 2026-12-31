//! The right-click menu commands that act on the selection through the browser tree:
//! Show/Hide, Show All Components, Show All Bodies, Activate Component, Find in Browser,
//! Find in Window, Find in Timeline, Rename, Change Design Type and New Named View.

use eframe::egui;

use crate::browser::{self, Node, NodeKind};
use crate::camera::Camera;
use crate::shell::Shell;
use crate::viewport;
use cw_math::BoundingBox3;

/// The design types in the Change Design Type list.
pub const DESIGN_TYPES: [&str; 3] = ["Part Design", "Assembly Design", "Hybrid Design"];

/// A user-saved named view.
#[derive(Clone, Debug)]
pub struct SavedView {
    /// Its name.
    pub name: String,
    /// The camera it restores.
    pub camera: Camera,
}

/// A kind of sketch geometry shown or hidden by itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    Points,
    Projected,
    Construction,
}

/// What a sketch display command does: the kind, and whether it shows it.
fn display_command(id: &str) -> Option<(Kind, bool)> {
    Some(match id {
        "ShowSketchPoints" => (Kind::Points, true),
        "HideSketchPoints" => (Kind::Points, false),
        "ShowProjectedGeometries" => (Kind::Projected, true),
        "HideProjectedGeometries" => (Kind::Projected, false),
        "ShowConstructionGeometries" => (Kind::Construction, true),
        "HideConstructionGeometries" => (Kind::Construction, false),
        _ => return None,
    })
}

fn kind_of(display: &mut cw_design::export::SketchDisplay, kind: Kind) -> &mut bool {
    match kind {
        Kind::Points => &mut display.points,
        Kind::Projected => &mut display.projected,
        Kind::Construction => &mut display.construction,
    }
}

/// Whether a menu offers the display command `id` for a sketch with this display: Show what
/// is hidden, Hide what is shown.
pub(crate) fn offers_display(id: &str, mut display: cw_design::export::SketchDisplay) -> bool {
    display_command(id).is_some_and(|(kind, on)| *kind_of(&mut display, kind) != on)
}

impl Shell {
    /// The active document's browser tree.
    pub(crate) fn browser_tree(&self) -> Option<Node> {
        let doc_id = self.app.documents.active_id()?;
        let doc = self.app.documents.get(doc_id)?;
        let units = doc.design().unit_context().length.to_string();
        let name = if doc.is_saved() {
            doc.name().to_owned()
        } else {
            "(Unsaved)".to_owned()
        };
        Some(browser::build(
            doc.design(),
            &name,
            &units,
            &self.named_view_names(),
            self.flat_browser_lines(),
        ))
    }

    /// The names of the active document's named views: the standard ones, then the saved
    /// ones.
    pub(crate) fn named_view_names(&self) -> Vec<String> {
        let mut out: Vec<String> = browser::DEFAULT_NAMED_VIEWS
            .iter()
            .map(|v| (*v).to_owned())
            .collect();
        if let Some(id) = self.app.documents.active_id()
            && let Some(saved) = self.saved_views.get(&id)
        {
            out.extend(saved.iter().map(|v| v.name.clone()));
        }
        out
    }

    /// The saved camera of the named view `name` in the active document.
    pub(crate) fn saved_view(&self, name: &str) -> Option<Camera> {
        let id = self.app.documents.active_id()?;
        self.saved_views
            .get(&id)?
            .iter()
            .find(|v| v.name == name)
            .map(|v| v.camera)
    }

    /// The browser nodes of the selected entities, with their tree keys.
    pub(crate) fn selected_nodes(&self) -> Vec<Node> {
        let Some(tree) = self.browser_tree() else {
            return Vec::new();
        };
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let picked: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let browser_entities = crate::shell::BrowserEntities::new(doc.design());
        tree.walk()
            .into_iter()
            .filter(|(_, n)| {
                browser_entities
                    .resolve(&n.kind)
                    .is_some_and(|e| picked.iter().any(|p| p == e.id()))
            })
            .map(|(_, n)| n.clone())
            .collect()
    }

    /// Runs a right-click menu command on the selection. Returns whether `id` is one.
    pub(crate) fn run_menu_command(&mut self, id: &str) -> bool {
        match id {
            "VisibilityToggleCmd" => self.toggle_visibility(),
            "ShowAllComponentsCmd" => self.show_all(true),
            "ShowAllBodiesCmd" => self.show_all(false),
            "FusionActivateLocalCompCmd" => self.activate_component(),
            "FindInBrowser" => self.find_in_browser(),
            "FindInWindow" => self.find_in_window(),
            "FusionFindInTimeline" => self.find_in_timeline(),
            "RenameBrowserCmd" => self.rename_selected(),
            "FusionChangeDesignDocTypeCmd" => {
                if let Some(d) = self.app.documents.active() {
                    self.design_type_dialog = Some(d.design().design_intent() as usize);
                }
            }
            "AddNamedViewCommand" => self.add_named_view(),
            "IsolateCmd" => self.isolate(true),
            "UnisolateCmd" => self.isolate(false),
            "UnisolateAllCmd" => {
                if let Some(id) = self.app.documents.active_id() {
                    self.isolated.remove(&id);
                }
            }
            _ => return self.run_sketch_display(id),
        }
        true
    }

    /// The finished sketch the selection names, by itself, a curve, a point or a profile.
    pub(crate) fn displayed_sketch(&self) -> Option<cw_design::EntryKey> {
        let design = self.app.documents.active()?.design();
        let selection = &self.app.documents.active()?.selection;
        let id = selection.iter().next()?.entity.id();
        let sketches = crate::modeling::placed_sketches(design);
        let nodes = crate::shell::BrowserEntities::new(design);
        let key = sketches.into_iter().find(|k| {
            let own = format!(":{k:?}:");
            id == crate::shell::timeline_entity_id(*k)
                || id.contains(&own)
                || nodes
                    .resolve(&NodeKind::Sketch(*k))
                    .is_some_and(|e| e.id() == id)
        })?;
        (design.open_sketch() != Some(key)).then_some(key)
    }

    /// Runs a command that shows or hides one kind of a sketch's geometry.
    fn run_sketch_display(&mut self, id: &str) -> bool {
        let Some((kind, on)) = display_command(id) else {
            return false;
        };
        let Some(sketch) = self.displayed_sketch() else {
            "Select a sketch".clone_into(&mut self.status);
            return true;
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return true;
        };
        let design = doc.design_mut();
        let done = design.sketch_display(sketch).and_then(|mut display| {
            *kind_of(&mut display, kind) = on;
            design.set_sketch_display(sketch, display)
        });
        if let Err(e) = done {
            self.status = e.message().to_owned();
        }
        true
    }

    fn toggle_visibility(&mut self) {
        let flat = self.in_flat_pattern();
        let nodes = self.selected_nodes();
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let mut failures = Vec::new();
        for n in nodes {
            if let Some(on) = n.bulb
                && let Err(e) = browser::set_bulb(doc.design_mut(), &n.kind, !on)
            {
                failures.push(e.message().to_owned());
            }
        }
        if flat {
            self.refresh_flat_view();
        }
        if !failures.is_empty() {
            self.status = format!("Show/Hide: {}", failures.join("; "));
        }
    }

    /// Turns on every component (`components`) or body below the selected components.
    fn show_all(&mut self, components: bool) {
        let flat = self.in_flat_pattern();
        let roots: Vec<Node> = self
            .selected_nodes()
            .into_iter()
            .filter(|n| matches!(n.kind, NodeKind::Occurrence(_)))
            .collect();
        let roots = if roots.is_empty() {
            self.browser_tree().into_iter().collect()
        } else {
            roots
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        for root in roots {
            for (_, n) in root.walk() {
                let wanted = if components {
                    matches!(n.kind, NodeKind::Occurrence(_))
                } else {
                    matches!(n.kind, NodeKind::Body(_))
                };
                if wanted && n.bulb == Some(false) {
                    let _ = browser::set_bulb(doc.design_mut(), &n.kind, true);
                }
            }
        }
        if flat {
            self.refresh_flat_view();
        }
    }

    fn activate_component(&mut self) {
        let target = self
            .selected_nodes()
            .into_iter()
            .find_map(|n| match n.kind {
                NodeKind::Occurrence(p) => Some(Some(p)),
                NodeKind::Document(_) => Some(None),
                _ => None,
            });
        let Some(target) = target else {
            return;
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let r = match target {
            Some(p) => doc.design_mut().activate_occurrence(p),
            None => doc.design_mut().activate_root_component(),
        };
        if let Err(e) = r {
            self.status = format!("Activate Component: {}", e.message());
        }
    }

    /// Opens the browser and expands the ancestors of each selected node.
    fn find_in_browser(&mut self) {
        let nodes = self.selected_nodes();
        let Some(doc_id) = self.app.documents.active_id() else {
            return;
        };
        self.chrome.browser = true;
        let view = self.browsers.entry(doc_id).or_default();
        for n in nodes {
            // Tree keys are slash-separated paths from the root; open every prefix.
            let mut prefix = String::new();
            for part in n.key.split('/') {
                if !prefix.is_empty() {
                    view.set_expanded(&prefix, true);
                    prefix.push('/');
                }
                prefix.push_str(part);
            }
        }
    }

    /// Zooms the view to the selected geometry.
    fn find_in_window(&mut self) {
        let aspect = self.rect.aspect();
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let picked: std::collections::BTreeSet<_> =
            doc.selection.iter().map(|s| s.entity.id()).collect();
        let mut to = doc.camera;
        let mut bounds = BoundingBox3::EMPTY;
        let prims = viewport::construction_scene(doc.design())
            .into_iter()
            .chain(crate::modeling::sketch_scene(doc.design()));
        for p in prims {
            let whole_sketch = match p.source {
                viewport::Source::Sketch(k) | viewport::Source::Profile(k, _) => {
                    picked.contains(crate::shell::timeline_entity_id(k).as_str())
                }
                _ => false,
            };
            if !whole_sketch && !p.entity.as_ref().is_some_and(|e| picked.contains(e.id())) {
                continue;
            }
            for point in viewport::shape_points(&p.shape) {
                bounds.expand(point);
            }
        }
        let subtrees: Vec<_> = doc
            .design()
            .component_all_occurrences(doc.design().root_component_key())
            .unwrap_or_default()
            .into_iter()
            .filter(|path| picked.contains(format!("{path:?}").as_str()))
            .collect();
        let selected: Vec<_> = picked
            .iter()
            .filter(|id| crate::select_tools::body_of(id).is_some())
            .map(|id| (*id).to_owned())
            .collect();
        if !selected.is_empty() {
            let ids = selected.iter().map(String::as_str).collect();
            self.body_meshes().extend_bounds(&mut bounds, Some(&ids));
        }
        if !subtrees.is_empty() {
            let raw = self.raw_body_meshes();
            let matrices = self.visible_placements(&raw, &subtrees);
            raw.placed(&matrices).extend_bounds(&mut bounds, None);
        }
        if bounds.is_empty() {
            self.status = "Find in Window: nothing selected has geometry to show".to_owned();
            return;
        };
        to.fit_box(bounds.min, bounds.max, aspect);
        self.transition_to(to);
    }

    /// Shows the timeline items of the selected sketches and features: the timeline
    /// highlights the selection, so this only reports when nothing selected is in it.
    fn find_in_timeline(&mut self) {
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let items: Vec<String> = crate::timeline::bar(doc.design())
            .items
            .iter()
            .map(|i| crate::shell::timeline_entity_id(i.key))
            .collect();
        let found = doc
            .selection
            .iter()
            .any(|s| items.iter().any(|i| i == s.entity.id()));
        if !found {
            self.status = "Find in Timeline: the selection has no timeline item".to_owned();
        }
    }

    fn rename_selected(&mut self) {
        let Some(n) = self.selected_nodes().into_iter().next() else {
            return;
        };
        match n.kind {
            NodeKind::Sketch(e) => {
                self.apply(vec![crate::chrome::Act::StartRename(e, n.label.clone())]);
            }
            NodeKind::Occurrence(p) => {
                let Some(doc) = self.app.documents.active() else {
                    return;
                };
                if let Ok(c) = doc.design().occurrence_component(p) {
                    self.component_rename = Some((c, n.label.clone()));
                }
            }
            _ => self.status = format!("{} cannot be renamed", n.label),
        }
    }

    /// Isolates the selected bodies and components (`on`), replacing what was isolated,
    /// or takes the selected ones out of isolation.
    fn isolate(&mut self, on: bool) {
        let Some(id) = self.app.documents.active_id() else {
            return;
        };
        let picked: Vec<_> = self
            .selected_nodes()
            .into_iter()
            .filter_map(|node| {
                matches!(node.kind, NodeKind::Body(_) | NodeKind::Occurrence(_))
                    .then_some(node.kind)
            })
            .collect();
        if picked.is_empty() {
            return;
        }
        if on {
            self.isolated.insert(id, picked);
        } else if let Some(list) = self.isolated.get_mut(&id) {
            list.retain(|i| !picked.contains(i));
            if list.is_empty() {
                self.isolated.remove(&id);
            }
        }
    }

    /// Whether anything is isolated in the active document, and whether a selected entity
    /// is.
    pub(crate) fn isolation_state(&self) -> (bool, bool) {
        let Some(id) = self.app.documents.active_id() else {
            return (false, false);
        };
        let Some(list) = self.isolated.get(&id) else {
            return (false, false);
        };
        let picked = self.selected_nodes().iter().any(|n| list.contains(&n.kind));
        (!list.is_empty(), picked)
    }

    fn add_named_view(&mut self) {
        let Some(id) = self.app.documents.active_id() else {
            return;
        };
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let camera = doc.camera;
        let saved = self.saved_views.entry(id).or_default();
        let name = format!("Named View{}", saved.len() + 1);
        saved.push(SavedView { name, camera });
    }

    /// Draws Change Design Type and the component rename field while open.
    pub(crate) fn menu_dialogs(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        if let Some(mut choice) = self.design_type_dialog.take() {
            let title = crate::labels::label("FusionChangeDesignDocTypeCmd").to_uppercase();
            let (mut ok, mut cancel) = (false, false);
            egui::Window::new(egui::RichText::new(title).size(11.0))
                .id(egui::Id::unique("design-type-dialog"))
                .collapsible(false)
                .resizable(false)
                .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
                .default_width(320.0)
                .show(ctx, |ui| {
                    for (i, t) in DESIGN_TYPES.iter().enumerate() {
                        ui.radio_value(&mut choice, i, *t);
                    }
                    ui.separator();
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        cancel |= ui.button("Cancel").clicked();
                        ok |= ui.button("OK").clicked();
                    });
                });
            if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
                cancel = true;
            }
            if ok {
                if let Some(d) = self.app.documents.active_mut() {
                    let value = i32::try_from(choice).unwrap_or(2);
                    if let Err(e) = d.design_mut().set_design_intent(value) {
                        self.status = format!("Change Design Type: {}", e.message());
                    }
                }
            } else if !cancel {
                self.design_type_dialog = Some(choice);
            }
        }
        if let Some((component, mut name)) = self.component_rename.take() {
            let (mut ok, mut cancel) = (false, false);
            egui::Window::new(egui::RichText::new("RENAME").size(11.0))
                .id(egui::Id::unique("component-rename"))
                .collapsible(false)
                .resizable(false)
                .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
                .show(ctx, |ui| {
                    let r = ui.text_edit_singleline(&mut name);
                    r.request_focus();
                    ok |= r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter));
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        cancel |= ui.button("Cancel").clicked();
                        ok |= ui.button("OK").clicked();
                    });
                });
            if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
                cancel = true;
            }
            if ok {
                if let Some(d) = self.app.documents.active_mut()
                    && let Err(e) = d.design_mut().set_component_name(component, &name)
                {
                    self.status = format!("Rename: {}", e.message());
                }
            } else if !cancel {
                self.component_rename = Some((component, name));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        app::Application,
        select_tools::body_selection,
        selection::{EntityRef, Selection},
        shell::Shell,
    };
    use cw_design::{
        Design,
        geometry::{BodyOperation, PrimitiveShape, SketchPlane},
        types::{Entity, translation},
    };

    fn block(design: &mut Design) {
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["2 cm", "2 cm", "1 cm"],
                BodyOperation::NewBody.api_value(),
            )
            .unwrap();
    }

    #[test]
    fn a_sketch_shows_and_hides_its_kinds_of_geometry() {
        use crate::canvas::MenuSource;
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(k, [0.; 3], [4., 0., 0.]).unwrap();
        d.add_sketch_line(k, [0., 1., 0.], [4., 1., 0.]).unwrap();
        d.set_sketch_curve_construction(k, 1, true).unwrap();
        let point = d.add_sketch_point(k, [2., 3., 0.]).unwrap();
        doc.selection.replace(Selection::new(
            EntityRef::new("SketchCurves", crate::modeling::curve_id(k, 0)),
            None,
        ));
        // The curves, their four ends and the point by itself.
        let count = |ui: &Shell| {
            crate::modeling::sketch_scene(ui.app.documents.active().unwrap().design()).len()
        };
        assert_eq!(count(&ui), 2 + 4 + 1);
        for (hide, show, left) in [
            // The construction line goes with its ends.
            (
                "HideConstructionGeometries",
                "ShowConstructionGeometries",
                1 + 2 + 1,
            ),
            // The ends go; the point by itself stays.
            ("HideSketchPoints", "ShowSketchPoints", 2 + 1),
        ] {
            let offered = |ui: &Shell, id: &str| ui.menu_context(MenuSource::Canvas).applies(id);
            assert!(offered(&ui, hide) && !offered(&ui, show));
            assert!(ui.run_menu_command(hide));
            assert_eq!(count(&ui), left, "{hide}");
            let lone = format!("point:{k:?}:{point}");
            let scene = crate::modeling::sketch_scene(ui.app.documents.active().unwrap().design());
            assert!(
                scene
                    .iter()
                    .any(|p| p.entity.as_ref().is_some_and(|e| e.id() == lone))
            );
            assert!(!offered(&ui, hide) && offered(&ui, show));
            assert!(ui.run_menu_command(show));
            assert_eq!(count(&ui), 7, "{show}");
        }
        // The sketch being edited shows everything, and none of the commands is for it.
        assert!(ui.run_menu_command("HideConstructionGeometries"));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        d.edit_sketch_entry(k).unwrap();
        assert_eq!(ui.displayed_sketch(), None);
        let open = ui.app.documents.active().unwrap().design();
        assert!(open.sketch_shown(k).unwrap().hidden.is_empty());
    }

    #[test]
    fn visibility_and_isolation_filter_both_draw_and_hit_geometry() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        block(d);
        let root = d.root_component_key();
        let a = d.add_new_component(root, translation(5., 0., 0.)).unwrap();
        d.activate_occurrence(a).unwrap();
        block(d);
        d.activate_root_component().unwrap();
        let comp = d.occurrence_component(a).unwrap();
        let b = d
            .add_existing_component(root, comp, translation(0., 9., 0.))
            .unwrap();
        let body = d.component_bodies(comp).unwrap()[0];
        let keys = d.solid_body_keys();
        let child = keys
            .iter()
            .find_map(|(&index, &key)| (key == body).then_some(index))
            .unwrap();
        let base = 1 - child;
        d.set_occurrence_light_bulb(a, false).unwrap();
        let path = cw_design::OccurrencePath::from(b);
        let selected = Selection::new(EntityRef::new("Occurrences", format!("{path:?}")), None);
        doc.selection.add(selected);
        ui.find_in_window();
        let (_, target, _) = ui.transition.take().unwrap();
        assert!((target.target.y - 9.).abs() < 1e-7);
        ui.fit();
        let (_, frame, _) = ui.transition.take().unwrap();
        assert!((frame.target.y - 4.5).abs() < 1e-7);
        let visible = ui.body_meshes();
        assert_eq!(visible.faces.len(), 12);
        assert!(visible.vertices.iter().all(|p| p.x < 2.));
        ui.isolate(true);
        let placed = ui.body_meshes();
        assert_eq!(placed.faces.len(), 6);
        assert!(placed.vertices.iter().all(|p| p.y > 7.));
        assert!(placed.edge_bodies.iter().all(|i| *i == child));
        ui.fit();
        let (_, frame, _) = ui.transition.take().unwrap();
        assert!((frame.target.y - 9.).abs() < 1e-7);
        ui.isolate(false);
        assert_eq!(ui.body_meshes().faces.len(), 12);
        let doc = ui.app.documents.active_mut().unwrap();
        doc.selection.clear();
        doc.selection.add(body_selection(base));
        ui.find_in_window();
        let (_, target, _) = ui.transition.take().unwrap();
        assert!(target.target.x.abs() < 1e-7 && target.target.y.abs() < 1e-7);
        ui.isolate(true);
        let just_root = ui.body_meshes();
        assert_eq!(just_root.faces.len(), 6);
        assert!(just_root.vertex_bodies.iter().all(|i| *i == base));
        ui.isolate(false);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        d.set_light_bulb_on(&[Entity::Body(body)], false).unwrap();
        assert_eq!(ui.body_meshes().faces.len(), 6);
        assert_eq!(ui.raw_body_meshes().faces.len(), 12);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        d.set_light_bulb_on(&[Entity::Body(body)], true).unwrap();
        d.set_occurrence_light_bulb(a, true).unwrap();
        assert_eq!(ui.body_meshes().faces.len(), 18);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        d.set_occurrence_isolated(a, true).unwrap();
        assert_eq!(ui.body_meshes().faces.len(), 6);
        ui.app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .set_occurrence_isolated(a, false)
            .unwrap();
        assert_eq!(ui.body_meshes().faces.len(), 18);
    }
}
