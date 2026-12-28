//! The Animation workspace: each design's storyboards (`cw-render`'s animation model),
//! the storyboard timeline at the bottom of the window with its playback controls, and
//! the Storyboard, Transform and View commands. Components move in the canvas as the
//! playhead moves; with view recording on, camera changes become view actions.

use std::cell::RefCell;
use std::collections::HashMap;
use std::rc::Rc;
use std::time::Instant;

use cw_math::{Matrix4, Point3, Vector3};
use cw_render::animation::{ActionPayload, ActorKey, AnimationManager, CameraPose, PlaybackHost};
use cw_render::host::{AssemblyView, BoundingBlock, OccurrencePath};
use eframe::egui::{self, Color32, Rect, Sense, Ui, pos2, vec2};

use crate::bodies::BodyMeshes;
use crate::browser::NodeKind;
use crate::documents::DocId;
use crate::shell::Shell;

/// The workspace id.
pub const WORKSPACE: &str = "Publisher3DEnvironment";

/// The commands this module runs.
pub const IDS: [&str; 6] = [
    "PublisherCreateStoryboardCommand",
    "PublisherMoveComponentsCommand",
    "PublisherRestoreHomeCommand",
    "PublisherVisibilityToggleCmd",
    "PublisherManualExplodeCommand",
    "PublisherToggleCameraRecordingCmd",
];

/// Pixels per second of the storyboard timeline.
const PIXELS_PER_SECOND: f32 = 60.0;

/// What the playback host tells the shell.
#[derive(Debug, Default)]
struct HostState {
    playing: bool,
    request: Option<(String, f64, f64)>,
    full_screen: bool,
}

struct Host(Rc<RefCell<HostState>>);

impl PlaybackHost for Host {
    fn is_playing(&self) -> bool {
        self.0.borrow().playing
    }
    fn play_range(&mut self, storyboard_id: &str, begin: f64, end: f64) -> bool {
        self.0.borrow_mut().request = Some((storyboard_id.to_owned(), begin, end));
        true
    }
    fn is_full_screen(&self) -> bool {
        self.0.borrow().full_screen
    }
    fn toggle_full_screen(&mut self) {
        let mut s = self.0.borrow_mut();
        s.full_screen = !s.full_screen;
    }
    fn refresh_recording_state(&mut self) {}
    fn is_animation_workspace_active(&self) -> bool {
        true
    }
    fn activate_animation_workspace(&mut self) {}
}

/// One design's animation.
pub struct AnimationState {
    /// The storyboards.
    pub manager: AnimationManager,
    host: Rc<RefCell<HostState>>,
    /// Playback: when it started, from which time, to which time.
    playing: Option<(Instant, f64, f64)>,
    /// The camera last recorded or applied.
    last_camera: Option<CameraPose>,
}

impl std::fmt::Debug for AnimationState {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AnimationState")
            .field("manager", &self.manager)
            .finish_non_exhaustive()
    }
}

impl AnimationState {
    fn new() -> Self {
        let host = Rc::new(RefCell::new(HostState::default()));
        let mut manager = AnimationManager::new();
        manager.set_playback_host(Some(Box::new(Host(host.clone()))));
        Self {
            manager,
            host,
            playing: None,
            last_camera: None,
        }
    }

    /// The active storyboard's id and playhead.
    fn active(&self) -> (String, f64) {
        let sb = self.manager.active_storyboard();
        (sb.id().to_owned(), sb.playhead())
    }
}

/// The animations of the open designs.
pub type Animations = HashMap<DocId, AnimationState>;

/// An open Animation dialog.
#[derive(Clone, Debug, PartialEq)]
pub enum AnimationDialog {
    /// New Storyboard: start clean or from the end of the previous storyboard.
    NewStoryboard {
        /// Storyboard Type: Clean.
        clean: bool,
    },
    /// Transform Components: the move along X, Y and Z.
    Transform {
        /// The X, Y and Z Distance fields.
        distance: [String; 3],
    },
    /// Manual Explode: the direction axis (0 X, 1 Y, 2 Z), the scale and whether it is
    /// sequential.
    Explode {
        /// The axis.
        axis: usize,
        /// Explosion Scale.
        scale: String,
        /// Sequential Explosion rather than One-Step Explosion.
        sequential: bool,
    },
}

/// One occurrence of a [`DesignView`]: its path indices, placement, name, visibility and
/// bounding block.
type ViewOccurrence = (Vec<u64>, Matrix4, String, bool, Option<BoundingBlock>);

/// The design's assembly as the animation model sees it: every occurrence path with its
/// placement, name, visibility and bounding block.
#[derive(Debug)]
pub struct DesignView {
    paths: Vec<ViewOccurrence>,
}

fn matrix(t: &[f64; 16]) -> Matrix4 {
    Matrix4::from_array(t).unwrap_or(Matrix4::IDENTITY)
}

impl DesignView {
    /// The view of `design`, with bounding blocks from its body meshes (`raw`, in body
    /// coordinates, one entry per solid body).
    #[must_use]
    pub fn of(design: &cw_design::Design, raw: &BodyMeshes) -> Self {
        let root = design.root_component_key();
        let owners = design.solid_body_components();
        let mut paths = Vec::new();
        for p in design.component_all_occurrences(root).unwrap_or_default() {
            let t = matrix(
                &design
                    .occurrence_transform2(&p)
                    .unwrap_or(cw_design::types::IDENTITY),
            );
            let component = design.occurrence_component(&p).ok();
            let name = component
                .and_then(|c| design.component_name(c).ok())
                .unwrap_or_default();
            let visible = design.occurrence_is_visible(&p).unwrap_or(true);
            let mut lo = Point3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = Point3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for face in &raw.faces {
                if component.is_none() || owners.get(face.body).copied() != component {
                    continue;
                }
                for tri in &face.triangles {
                    for q in tri {
                        let w = t.transform_point(*q);
                        lo = Point3::new(lo.x.min(w.x), lo.y.min(w.y), lo.z.min(w.z));
                        hi = Point3::new(hi.x.max(w.x), hi.y.max(w.y), hi.z.max(w.z));
                    }
                }
            }
            let block =
                lo.x.is_finite()
                    .then(|| BoundingBlock::axis_aligned(lo, hi));
            paths.push((p.indices().to_vec(), t, name, visible, block));
        }
        Self { paths }
    }

    fn find(&self, path: &OccurrencePath) -> Option<&ViewOccurrence> {
        self.paths.iter().find(|(p, ..)| *p == path.0)
    }
}

impl AssemblyView for DesignView {
    fn active_camera(&self) -> Option<cw_render::animation::CameraPose> {
        None
    }

    fn original_annotation_visibility(&self, _annotation: u64) -> bool {
        true
    }

    fn resolves(&self, path: &OccurrencePath) -> bool {
        path.is_root() || self.find(path).is_some()
    }
    fn children(&self, path: &OccurrencePath) -> Vec<OccurrencePath> {
        self.paths
            .iter()
            .filter(|(p, ..)| p.len() == path.0.len() + 1 && p.starts_with(&path.0))
            .map(|(p, ..)| OccurrencePath(p.clone()))
            .collect()
    }
    fn display_name(&self, path: &OccurrencePath) -> String {
        self.find(path).map(|x| x.2.clone()).unwrap_or_default()
    }
    fn original_transform(&self, path: &OccurrencePath) -> Matrix4 {
        self.find(path).map_or(Matrix4::IDENTITY, |x| x.1)
    }
    fn original_visibility(&self, path: &OccurrencePath) -> bool {
        self.find(path).is_none_or(|x| x.3)
    }
    fn bounding_block(&self, path: &OccurrencePath) -> Option<BoundingBlock> {
        if path.is_root() {
            let blocks: Vec<BoundingBlock> = self.paths.iter().filter_map(|x| x.4).collect();
            let first = blocks.first()?;
            let (mut lo, mut hi) = (first.corners()[0], first.corners()[0]);
            for b in &blocks {
                for c in b.corners() {
                    lo = Point3::new(lo.x.min(c.x), lo.y.min(c.y), lo.z.min(c.z));
                    hi = Point3::new(hi.x.max(c.x), hi.y.max(c.y), hi.z.max(c.z));
                }
            }
            return Some(BoundingBlock::axis_aligned(lo, hi));
        }
        self.find(path).and_then(|x| x.4)
    }
}

fn pose(c: &crate::camera::Camera) -> CameraPose {
    CameraPose {
        eye: c.eye,
        target: c.target,
        up: c.up_vector,
    }
}

fn same_pose(a: &CameraPose, b: &CameraPose) -> bool {
    (a.eye - b.eye).length() < 1e-9
        && (a.target - b.target).length() < 1e-9
        && (a.up - b.up).length() < 1e-9
}

impl Shell {
    /// Whether the Animation workspace is active.
    pub(crate) fn in_animation(&self) -> bool {
        self.app.layout.active_workspace() == Some(WORKSPACE)
    }

    fn animation_mut(&mut self) -> Option<&mut AnimationState> {
        let id = self.app.documents.active_id()?;
        Some(
            self.animations
                .entry(id)
                .or_insert_with(AnimationState::new),
        )
    }

    /// The occurrence paths of the selected components (none: the root).
    fn selected_occurrences(&self) -> Vec<OccurrencePath> {
        self.selected_nodes()
            .into_iter()
            .filter_map(|n| match n.kind {
                NodeKind::Occurrence(p) => Some(OccurrencePath(p.indices().to_vec())),
                _ => None,
            })
            .collect()
    }

    fn design_view(&mut self) -> Option<DesignView> {
        let raw = self.raw_body_meshes();
        let doc = self.app.documents.active()?;
        Some(DesignView::of(doc.design(), &raw))
    }

    /// The body placements of the active design: each body at each occurrence of its
    /// component, moved and hidden by the active storyboard at its playhead in the
    /// Animation workspace.
    pub(crate) fn body_placements(&self, raw: &BodyMeshes) -> Vec<Vec<[f64; 16]>> {
        self.visible_placements(raw, &[])
    }

    /// Limit a viewport query to a set of assembly subtrees. An empty slice
    /// includes every visible placement.
    pub(crate) fn visible_placements(
        &self,
        raw: &BodyMeshes,
        subtrees: &[cw_design::OccurrencePath],
    ) -> Vec<Vec<[f64; 16]>> {
        let Some(doc) = self.app.documents.active() else {
            return Vec::new();
        };
        let keys = doc.design().solid_body_keys();
        let isolated = self.isolated.get(&doc.id());
        let includes = |body: usize, path: &[u64]| {
            (subtrees.is_empty() || subtrees.iter().any(|p| path.starts_with(p.indices())))
                && isolated.is_none_or(|items| {
                    items.iter().any(|node| match node {
                        NodeKind::Body(k) => keys.get(&body) == Some(k),
                        NodeKind::Occurrence(parent) => path.starts_with(parent.indices()),
                        _ => false,
                    })
                })
        };
        let design = doc.design();
        let root = design.root_component_key();
        let owners = design.solid_body_components();
        let sb = self
            .in_animation()
            .then(|| self.animations.get(&doc.id()))
            .flatten()
            .map(|a| a.manager.active_storyboard());
        let playback = sb.map(|sb| (sb, DesignView::of(design, raw)));
        let paths = design.component_all_occurrences(root).unwrap_or_default();
        let isolated_path = paths
            .iter()
            .find(|p| design.occurrence_is_isolated(*p).unwrap_or(false));
        let mut instances: HashMap<_, Vec<_>> = HashMap::new();
        for p in &paths {
            if isolated_path.is_some_and(|prefix| !p.indices().starts_with(prefix.indices())) {
                continue;
            }
            let Ok(owner) = design.occurrence_component(p) else {
                continue;
            };
            let transform = if let Some((sb, view)) = &playback {
                let path = OccurrencePath(p.indices().to_vec());
                if !sb.visibility_at(view, &path, sb.playhead()) {
                    continue;
                }
                sb.transform_at(view, &path, sb.playhead()).as_array()
            } else {
                if !design.occurrence_is_visible(p).unwrap_or(false) {
                    continue;
                }
                let Ok(t) = design.occurrence_transform2(p) else {
                    continue;
                };
                t
            };
            instances
                .entry(owner)
                .or_default()
                .push((p.indices(), transform));
        }
        owners
            .iter()
            .enumerate()
            .map(|(i, owner)| {
                if let Some(key) = keys.get(&i)
                    && !design.body_shown_in_component(*key).unwrap_or(false)
                {
                    return Vec::new();
                }
                if *owner == root {
                    return if isolated_path.is_none() && includes(i, &[]) {
                        vec![Matrix4::IDENTITY.as_array()]
                    } else {
                        Vec::new()
                    };
                }
                instances
                    .get(owner)
                    .into_iter()
                    .flatten()
                    .filter(|(p, _)| includes(i, p))
                    .map(|(_, matrix)| *matrix)
                    .collect()
            })
            .collect()
    }

    /// Runs an Animation command; returns whether `id` is one.
    pub(crate) fn run_animation_command(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        match id {
            "PublisherCreateStoryboardCommand" => {
                self.animation_dialog = Some(AnimationDialog::NewStoryboard { clean: true });
            }
            "PublisherMoveComponentsCommand" => {
                self.animation_dialog = Some(AnimationDialog::Transform {
                    distance: ["0".to_owned(), "0".to_owned(), "0".to_owned()],
                });
            }
            "PublisherManualExplodeCommand" => {
                self.animation_dialog = Some(AnimationDialog::Explode {
                    axis: 2,
                    scale: "1".to_owned(),
                    sequential: false,
                });
            }
            "PublisherRestoreHomeCommand" => {
                let targets = self.selected_occurrences();
                let Some(view) = self.design_view() else {
                    return true;
                };
                let Some(anim) = self.animation_mut() else {
                    return true;
                };
                let targets = if targets.is_empty() {
                    vec![OccurrencePath::root()]
                } else {
                    targets
                };
                let mut failed = Vec::new();
                for t in targets {
                    if let Err(e) = anim.manager.restore_home(&view, &t) {
                        failed.push(e.to_string());
                    }
                }
                if !failed.is_empty() {
                    self.status = failed.join("; ");
                }
            }
            "PublisherVisibilityToggleCmd" => {
                let targets: Vec<Option<OccurrencePath>> =
                    self.selected_occurrences().into_iter().map(Some).collect();
                let Some(view) = self.design_view() else {
                    return true;
                };
                let Some(anim) = self.animation_mut() else {
                    return true;
                };
                let (sid, t) = anim.active();
                if let Err(e) = anim.manager.show_hide(&sid, &view, &targets, t) {
                    self.status = format!("Show/Hide: {e}");
                }
            }
            _ => {
                if let Some(anim) = self.animation_mut() {
                    let on = !anim.manager.is_view_recording_on();
                    anim.manager.set_view_recording_on(on);
                }
            }
        }
        true
    }

    /// Draws the open Animation dialog.
    pub(crate) fn animation_dialog_window(&mut self, ctx: &egui::Context, canvas: Rect) {
        let Some(mut dialog) = self.animation_dialog.take() else {
            return;
        };
        let title = match &dialog {
            AnimationDialog::NewStoryboard { .. } => "PublisherCreateStoryboardCommand",
            AnimationDialog::Transform { .. } => "PublisherMoveComponentsCommand",
            AnimationDialog::Explode { .. } => "PublisherManualExplodeCommand",
        };
        let picked = self.selected_occurrences().len();
        let (mut ok, mut cancel) = (false, false);
        egui::Window::new(
            egui::RichText::new(crate::labels::label(title).to_uppercase()).size(11.0),
        )
        .id(egui::Id::unique("animation-dialog"))
        .collapsible(false)
        .resizable(false)
        .fixed_pos(pos2(canvas.right() - 324.0, canvas.top() + 4.0))
        .default_width(320.0)
        .show(ctx, |ui| {
            egui::Grid::new("animation-fields")
                .num_columns(2)
                .spacing([12.0, 6.0])
                .show(ui, |ui| match &mut dialog {
                    AnimationDialog::NewStoryboard { clean } => {
                        ui.label("Storyboard Type");
                        egui::ComboBox::from_id_salt("storyboard-type")
                            .selected_text(if *clean {
                                "Clean"
                            } else {
                                "Start from end of previous"
                            })
                            .show_ui(ui, |ui| {
                                ui.selectable_value(clean, true, "Clean");
                                ui.selectable_value(clean, false, "Start from end of previous");
                            });
                        ui.end_row();
                    }
                    AnimationDialog::Transform { distance } => {
                        ui.label("Components");
                        ui.label(format!("{picked} selected"));
                        ui.end_row();
                        for (label, field) in ["X Distance", "Y Distance", "Z Distance"]
                            .iter()
                            .zip(distance)
                        {
                            ui.label(*label);
                            ui.text_edit_singleline(field);
                            ui.end_row();
                        }
                    }
                    AnimationDialog::Explode {
                        axis,
                        scale,
                        sequential,
                    } => {
                        ui.label("Components");
                        ui.label(format!("{picked} selected"));
                        ui.end_row();
                        ui.label("Type");
                        ui.horizontal(|ui| {
                            ui.radio_value(sequential, false, "One-Step Explosion");
                            ui.radio_value(sequential, true, "Sequential Explosion");
                        });
                        ui.end_row();
                        ui.label("Distance");
                        ui.horizontal(|ui| {
                            for (i, a) in ["X", "Y", "Z"].iter().enumerate() {
                                ui.radio_value(axis, i, *a);
                            }
                        });
                        ui.end_row();
                        ui.label("Explosion Scale");
                        ui.text_edit_singleline(scale);
                        ui.end_row();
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
            self.animation_dialog = Some(dialog);
            return;
        }
        self.finish_animation_dialog(&dialog);
    }

    fn finish_animation_dialog(&mut self, dialog: &AnimationDialog) {
        let targets = self.selected_occurrences();
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let Some(view) = self.design_view() else {
            return;
        };
        let Some(anim) = self.animation_mut() else {
            return;
        };
        let (sid, t) = anim.active();
        let result: Result<(), String> = match dialog {
            AnimationDialog::NewStoryboard { clean } => {
                let id = anim.manager.add(&view, *clean);
                anim.manager
                    .activate(&id)
                    .map(|_| ())
                    .map_err(|e| e.to_string())
            }
            AnimationDialog::Transform { distance } => {
                let v: Vec<f64> = distance
                    .iter()
                    .map(|d| d.trim().parse::<f64>().map(|x| unit.to_internal(x)))
                    .collect::<Result<_, _>>()
                    .unwrap_or_default();
                if v.len() != 3 {
                    Err("enter a number for each distance".to_owned())
                } else if targets.is_empty() {
                    Err("select the components to move".to_owned())
                } else {
                    let mut r = Ok(());
                    for c in &targets {
                        if let Err(e) = anim.manager.move_component(
                            &sid,
                            &view,
                            Some(c),
                            Vector3::new(v[0], v[1], v[2]),
                            t,
                            t + 1.0,
                            false,
                        ) {
                            r = Err(e.to_string());
                        }
                    }
                    r
                }
            }
            AnimationDialog::Explode {
                axis,
                scale,
                sequential,
            } => {
                let root = OccurrencePath::root();
                match cw_render::animation::AnimationExplodeInput::new(&view, Some(&root)) {
                    Err(e) => Err(e.to_string()),
                    Ok(mut input) => {
                        let d = [Vector3::X, Vector3::Y, Vector3::Z][*axis];
                        let leaves: Vec<OccurrencePath> = targets
                            .into_iter()
                            .filter(|p| view.children(p).is_empty())
                            .collect();
                        let mut r = Ok(());
                        for leaf in &leaves {
                            if let Err(e) = input.set_manual_explode_direction(&view, Some(leaf), d)
                            {
                                r = Err(e.to_string());
                            }
                        }
                        let _ = input.set_explosion_type(i32::from(*sequential));
                        if let Err(e) =
                            input.set_explosion_scale(scale.trim().parse().unwrap_or(1.0))
                        {
                            r = Err(e.to_string());
                        }
                        r.and_then(|()| {
                            anim.manager
                                .manual_explode(&sid, &view, &input)
                                .map(|_| ())
                                .map_err(|e| e.to_string())
                        })
                    }
                }
            }
        };
        if let Err(e) = result {
            self.status = e;
        }
        self.meshes = None;
    }

    /// Advances playback and records or applies the storyboard camera; called each frame
    /// in the Animation workspace.
    pub(crate) fn animation_tick(&mut self, ctx: &egui::Context) {
        if !self.in_animation() {
            return;
        }
        let pointer_down = ctx.input(|i| i.pointer.any_down());
        let Some(id) = self.app.documents.active_id() else {
            return;
        };
        let camera = self.app.documents.active().map(|d| pose(&d.camera));
        let home = self.app.documents.active().map(|d| pose(&d.home));
        let anim = self
            .animations
            .entry(id)
            .or_insert_with(AnimationState::new);
        if let Some((sid, from, to)) = anim.host.borrow_mut().request.take() {
            anim.playing = Some((Instant::now(), from, to));
            let _ = anim.manager.activate(&sid);
        }
        let (sid, mut t) = anim.active();
        if let Some((start, from, to)) = anim.playing {
            t = (from + start.elapsed().as_secs_f64()).min(to);
            let _ = anim.manager.set_playhead(&sid, t);
            if t >= to {
                anim.playing = None;
            }
            ctx.request_repaint();
        }
        anim.host.borrow_mut().playing = anim.playing.is_some();
        let (Some(camera), Some(home)) = (camera, home) else {
            return;
        };
        let storyboard_camera = anim.manager.active_storyboard().camera_at(home, t);
        let moved = anim.last_camera.is_none_or(|c| !same_pose(&c, &camera));
        if anim.playing.is_none()
            && moved
            && !pointer_down
            && anim.last_camera.is_some()
            && anim.manager.is_view_recording_on()
        {
            // A camera change made by the user becomes a view action.
            let _ = anim.manager.record_view(&sid, camera, t, t + 1.0);
            anim.last_camera = Some(camera);
            return;
        }
        if let Some(c) = storyboard_camera
            && (anim.playing.is_some() || anim.last_camera.is_none_or(|l| !same_pose(&l, &c)))
            && let Some(doc) = self.app.documents.active_mut()
        {
            doc.camera.eye = c.eye;
            doc.camera.target = c.target;
            doc.camera.up_vector = c.up;
            anim.last_camera = Some(c);
            return;
        }
        if anim.last_camera.is_none() || (!pointer_down && moved) {
            anim.last_camera = Some(camera);
        }
    }

    /// The storyboard timeline: storyboard tabs, the playback controls, the time ruler with
    /// the playhead and a row of action bars per actor.
    pub(crate) fn storyboard_bar(&mut self, ui: &mut Ui) {
        let pal = self.pal;
        let full = ui.max_rect();
        ui.painter().rect_filled(full, 0.0, pal.surface_200);
        let Some(id) = self.app.documents.active_id() else {
            return;
        };
        let view = self.design_view();
        let anim = self
            .animations
            .entry(id)
            .or_insert_with(AnimationState::new);
        let mut activate: Option<String> = None;
        let mut seek: Option<f64> = None;
        let mut play = false;
        let (sid, playhead) = anim.active();
        let end = anim.manager.active_storyboard().end().max(1.0);
        ui.horizontal(|ui| {
            for sb in anim.manager.storyboards() {
                if ui.selectable_label(sb.id() == sid, sb.name()).clicked() {
                    activate = Some(sb.id().to_owned());
                }
            }
            ui.separator();
            if ui
                .button("⏮")
                .on_hover_text("Back to Storyboard Beginning.")
                .clicked()
            {
                seek = Some(0.0);
            }
            let playing = anim.playing.is_some();
            if ui
                .button(if playing { "⏸" } else { "▶" })
                .on_hover_text(if playing {
                    "Pause"
                } else {
                    "Play Current Storyboard"
                })
                .clicked()
            {
                if playing {
                    anim.playing = None;
                } else {
                    play = true;
                }
            }
            if ui
                .button("⏭")
                .on_hover_text("Jump to Storyboard end.")
                .clicked()
            {
                seek = Some(end);
            }
            ui.label(format!("{playhead:.2} s"));
            if anim.manager.is_view_recording_on() {
                ui.label(egui::RichText::new("● View").color(Color32::from_rgb(0xDD, 0x22, 0x22)));
            }
        });
        let area = ui.available_rect_before_wrap();
        let (ruler, rows) = area.split_top_bottom_at_y(area.top() + 18.0);
        let x0 = ruler.left() + 140.0;
        let to_x = |t: f64| x0 + PIXELS_PER_SECOND * t as f32;
        let painter = ui.painter_at(area);
        let mut s = 0;
        while to_x(f64::from(s)) < ruler.right() {
            let x = to_x(f64::from(s));
            painter.line_segment(
                [pos2(x, ruler.bottom() - 6.0), pos2(x, ruler.bottom())],
                (1.0, pal.text),
            );
            painter.text(
                pos2(x + 2.0, ruler.top()),
                egui::Align2::LEFT_TOP,
                s.to_string(),
                egui::FontId::proportional(10.0),
                pal.text,
            );
            s += 1;
        }
        let response = ui.interact(
            ruler,
            ui.scope_id().with("storyboard-ruler"),
            Sense::click_and_drag(),
        );
        if let Some(p) = response.interact_pointer_pos()
            && (response.clicked() || response.dragged())
        {
            seek = Some((f64::from(p.x - x0) / f64::from(PIXELS_PER_SECOND)).max(0.0));
        }
        let sb = anim.manager.active_storyboard();
        let mut y = rows.top() + 2.0;
        for actor in sb.actors() {
            let name = match &actor {
                ActorKey::Component(p) => view
                    .as_ref()
                    .map(|v| v.display_name(p))
                    .filter(|n| !n.is_empty())
                    .unwrap_or_else(|| "Component".to_owned()),
                ActorKey::Camera => "Camera View".to_owned(),
                ActorKey::Annotation(_) => continue,
            };
            painter.text(
                pos2(rows.left() + 6.0, y),
                egui::Align2::LEFT_TOP,
                name,
                egui::FontId::proportional(11.0),
                pal.text,
            );
            for a in sb.all_actions().iter().filter(|a| *a.actor() == actor) {
                let color = match a.payload() {
                    ActionPayload::Visibility { .. } => Color32::from_rgb(0x9B, 0x59, 0xB6),
                    ActionPayload::View { .. } => Color32::from_rgb(0x2E, 0xCC, 0x71),
                    _ => pal.accent,
                };
                let r = Rect::from_min_size(
                    pos2(to_x(a.start().max(0.0)), y),
                    vec2((PIXELS_PER_SECOND * a.duration() as f32).max(4.0), 14.0),
                );
                painter.rect_filled(r, 2.0, color);
            }
            y += 18.0;
        }
        let px = to_x(playhead);
        painter.line_segment(
            [pos2(px, ruler.top()), pos2(px, area.bottom())],
            (2.0, pal.accent),
        );
        if let Some(s) = activate {
            let _ = anim.manager.activate(&s);
        }
        let (sid, _) = anim.active();
        if let Some(t) = seek {
            anim.playing = None;
            let _ = anim.manager.set_playhead(&sid, t);
            anim.last_camera = None;
        }
        if play {
            let from = if playhead >= end { 0.0 } else { playhead };
            if anim.manager.play(&sid, true, from, end).is_ok() {
                anim.playing = Some((Instant::now(), from, end));
            }
        }
    }
}
