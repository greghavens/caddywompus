//! The canvas and what floats over it (core-app-ui.md Appendix A): the environment
//! background, the layout grid, construction geometry with hover and selection highlights,
//! window selection, the browser palette at the top left with the comments bar under it,
//! the view cube at the top right, the navigation bar at the bottom centre, the message
//! tray at the bottom right and the marking menu.

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, Sense, Stroke, Ui, pos2, vec2};

use cw_design::construction::{ConstructionKey, OriginItem};
use cw_math::{Point3, Vector3};

use crate::browser::{self, NodeKind};
use crate::camera::{Camera, CameraType, SceneOrientation, ViewOrientation};
use crate::chrome::{Act, NavMode};
use crate::icons::{self, Icon};
use crate::labels::{label, menu_label};
use crate::selection::Selection;
use crate::shell::{Drag, Shell};
use crate::theme::{self, font, highlight, size, view_cube};
use crate::viewport::{self, Modifiers, Primitive, Shape, Source, VISUAL_STYLES, ViewRect};

/// One item of a menu the application builds when it opens.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MenuItem {
    /// A separator.
    Separator,
    /// A disabled heading.
    Header(String),
    /// An item running `command` with `argument`; `checked` makes it a check item.
    Item {
        /// The text.
        text: String,
        /// The command run.
        command: String,
        /// Its argument.
        argument: String,
        /// The check state of a check item.
        checked: Option<bool>,
        /// Enabled.
        enabled: bool,
    },
}

fn item(text: &str, command: &str, argument: &str, checked: Option<bool>) -> MenuItem {
    MenuItem::Item {
        text: text.to_owned(),
        command: command.to_owned(),
        argument: argument.to_owned(),
        checked,
        enabled: true,
    }
}

/// The colours Display Component Colors gives components in turn (linear values).
const COMPONENT_COLORS: [[f32; 3]; 8] = [
    [0.80, 0.25, 0.20],
    [0.20, 0.50, 0.80],
    [0.25, 0.65, 0.30],
    [0.85, 0.60, 0.15],
    [0.55, 0.30, 0.70],
    [0.15, 0.65, 0.65],
    [0.75, 0.35, 0.55],
    [0.50, 0.50, 0.20],
];

/// The visual styles in menu order with their text.
pub const VISUAL_STYLE_TEXT: [&str; 6] = [
    "Shaded",
    "Shaded with Hidden Edges",
    "Shaded with Visible Edges Only",
    "Wireframe",
    "Wireframe with Hidden Edges",
    "Wireframe with Visible Edges Only",
];

/// The environments in menu order with their text (the first follows the theme).
pub const ENVIRONMENT_TEXT: [(&str, &str); 7] = [
    ("", "Match Theme"),
    (theme::PHOTO_BOOTH, "Photo Booth"),
    (theme::RIVER_RUBICON, "River Rubicon"),
    ("DarkSky", "Dark Sky"),
    ("GreyRoom", "Grey Room"),
    ("InfinityPool", "Infinity Pool"),
    ("TranquilityBlue", "Tranquility Blue"),
];

/// The canvas effects in menu order.
pub const EFFECT_TEXT: [&str; 7] = [
    "Environment Dome",
    "Ground Plane",
    "Ground Shadow",
    "Ground Reflection",
    "Object Shadow",
    "Ambient Occlusion",
    "Anti-Aliasing",
];

/// The object visibility items in menu order (after All Work Features).
pub const OBJECT_VISIBILITY_TEXT: [&str; 13] = [
    "Origin Planes",
    "Origin Plane Names",
    "Origin Axes",
    "Origin Points",
    "Construction Planes",
    "Construction Plane Names",
    "Construction Axes",
    "Construction Points",
    "Sketches",
    "User Coordinate Systems",
    "Joint Origins",
    "Joint Origin Axes",
    "Joints",
];

/// The camera projections in menu order.
pub const CAMERA_TEXT: [&str; 3] = [
    "Orthographic",
    "Perspective",
    "Perspective with Ortho Faces",
];

/// The graphics presets in menu order.
pub const PRESET_TEXT: [&str; 3] = ["Performance", "Quality", "Custom"];

/// The four viewports of Multiple Views, in quadrant order: top left, top right, bottom
/// left, bottom right. The active quadrant uses the document's camera; the others keep
/// theirs here.
#[derive(Clone, Debug)]
pub struct SplitViews {
    /// The cameras of the quadrants (the active one is a stale copy).
    pub cameras: [Camera; 4],
    /// The active quadrant.
    pub active: usize,
}

impl SplitViews {
    /// The default split of `current`: Top at the top left, the current view at the top
    /// right (active), Front at the bottom left and Right at the bottom right, the three
    /// fixed views orthographic and fitted like the current one.
    #[must_use]
    pub fn new(current: Camera, scene: &SceneOrientation) -> Self {
        let fixed = |v: ViewOrientation| {
            let mut c = current;
            c.set_view_orientation(v, scene);
            c.camera_type = CameraType::Orthographic;
            c
        };
        Self {
            cameras: [
                fixed(ViewOrientation::Top),
                current,
                fixed(ViewOrientation::Front),
                fixed(ViewOrientation::Right),
            ],
            active: 1,
        }
    }

    /// The quadrant rectangles of `canvas`, split by a one-pixel divider.
    #[must_use]
    pub fn rects(canvas: Rect) -> [Rect; 4] {
        let c = canvas.center();
        let gap = 0.5;
        [
            Rect::from_min_max(canvas.min, pos2(c.x - gap, c.y - gap)),
            Rect::from_min_max(pos2(c.x + gap, canvas.min.y), pos2(canvas.max.x, c.y - gap)),
            Rect::from_min_max(pos2(canvas.min.x, c.y + gap), pos2(c.x - gap, canvas.max.y)),
            Rect::from_min_max(pos2(c.x + gap, c.y + gap), canvas.max),
        ]
    }
}

/// The canvas settings the navigation bar menus change.
#[allow(clippy::struct_excessive_bools)]
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CanvasSettings {
    /// The layout grid shows.
    pub layout_grid: bool,
    /// Snap to grid.
    pub snap_to_grid: bool,
    /// Incremental move.
    pub incremental_move: bool,
    /// The object visibility items switched off.
    pub hidden_objects: Vec<String>,
    /// Viewports are synchronized.
    pub synchronize_views: bool,
}

impl Default for CanvasSettings {
    fn default() -> Self {
        Self {
            layout_grid: true,
            snap_to_grid: true,
            incremental_move: false,
            hidden_objects: Vec::new(),
            synchronize_views: true,
        }
    }
}

fn effect_flag<'a>(
    e: &'a mut crate::preferences::CanvasEffects,
    name: &str,
) -> Option<&'a mut bool> {
    Some(match name {
        "Environment Dome" => &mut e.environment_dome,
        "Ground Plane" => &mut e.ground_plane,
        "Ground Shadow" => &mut e.ground_shadow,
        "Ground Reflection" => &mut e.ground_reflection,
        "Object Shadow" => &mut e.object_shadow,
        "Ambient Occlusion" => &mut e.ambient_occlusion,
        "Anti-Aliasing" => &mut e.anti_aliasing,
        _ => return None,
    })
}

/// The items of a drop-down the application builds when it opens.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn runtime_items(s: &Shell, id: &str) -> Vec<MenuItem> {
    let mut out = Vec::new();
    let camera_type = s
        .app
        .documents
        .active()
        .map_or(CameraType::Orthographic, |d| d.camera.camera_type);
    match id {
        "OrbitCommand" => {
            out.push(item(
                "Constrained Orbit",
                "OrbitCommand",
                "constrained",
                None,
            ));
            out.push(item("Free Orbit", "OrbitCommand", "free", None));
        }
        "ZoomFitCommandGroup" => {
            out.push(item("Zoom Window", "ZoomFitCommandGroup", "window", None));
            out.push(item("Fit", "ZoomFitCommandGroup", "fit", None));
        }
        "ViewVisualStyleCommand" | "SplitViewVisualStyleCommand" => {
            for (i, text) in VISUAL_STYLE_TEXT.iter().enumerate() {
                let on = usize::try_from(s.visual_style()).ok() == Some(i);
                out.push(item(
                    text,
                    "ViewVisualStyleCommand",
                    VISUAL_STYLES[i],
                    Some(on),
                ));
            }
        }
        "ViewEnvCommand" => {
            out.push(MenuItem::Header("Theme-optimized".to_owned()));
            for (i, (env, text)) in ENVIRONMENT_TEXT.iter().enumerate() {
                if i == 3 {
                    out.push(MenuItem::Separator);
                    out.push(MenuItem::Header("Other".to_owned()));
                }
                let on = s.chrome.environment == *env;
                out.push(item(text, "ViewEnvCommand", env, Some(on)));
            }
        }
        "ViewGraphicsPresetCommand" => {
            let current = s.app.preferences.graphics.graphics_preset() as i32;
            for (i, text) in PRESET_TEXT.iter().enumerate() {
                let on = usize::try_from(current).ok() == Some(i);
                out.push(item(
                    text,
                    "ViewGraphicsPresetCommand",
                    &i.to_string(),
                    Some(on),
                ));
            }
        }
        "ViewEffectCommand" => {
            let current = s.app.preferences.graphics.graphics_preset() as i32;
            let name = PRESET_TEXT
                .get(usize::try_from(current).unwrap_or(2))
                .copied()
                .unwrap_or("Custom");
            out.push(MenuItem::Item {
                text: format!("Graphics Preset: {name}"),
                command: String::new(),
                argument: String::new(),
                checked: Some(true),
                enabled: false,
            });
            out.push(MenuItem::Separator);
            let mut effects = s.app.preferences.graphics.settings().effects;
            for text in EFFECT_TEXT {
                let on = effect_flag(&mut effects, text).is_some_and(|f| *f);
                out.push(item(text, "ViewEffectCommand", text, Some(on)));
            }
        }
        "VisibilityOverrideCommand" => {
            let all = s.canvas.hidden_objects.is_empty();
            out.push(item(
                "All Work Features",
                "VisibilityOverrideCommand",
                "",
                Some(all),
            ));
            out.push(MenuItem::Separator);
            for text in OBJECT_VISIBILITY_TEXT {
                let on = !s.canvas.hidden_objects.iter().any(|h| h == text);
                out.push(item(text, "VisibilityOverrideCommand", text, Some(on)));
            }
            out.push(MenuItem::Separator);
        }
        "ViewCameraCommand" | "SplitViewCameraCommand" => {
            for (i, text) in CAMERA_TEXT.iter().enumerate() {
                let on = camera_type as usize == i;
                out.push(item(text, "ViewCameraCommand", &i.to_string(), Some(on)));
            }
        }
        "ViewLayoutGridCommand" => {
            let c = &s.canvas;
            out.push(item(
                "Layout Grid",
                "ViewLayoutGridCommand",
                "grid",
                Some(c.layout_grid),
            ));
            out.push(item(
                "Layout Grid Lock",
                "ViewLayoutGridCommand",
                "lock",
                Some(s.app.preferences.is_layout_grid_lock_enabled),
            ));
            out.push(item(
                "Snap to Grid",
                "ViewLayoutGridCommand",
                "snap",
                Some(c.snap_to_grid),
            ));
        }
        "SplitViewWindowSyncCommand" => {
            out.push(item(
                "Synchronize Views",
                "SplitViewWindowSyncCommand",
                "",
                Some(s.canvas.synchronize_views),
            ));
        }
        _ => {}
    }
    out
}

/// The marking menu ring: (position, command id) clockwise from north; an empty id is
/// the sketch sub-ring.
pub const MARKING_RING: [&str; 8] = [
    "RepeatCommand",
    "FusionPressPullCommand",
    "RedoCommand",
    "FusionHoleCommand",
    "",
    "FusionMoveCommand",
    "UndoCommand",
    "FusionDeleteCommand",
];

/// The sketch sub-ring, clockwise from north.
pub const SKETCH_RING: [&str; 8] = [
    "SketchStop",
    "ShapeRectangleTwoPoint",
    "DrawSpline",
    "ProjectNewCmd",
    "DrawPolyline",
    "Offset",
    "SketchDimension",
    "CircleCenterRadius",
];

/// The Design workspace canvas context list in order: command ids, `-` between groups.
const CONTEXT_LIST: &str = include_str!("../data/context-list.txt");

/// Where a right-click menu was opened.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MenuSource {
    /// The canvas (the marking menu's context list).
    Canvas,
    /// A browser node.
    Browser,
    /// A timeline item.
    Timeline,
}

/// What a right-click menu is opened on: each context-list command decides from this
/// whether it is offered, as the product's commands do when the menu opens.
#[derive(Clone, Debug)]
pub struct MenuContext {
    /// Where the menu was opened.
    pub source: MenuSource,
    /// The categories of each selected entity (filter names, most specific first).
    pub picks: Vec<Vec<String>>,
    /// Whether the cursor was over geometry when the canvas menu opened.
    pub over_geometry: bool,
    /// Whether the design is in direct modeling (no history).
    pub direct_modeling: bool,
    /// Whether the design is a part design.
    pub part_design: bool,
    /// Whether an occurrence among the picks is the active edit target.
    pub active_picked: bool,
    /// Whether the picked timeline item is suppressed.
    pub suppressed: bool,
    /// Whether the picked timeline item is a group.
    pub group: bool,
    /// Whether the picked timeline item has a dialog that edits it.
    pub editable: bool,
    /// Whether the picked timeline item takes its profile from a sketch that can be
    /// edited.
    pub profile_sketch: bool,
    /// What the picked sketch shows, when it is not the one being edited.
    pub sketch_display: Option<cw_design::export::SketchDisplay>,
    /// Whether a sketch is being edited.
    pub sketching: bool,
    /// The sketch commands that take what is picked in the open sketch.
    pub sketch_commands: Vec<&'static str>,
    /// Whether the menu is for the units setting.
    pub units: bool,
    /// Whether the menu is for the design type setting.
    pub design_type: bool,
    /// Whether the design itself was clicked in the browser.
    pub root: bool,
    /// Whether the menu is for the named views folder.
    pub named_views: bool,
    /// Whether anything is isolated.
    pub anything_isolated: bool,
    /// Whether a picked body or component is isolated.
    pub isolated_picked: bool,
}

impl MenuContext {
    /// A context opened at `source` on nothing in particular.
    #[must_use]
    pub const fn new(source: MenuSource) -> Self {
        Self {
            source,
            picks: Vec::new(),
            over_geometry: false,
            direct_modeling: false,
            part_design: false,
            active_picked: false,
            suppressed: false,
            group: false,
            editable: false,
            profile_sketch: false,
            sketch_display: None,
            sketching: false,
            sketch_commands: Vec::new(),
            units: false,
            design_type: false,
            root: false,
            named_views: false,
            anything_isolated: false,
            isolated_picked: false,
        }
    }

    /// Adds what the menu of a timeline item asks: a sketch opens for editing, a feature
    /// opens its dialog or the sketch of its profile. A sketch that is rolled back or
    /// suppressed is not offered.
    pub(crate) fn timeline_item(
        &mut self,
        key: cw_design::EntryKey,
        kind: Option<&cw_design::EntryKind>,
        document: Option<&crate::documents::OpenDocument>,
    ) {
        match kind {
            Some(cw_design::EntryKind::Sketch) => {
                let shown = document
                    .is_some_and(|d| crate::edit_feature::usable(d.design(), key).is_some());
                if shown && let Some(pick) = self.picks.last_mut() {
                    pick.push("Sketches".to_owned());
                }
                self.sketch_display = document
                    .map(crate::documents::OpenDocument::design)
                    .filter(|d| shown && d.open_sketch() != Some(key))
                    .and_then(|d| d.sketch_display(key).ok());
            }
            Some(cw_design::EntryKind::Construction(_)) => self.editable = true,
            Some(cw_design::EntryKind::Feature(_)) => {
                self.editable = true;
                self.profile_sketch = document.is_some_and(|d| {
                    crate::edit_feature::profile_sketch(d.design(), key).is_some()
                });
            }
            _ => {}
        }
    }

    fn any(&self, category: &str) -> bool {
        self.picks.iter().any(|p| p.iter().any(|c| c == category))
    }

    fn any_planar_solid_face(&self) -> bool {
        self.picks
            .iter()
            .any(|p| p.iter().any(|c| c == "Faces") && p.iter().any(|c| c == "SolidFaces"))
    }

    /// Whether the context-list command `id` is offered: each rule is the one the
    /// product's command applies when a menu opens.
    #[must_use]
    pub fn applies(&self, id: &str) -> bool {
        let picked = !self.picks.is_empty();
        let canvas = self.source == MenuSource::Canvas;
        let deletable = picked && !self.units && !self.design_type;
        match id {
            "PanCommand" | "ZoomCommand" => canvas && !picked,
            "ConstrainedOrbitCommand" | "SetOrbitCenterCommand" | "ResetOrbitCenterCommand" => {
                canvas && !self.over_geometry
            }
            "Extrude" => self.any("PlanarFaces") || self.any("Profiles"),
            "SketchCreate" => self.any("ConstructionPlanes") || self.any("PlanarFaces"),
            "FusionChamferCommand" => self.any("Edges"),
            "FusionShellBodyCommand" => self.any_planar_solid_face() || self.any("SolidFaces"),
            "FusionActivateLocalCompCmd" => self.any("Occurrences") && !self.active_picked,
            "NewAssemblyFromPartCommand" => self.part_design,
            "CreateSelectionGroupCmd" | "FusionPropertiesCommand" => deletable,
            "FusionDeleteCommand" => deletable,
            "SoftDeleteCommand" => deletable && !self.direct_modeling,
            "IsolateCmd" => {
                (self.any("Bodies") || self.any("Occurrences")) && !self.isolated_picked
            }
            "UnisolateCmd" => self.isolated_picked,
            "UnisolateAllCmd" => self.anything_isolated,
            "AppearanceCommand" => {
                self.any("Occurrences") || self.any("Bodies") || self.any("Faces")
            }
            "SketchActivate" => {
                self.picks.len() == 1
                    && ["Sketches", "SketchCurves", "SketchPoints", "Profiles"]
                        .iter()
                        .any(|c| self.any(c))
                    && !self.direct_modeling
                    && !self.sketching
            }
            "ProfileSketchActivate" => self.profile_sketch,
            "ShowSketchPoints"
            | "HideSketchPoints"
            | "ShowProjectedGeometries"
            | "HideProjectedGeometries"
            | "ShowConstructionGeometries"
            | "HideConstructionGeometries" => self
                .sketch_display
                .is_some_and(|d| crate::menu_commands::offers_display(id, d)),
            _ if crate::sketch_constraints::IDS.contains(&id) => self.sketch_commands.contains(&id),
            "FusionRollCommand" => self.any("Features"),
            "FusionSuppressCommand" => self.any("Features") && !self.suppressed,
            "FusionUnsuppressCommand" => self.any("Features") && self.suppressed,
            "FusionCreateGroupFeatureCommand" => self.any("Features") && !self.group,
            "FusionExpandGroupFeatureCommand" => self.any("Features") && self.group,
            "FusionEditFeatureCommand" => self.source == MenuSource::Timeline && self.editable,
            "FusionRenameTimelineEntryCommand" => self.source == MenuSource::Timeline,
            "FusionChangeDesignDocTypeCmd" => self.design_type,
            "FusionChangeActiveUnitsCommand" => self.units,
            "AddNamedViewCommand" => self.named_views,
            "VisibilityToggleCmd"
            | "SelectabilityToggleCmd"
            | "CopyCommand"
            | "CutCommand"
            | "FindInWindow" => deletable && !self.any("Features"),
            "ShowAllComponentsCmd" | "ShowAllBodiesCmd" => self.any("Occurrences"),
            "LookAtCommand" => self.any("Sketches") || self.any("ConstructionPlanes"),
            "FindInBrowser" => picked && self.source != MenuSource::Browser,
            "FusionFindInTimeline" => {
                (self.any("Sketches") || self.any("Features"))
                    && self.source != MenuSource::Timeline
            }
            "RenameBrowserCmd" => self.source == MenuSource::Browser && deletable,
            "FusionSaveAsSTLCommand" => self.any("Bodies") || self.any("Occurrences"),
            "SketchExportToDXFCommand" => {
                self.any("Sketches") && self.source != MenuSource::Timeline
            }
            crate::exchange::CAPTURE_HISTORY => self.root && self.direct_modeling,
            crate::exchange::DROP_HISTORY => self.root && !self.direct_modeling,
            _ => false,
        }
    }
}

/// The canvas context list's groups for `ctx`.
#[must_use]
pub fn context_groups(ctx: &MenuContext) -> Vec<Vec<&'static str>> {
    context_menu(&|id: &str| ctx.applies(id))
}

/// A menu context at `source` for `design` with nothing picked yet.
#[must_use]
pub fn design_context(design: &cw_design::Design, source: MenuSource) -> MenuContext {
    let mut ctx = MenuContext::new(source);
    ctx.direct_modeling = design.design_type() == cw_design::DesignType::Direct;
    ctx.part_design = design.design_intent() == cw_design::DesignIntent::Part;
    ctx
}

/// The menu context of a browser node: `base` with the node's entity picked, or the
/// setting or folder it stands for.
#[must_use]
pub fn browser_context(
    base: &MenuContext,
    kind: &NodeKind,
    entity: Option<&crate::selection::EntityRef>,
) -> MenuContext {
    let mut ctx = base.clone();
    match kind {
        NodeKind::Units => ctx.units = true,
        NodeKind::DesignType => ctx.design_type = true,
        NodeKind::NamedViews => ctx.named_views = true,
        NodeKind::Document(_) => {
            ctx.root = true;
            ctx.picks.push(vec!["Occurrences".to_owned()]);
        }
        _ => {}
    }
    if let Some(e) = entity {
        ctx.picks.push(e.categories().to_vec());
    }
    ctx
}

/// A right-click menu from the context list: the commands `applies` accepts, in the list's
/// order, split where the list has separators, empty groups dropped. The canvas, the
/// browser and the timeline all draw their menus from the one list.
#[must_use]
pub fn context_menu(applies: &dyn Fn(&str) -> bool) -> Vec<Vec<&'static str>> {
    let mut groups: Vec<Vec<&'static str>> = vec![Vec::new()];
    let mut seen = std::collections::BTreeSet::new();
    for line in CONTEXT_LIST.lines().filter(|l| !l.starts_with('#')) {
        if line == "-" {
            if groups.last().is_some_and(|g| !g.is_empty()) {
                groups.push(Vec::new());
            }
        } else if applies(line)
            && seen.insert(line)
            && let Some(g) = groups.last_mut()
        {
            g.push(line);
        }
    }
    groups.retain(|g| !g.is_empty());
    groups
}

/// The command and argument a context-list id runs.
fn context_command(id: &str) -> (&str, &str) {
    match id {
        "ConstrainedOrbitCommand" => ("OrbitCommand", "constrained"),
        other => (other, ""),
    }
}

/// The eye direction for a view cube part: the face normal plus the offsets of an edge
/// or corner, in the scene's axes.
#[must_use]
pub fn cube_direction(scene: &SceneOrientation, n: [f64; 3]) -> Vector3 {
    let (r, u, f) = (scene.right(), scene.up, scene.front);
    r * n[0] + u * n[1] - f * n[2]
}

/// The camera looking along `dir` (target → eye) at the same target and distance.
#[must_use]
pub fn look_along(camera: &Camera, scene: &SceneOrientation, dir: Vector3) -> Camera {
    let Some(d) = dir.try_normalized() else {
        return *camera;
    };
    let mut c = *camera;
    let distance = camera.distance().max(1e-6);
    c.eye = c.target + d * distance;
    let up = scene.up;
    c.up_vector = if d.dot(up).abs() > 1.0 - 1e-9 {
        let view = if d.dot(up) > 0.0 {
            ViewOrientation::Top
        } else {
            ViewOrientation::Bottom
        };
        scene.up_for(view, camera.up_vector).unwrap_or(scene.front)
    } else {
        (up - up.dot(d) * d).try_normalized().unwrap_or(up)
    };
    c
}

/// A camera between `a` and `b` at `t` in 0..=1: the eye direction and up turn, the
/// target and extents move.
#[must_use]
pub fn blend(a: &Camera, b: &Camera, t: f64) -> Camera {
    let t = t.clamp(0.0, 1.0);
    let mut c = *b;
    let lerp = |x: Vector3, y: Vector3| x * (1.0 - t) + y * t;
    let dir = lerp(a.eye_direction(), b.eye_direction())
        .try_normalized()
        .unwrap_or_else(|| b.eye_direction());
    let target = a.target + (b.target - a.target) * t;
    let dist = a.distance() * (1.0 - t) + b.distance() * t;
    c.target = target;
    c.eye = target + dir * dist;
    c.up_vector = lerp(a.up_vector, b.up_vector)
        .try_normalized()
        .unwrap_or(b.up_vector);
    if let (Ok(ea), Ok(eb)) = (a.get_extents(), b.get_extents()) {
        let _ = c.set_extents(ea.0 * (1.0 - t) + eb.0 * t, ea.1 * (1.0 - t) + eb.1 * t);
    }
    c
}

/// The layout grid spacing (cm) for the view extents: 25 cm major cells, five times
/// larger while more than eight major cells would cross the view.
#[must_use]
pub fn grid_major(view_extents: f64) -> f64 {
    let mut major = 25.0;
    while view_extents > 8.0 * major && major < 1e7 {
        major *= 5.0;
    }
    major
}

/// What the object visibility items hide, given an origin item or a construction kind.
fn hidden_by(hidden: &[String], key: &ConstructionKey, origin: Option<OriginItem>) -> bool {
    use cw_design::construction::ConstructionKind as K;
    let item = match (origin, key.kind()) {
        (Some(_), K::Plane) => "Origin Planes",
        (Some(_), K::Axis) => "Origin Axes",
        (Some(_), K::Point) => "Origin Points",
        (None, K::Plane) => "Construction Planes",
        (None, K::Axis) => "Construction Axes",
        (None, K::Point) => "Construction Points",
    };
    hidden.iter().any(|h| h == item)
}

impl Shell {
    /// Runs a canvas command (navigation bar, view cube, marking menu). Returns whether
    /// `id` is one.
    #[allow(clippy::too_many_lines)]
    pub(crate) fn run_canvas_command(&mut self, id: &str, arg: &str) -> bool {
        match id {
            "OrbitCommand" => {
                if !arg.is_empty() {
                    self.chrome.free_orbit = arg == "free";
                }
                self.chrome.nav_mode = Some(NavMode::Orbit);
            }
            "PanCommand" => self.chrome.nav_mode = Some(NavMode::Pan),
            "ZoomCommand" => self.chrome.nav_mode = Some(NavMode::Zoom),
            "ZoomFitCommandGroup" => {
                if !arg.is_empty() {
                    self.chrome.zoom_window = arg == "window";
                }
                if self.chrome.zoom_window {
                    self.chrome.nav_mode = Some(NavMode::ZoomWindow);
                } else {
                    self.fit();
                }
            }
            "LookAtCommand" => self.look_at_selection(),
            "ViewEnvCommand" => arg.clone_into(&mut self.chrome.environment),
            "ViewGraphicsPresetCommand" => {
                if let Ok(v) = arg.parse::<i32>() {
                    let _ = self.app.preferences.graphics.set_graphics_preset(v);
                    self.app.apply_preferences();
                }
            }
            "ViewEffectCommand" => {
                let mut e = self.app.preferences.graphics.settings().effects;
                if let Some(f) = effect_flag(&mut e, arg) {
                    *f = !*f;
                    self.app.preferences.graphics.choose_effects(e);
                    self.app.apply_preferences();
                }
            }
            "VisibilityOverrideCommand" => {
                let hidden = &mut self.canvas.hidden_objects;
                if arg.is_empty() {
                    if hidden.is_empty() {
                        *hidden = OBJECT_VISIBILITY_TEXT
                            .iter()
                            .map(|s| (*s).to_owned())
                            .collect();
                    } else {
                        hidden.clear();
                    }
                } else if let Some(i) = hidden.iter().position(|h| h == arg) {
                    hidden.remove(i);
                } else {
                    hidden.push(arg.to_owned());
                }
            }
            "ViewCameraCommand" => {
                if let Ok(v) = arg.parse::<i32>()
                    && let Ok(t) = CameraType::from_value(v)
                    && let Some(d) = self.app.documents.active_mut()
                {
                    d.camera.camera_type = t;
                }
            }
            "ViewLayoutGridCommand" => match arg {
                "grid" => self.canvas.layout_grid = !self.canvas.layout_grid,
                "lock" => {
                    let p = &mut self.app.preferences;
                    p.is_layout_grid_lock_enabled = !p.is_layout_grid_lock_enabled;
                }
                _ => self.canvas.snap_to_grid = !self.canvas.snap_to_grid,
            },
            "DefineGridCmd" => {
                let unit = crate::grid_dialogs::active_unit(self);
                self.grid_dialog = Some(crate::grid_dialogs::GridDialog::Grid(
                    crate::grid_dialogs::GridValues::of(&self.app.preferences.grid, unit),
                ));
            }
            "SetSnapValueCmd" => {
                let unit = crate::grid_dialogs::active_unit(self);
                self.grid_dialog = Some(crate::grid_dialogs::GridDialog::Increments(
                    crate::grid_dialogs::GridValues::of(&self.app.preferences.grid, unit),
                ));
            }
            "FusionChangeActiveUnitsCommand" | "ChangeActiveUnitsCommand" => {
                self.open_units_dialog();
            }
            "GroundPlaneOffsetCommand" => {
                self.ground_dialog = Some(self.ground_plane);
            }
            "SetOrbitCenterCommand" => {
                self.picking_orbit_center = true;
                self.status = "Click the point to orbit about".to_owned();
            }
            "ResetOrbitCenterCommand" => {
                self.orbit_center = None;
                self.picking_orbit_center = false;
            }
            "ToggleIncrementalMoveCmd" => {
                self.canvas.incremental_move = !self.canvas.incremental_move;
            }
            "SplitViewWindowSyncCommand" => {
                self.canvas.synchronize_views = !self.canvas.synchronize_views;
            }
            "MultiViewCmd" => {
                if self.split_views.is_none()
                    && let Some(d) = self.app.documents.active()
                {
                    self.split_views = Some(SplitViews::new(d.camera, &d.scene));
                }
            }
            "SingleViewCmd" => self.split_views = None,
            "SplitViewResetCmd" => {
                if self.split_views.is_some()
                    && let Some(d) = self.app.documents.active()
                {
                    self.split_views = Some(SplitViews::new(d.camera, &d.scene));
                }
            }
            "NamedViewCommand" => {
                let view = match arg {
                    "TOP" => Some(ViewOrientation::Top),
                    "FRONT" => Some(ViewOrientation::Front),
                    "RIGHT" => Some(ViewOrientation::Right),
                    _ => None,
                };
                let saved = self.saved_view(arg);
                if let Some(d) = self.app.documents.active() {
                    let to = match (view, saved) {
                        (_, Some(c)) => c,
                        (Some(v), None) => {
                            let mut c = d.camera;
                            c.set_view_orientation(v, &d.scene);
                            c
                        }
                        (None, None) => d.home,
                    };
                    self.transition_to(to);
                }
            }
            "GoHomeCommand" => {
                if let Some(d) = self.app.documents.active() {
                    let to = d.home;
                    self.transition_to(to);
                }
            }
            "SetHomeCommand" => {
                if let Some(d) = self.app.documents.active_mut() {
                    d.home = d.camera;
                    d.home.is_fit_view = arg == "fit";
                }
            }
            "ResetHomeCommand" => {
                let aspect = self.rect.aspect();
                if let Some(d) = self.app.documents.active_mut() {
                    d.home = Camera::new_design(&d.scene, aspect);
                }
            }
            "SetFrontCommand" | "SetTopCommand" => {
                if let Some(d) = self.app.documents.active_mut() {
                    let (right, up, back) = d.camera.basis();
                    let _ = right;
                    d.scene = if id == "SetFrontCommand" {
                        SceneOrientation { front: -back, up }
                    } else {
                        let front = (d.scene.front - d.scene.front.dot(back) * back)
                            .try_normalized()
                            .unwrap_or(-up);
                        SceneOrientation { front, up: back }
                    };
                }
            }
            "ResetFrontCommand" => {
                let o = self.app.preferences.general.default_modeling_orientation();
                if let Some(d) = self.app.documents.active_mut() {
                    d.scene = SceneOrientation::of_modeling_orientation(o);
                }
            }
            "ViewCubeSizeCommand" => {
                if let Ok(v) = arg.parse::<i32>() {
                    let _ = self.app.preferences.general.set_view_cube_size(v);
                }
            }
            "RepeatCommand" => {
                if let Some(last) = self.chrome.last_command.clone() {
                    self.run_command(&last, "", &mut crate::shell::DesktopPrompter);
                }
            }
            _ => return false,
        }
        true
    }

    /// Starts an animated move of the active camera to `to`.
    pub(crate) fn transition_to(&mut self, to: Camera) {
        if let Some(d) = self.app.documents.active() {
            self.transition = Some((d.camera, to, None));
        }
    }

    pub(crate) fn fit(&mut self) {
        let aspect = self.rect.aspect();
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let mut c = doc.camera;
        let mut bounds = cw_math::BoundingBox3::EMPTY;
        for primitive in crate::modeling::sketch_scene(doc.design()) {
            for p in viewport::shape_points(&primitive.shape) {
                bounds.expand(p);
            }
        }
        self.body_meshes().extend_bounds(&mut bounds, None);
        if bounds.is_empty() {
            let r = grid_major(c.view_extents()).max(25.0) / 2.0;
            bounds = cw_math::BoundingBox3::new(Point3::new(-r, -r, -r), Point3::new(r, r, r));
        }
        c.fit_box(bounds.min, bounds.max, aspect);
        self.transition_to(c);
    }

    /// The menu context at `source` for the active design and its selection.
    pub(crate) fn menu_context(&self, source: MenuSource) -> MenuContext {
        let Some(d) = self.app.documents.active() else {
            return MenuContext::new(source);
        };
        let mut ctx = design_context(d.design(), source);
        (ctx.anything_isolated, ctx.isolated_picked) = self.isolation_state();
        ctx.sketching = self.sketch.is_some();
        ctx.sketch_commands = self.applicable_sketch_commands();
        ctx.sketch_display = self
            .displayed_sketch()
            .and_then(|k| d.design().sketch_display(k).ok());
        ctx.picks = d
            .selection
            .iter()
            .map(|s| s.entity.categories().to_vec())
            .collect();
        ctx
    }

    fn look_at_selection(&mut self) {
        let Some(d) = self.app.documents.active() else {
            return;
        };
        let picked: Vec<String> = d
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let prims = viewport::construction_scene(d.design());
        let normal = prims.iter().find_map(|p| {
            let id = p.entity.as_ref()?.id().to_owned();
            if !picked.contains(&id) {
                return None;
            }
            match &p.shape {
                Shape::Polygon(pts) if pts.len() >= 3 => {
                    let n = (pts[1] - pts[0]).cross(pts[2] - pts[0]);
                    let n = n.try_normalized()?;
                    Some(if n.dot(d.camera.eye_direction()) < 0.0 {
                        -n
                    } else {
                        n
                    })
                }
                _ => None,
            }
        });
        match normal {
            Some(n) => {
                let to = look_along(&d.camera, &d.scene, n);
                self.transition_to(to);
            }
            None => self.status = "Select a plane or face to look at".to_owned(),
        }
    }

    /// The canvas: background, grid, geometry and highlights, then what floats over it.
    pub(crate) fn canvas(&mut self, ui: &mut Ui) {
        self.settle_edits();
        let mut acts = Vec::new();
        let full = ui.max_rect();
        let canvas = self.split_viewports(ui, full);
        let inner = canvas.shrink(size::CANVAS_PADDING);
        if self.chrome.browser {
            self.browser_palette(ui, inner);
        }
        self.view_cube(ui, inner);
        if self.chrome.nav_bar {
            self.nav_bar(ui, canvas, &mut acts);
        }
        self.message_tray(ui, inner);
        self.dimension_window(ui.ctx(), canvas);
        self.marking_menu(ui, &mut acts);
        self.apply(acts);
    }

    /// Draws the viewports: the whole canvas, or with Multiple Views the inactive
    /// quadrants first and the active one last (it keeps the interaction state). Returns
    /// the active viewport's rectangle, where the view cube and menus go.
    fn split_viewports(&mut self, ui: &mut Ui, canvas: Rect) -> Rect {
        let Some(mut split) = self.split_views.take() else {
            self.viewport(ui, canvas, 0);
            return canvas;
        };
        let rects = SplitViews::rects(canvas);
        ui.painter()
            .rect_filled(canvas, 0.0, self.pal.divider_strong);
        for (i, r) in rects.iter().enumerate() {
            if i == split.active {
                continue;
            }
            let Some(d) = self.app.documents.active_mut() else {
                break;
            };
            std::mem::swap(&mut d.camera, &mut split.cameras[i]);
            self.pane_active = false;
            let clicked = self.viewport(ui, *r, i);
            self.pane_active = true;
            if let Some(d) = self.app.documents.active_mut() {
                std::mem::swap(&mut d.camera, &mut split.cameras[i]);
                if clicked {
                    let a = split.active;
                    split.cameras[a] = d.camera;
                    d.camera = split.cameras[i];
                    split.active = i;
                    self.release_view();
                }
            }
        }
        let active = rects[split.active];
        self.viewport(ui, active, split.active);
        ui.painter().rect_stroke(
            active,
            0.0,
            Stroke::new(1.0, self.pal.accent),
            egui::StrokeKind::Inside,
        );
        self.split_views = Some(split);
        active
    }

    /// Advances a camera transition.
    fn step_transition(&mut self, ui: &Ui) {
        let Some((from, to, start)) = self.transition else {
            return;
        };
        let now = ui.input(|i| i.time);
        let start = start.unwrap_or(now);
        let animate = self
            .app
            .preferences
            .graphics
            .settings()
            .is_animate_view_transitions;
        let t = if animate {
            (now - start) / f64::from(view_cube::TRANSITION)
        } else {
            1.0
        };
        if let Some(d) = self.app.documents.active_mut() {
            d.camera = blend(&from, &to, t);
        }
        if t >= 1.0 {
            self.transition = None;
        } else {
            self.transition = Some((from, to, Some(start)));
            ui.ctx().request_repaint();
        }
    }

    #[allow(clippy::too_many_lines)]
    fn viewport(&mut self, ui: &mut Ui, canvas: Rect, slot: usize) -> bool {
        self.step_transition(ui);
        self.hold_view();
        let theme = self.theme(ui.ctx());
        let env = theme::environment(&self.chrome.environment, theme);
        let sketch_preview_color = env.sketch_preview;
        let response = ui.interact(
            canvas,
            ui.scope_id().with(("canvas", slot)),
            Sense::click_and_drag(),
        );
        let pressed = response.is_pointer_button_down_on();
        let painter = ui.painter_at(canvas);
        let origin = canvas.min;
        self.rect = ViewRect {
            width: f64::from(canvas.width()),
            height: f64::from(canvas.height()),
        };
        let rect = self.rect;
        if let Some(doc) = self.app.documents.active() {
            let pixel = viewport::pixel_size(&doc.camera, rect);
            let unit = doc.design().distance_display_units();
            self.snap.view_changed(unit, pixel);
        }
        painter.rect_filled(canvas, 0.0, env.background);
        let reversed = self.app.preferences.general.is_zoom_direction_reversed;
        let constrained =
            self.app.preferences.general.default_orbit() == 0 && !self.chrome.free_orbit;
        let touchpad = self.app.preferences.general.is_touchpad_used_for_gestures;
        let nav_mode = self.chrome.nav_mode;
        let layout_grid = self.canvas.layout_grid;
        let fixed_grid = {
            let g = &self.app.preferences.grid;
            let unit = crate::grid_dialogs::active_unit(self);
            (!g.adaptive_grid).then(|| {
                (
                    unit.unit().to_internal(g.spacing(unit)),
                    g.subdivisions(unit).max(1),
                )
            })
        };
        let hidden = self.canvas.hidden_objects.clone();
        if response.secondary_clicked() {
            let at = response.interact_pointer_pos();
            self.chrome.marking = at;
            self.marking_sketch = false;
            self.marking_over_geometry =
                at.zip(self.app.documents.active()).is_some_and(|(p, d)| {
                    let prims = viewport::construction_scene(d.design());
                    let local = [f64::from(p.x - origin.x), f64::from(p.y - origin.y)];
                    viewport::pick(&prims, &d.camera, rect, local).is_some()
                });
        }
        // Set Orbit Center: the next click picks the centre.
        let picking_center = self.picking_orbit_center;
        if picking_center
            && response.clicked_by(egui::PointerButton::Primary)
            && let Some(p) = response.interact_pointer_pos()
            && let Some(d) = self.app.documents.active()
        {
            let at = [f64::from(p.x - origin.x), f64::from(p.y - origin.y)];
            self.orbit_center = Some(viewport::point_under(&d.camera, rect, at));
            self.picking_orbit_center = false;
        }
        // A sketch tool takes the clicks; Esc puts it down.
        let sketching = self.sketch.as_ref().is_some_and(|s| s.tool.is_some())
            || (self.sketch.is_some() && self.click_edit.is_some());
        if sketching {
            if ui.input(|i| i.key_pressed(egui::Key::Escape))
                && let Some(s) = self.sketch.as_mut()
            {
                s.tool = None;
                s.points.clear();
                self.click_edit = None;
            }
            if response.clicked_by(egui::PointerButton::Primary)
                && let Some(p) = response.interact_pointer_pos()
            {
                let at = [f64::from(p.x - origin.x), f64::from(p.y - origin.y)];
                self.sketch_click(rect, at);
            }
            let hover = response
                .hover_pos()
                .map(|p| [f64::from(p.x - origin.x), f64::from(p.y - origin.y)]);
            self.sketch_preview(&painter, origin, rect, hover, sketch_preview_color);
        }
        // Sketch Dimension places its text with a click beside what is measured.
        let placing = response
            .clicked_by(egui::PointerButton::Primary)
            .then(|| response.interact_pointer_pos())
            .flatten()
            .and_then(|p| {
                let at = [f64::from(p.x - origin.x), f64::from(p.y - origin.y)];
                self.dimension_place(rect, at)
            });
        let meshes = self.body_meshes();
        let pivot = self.orbit_center;
        let Some(doc) = self.app.documents.active_mut() else {
            return pressed;
        };
        let local = |p: Pos2| [f64::from(p.x - origin.x), f64::from(p.y - origin.y)];
        let mods = ui.input(|i| i.modifiers);
        let ctrl = mods.ctrl || mods.command;
        // Navigation: the middle button, or the left button in a navigation-bar mode.
        let left_nav = nav_mode.is_some() && response.dragged_by(egui::PointerButton::Primary);
        if response.dragged_by(egui::PointerButton::Middle) || left_nav {
            let d = response.drag_delta();
            let (dx, dy) = (f64::from(d.x), f64::from(d.y));
            let mode = if left_nav {
                nav_mode
            } else if mods.shift && ctrl {
                Some(NavMode::Zoom)
            } else if mods.shift {
                Some(NavMode::Orbit)
            } else {
                Some(NavMode::Pan)
            };
            match mode {
                Some(NavMode::Zoom) => {
                    let c = [rect.width / 2.0, rect.height / 2.0];
                    viewport::zoom_at(&mut doc.camera, rect, 1.0 + dy * 0.005, c);
                }
                Some(NavMode::Orbit) => {
                    let scene = doc.scene;
                    viewport::orbit_about(&mut doc.camera, &scene, dx, dy, constrained, pivot);
                }
                Some(NavMode::Pan) => viewport::pan(&mut doc.camera, rect, dx, dy),
                Some(NavMode::ZoomWindow) | None => {}
            }
        }
        if let Some(hover) = response.hover_pos() {
            let wheel: Vec<(egui::MouseWheelUnit, egui::Vec2)> = ui.input(|i| {
                i.events
                    .iter()
                    .filter_map(|e| match e {
                        egui::Event::MouseWheel { unit, delta, .. } => Some((*unit, *delta)),
                        _ => None,
                    })
                    .collect()
            });
            for (unit, d) in wheel {
                let factor =
                    viewport::wheel_factor(crate::shell::wheel_eighths(unit, d.y), reversed);
                if touchpad && !ctrl {
                    let (dx, dy) = (f64::from(d.x), f64::from(d.y));
                    if mods.shift {
                        let scene = doc.scene;
                        viewport::orbit_about(&mut doc.camera, &scene, dx, dy, constrained, pivot);
                    } else {
                        viewport::pan(&mut doc.camera, rect, dx, dy);
                    }
                } else {
                    viewport::zoom_at(&mut doc.camera, rect, factor, local(hover));
                }
            }
        }
        // A locked view stays where it was.
        self.hold_view();
        let Some(doc) = self.app.documents.active_mut() else {
            return pressed;
        };
        // The scene.
        let sheet_model = crate::manufacturing::sheet_models::geometry(doc);
        let camera = doc.camera;
        let root = doc.design().root_component_key();
        let origin_of = |k: &ConstructionKey| {
            OriginItem::PLANES
                .iter()
                .chain(OriginItem::AXES.iter())
                .chain(std::iter::once(&OriginItem::Point))
                .find(|o| doc.design().origin_construction(root, **o).ok().as_ref() == Some(k))
                .copied()
        };
        let mut prims: Vec<Primitive> = Vec::new();
        if layout_grid {
            // The adaptive grid: five minor cells per major cell, sized to the view. The
            // fixed grid: the set spacing and subdivisions. At least one major cell each way.
            let (major, divisions) = fixed_grid
                .filter(|(m, _)| *m > 0.0)
                .unwrap_or_else(|| (grid_major(camera.view_extents()), 5));
            let minor = major / f64::from(divisions);
            let count = i32::try_from(divisions).unwrap_or(5);
            prims.extend(viewport::grid(&doc.scene, minor, count));
        }
        let mut origins = Vec::new();
        for p in viewport::construction_scene(doc.design()) {
            if let Source::Construction(k) = &p.source {
                let o = origin_of(k);
                if hidden_by(&hidden, k, o) {
                    continue;
                }
                origins.push(o);
            } else {
                origins.push(None);
            }
            prims.push(p);
        }
        let form_start = prims.len();
        if let Some(form) = doc.form.as_ref() {
            for p in crate::modeling::forms::scene(form) {
                origins.push(None);
                prims.push(p);
            }
        }
        let form_end = prims.len();
        let line_types = if sheet_model.is_some() {
            std::collections::HashMap::new()
        } else {
            crate::sketch_constraints::line_types(doc.design())
        };
        let sketches = match &sheet_model {
            Some(model) => crate::manufacturing::sheet_models::sketch_scene(model),
            None => crate::modeling::sketch_scene(doc.design()),
        };
        for p in sketches {
            origins.push(None);
            prims.push(p);
        }
        if self
            .plastic_dialog
            .as_ref()
            .is_some_and(crate::plastics::PlasticDialog::uses_positions)
        {
            for (_, _, marker) in crate::modeling::plastic_positions(doc.design()) {
                origins.push(None);
                prims.push(marker);
            }
        } else if let Some(open) = doc.design().open_sketch() {
            // The points of the open sketch, to constrain, dimension and draw from.
            for (k, _, marker) in crate::modeling::plastic_positions(doc.design()) {
                if k == open {
                    origins.push(None);
                    prims.push(marker);
                }
            }
        }
        // A line or point under the pointer wins over a face; a face over a plane or profile.
        let priority = self.priority;
        let drag_mode = self.drag_mode;
        let pick_at = |px: [f64; 2]| -> Option<Selection> {
            if let Some(p) = viewport::pick(&prims[form_start..form_end], &camera, rect, px) {
                return p.entity.clone().map(|e| Selection::new(e, None));
            }
            let prim = viewport::pick(&prims, &camera, rect, px);
            if let Some(p) = prim
                && !matches!(p.shape, Shape::Polygon(_))
            {
                return p.entity.clone().map(|e| Selection::new(e, None));
            }
            let face = crate::modeling::pick_face(&meshes, &camera, rect, px);
            let edge = crate::modeling::pick_edge(&meshes, &camera, rect, px);
            let hit = crate::modeling::pick_vertex(&meshes, &camera, rect, px)
                .or_else(|| edge.clone())
                .or_else(|| face.clone())
                .or_else(|| {
                    prim.and_then(|p| p.entity.clone())
                        .map(|e| Selection::new(e, None))
                });
            crate::select_tools::prioritised(priority, hit, face, edge)
        };
        // Selection.
        let selecting = nav_mode.is_none() && !picking_center && !sketching;
        if selecting
            && response.clicked_by(egui::PointerButton::Primary)
            && let Some(p) = response.interact_pointer_pos()
        {
            let hit = pick_at(local(p));
            let on_sketch = hit.as_ref().is_some_and(|h| {
                self.sketch.as_ref().is_some_and(|s| {
                    crate::sketch_constraints::sketch_item(s.sketch, h.entity.id()).is_some()
                })
            });
            if let (
                Some(at),
                false,
                Some(crate::modeling::FeatureDialog::SketchDimension { text, .. }),
            ) = (placing, on_sketch, self.feature_dialog.as_mut())
            {
                *text = Some(at);
            } else {
                viewport::click(
                    &mut doc.selection,
                    hit,
                    Modifiers {
                        shift: mods.shift,
                        ctrl,
                    },
                );
            }
        }
        // With no tool in use a drag moves the open sketch's geometry.
        let mut drag_preview = None;
        if let Some(session) = self.sketch.as_mut().filter(|_| selecting) {
            if response.drag_started_by(egui::PointerButton::Primary)
                && let Some(p) = ui.input(|i| i.pointer.press_origin())
                && let Some(at) =
                    crate::modeling::plane_point(&session.plane, &camera, rect, local(p))
            {
                session.drag = pick_at(local(p))
                    .and_then(|hit| {
                        crate::sketch_constraints::sketch_item(session.sketch, hit.entity.id())
                    })
                    .map(|item| (item, at));
            }
            if let Some((item, from)) = session.drag {
                let to = response.interact_pointer_pos().and_then(|p| {
                    crate::modeling::plane_point(&session.plane, &camera, rect, local(p))
                });
                match to {
                    Some(to) if response.dragged_by(egui::PointerButton::Primary) => {
                        drag_preview = doc
                            .design()
                            .sketch_drag_preview(session.sketch, item, from, to)
                            .ok()
                            .flatten()
                            .map(|curves| (session.plane, curves));
                    }
                    Some(to) => {
                        session.drag = None;
                        if let Err(e) =
                            doc.design_mut()
                                .drag_sketch_item(session.sketch, item, from, to)
                        {
                            self.status = e.message().to_owned();
                        }
                    }
                    None => session.drag = None,
                }
            }
        }
        let dragging = self.sketch.as_ref().is_some_and(|s| s.drag.is_some());
        if response.drag_started_by(egui::PointerButton::Primary)
            && !dragging
            && let Some(p) = response.interact_pointer_pos()
            && (selecting || nav_mode == Some(NavMode::ZoomWindow))
        {
            self.drag = Some(if nav_mode == Some(NavMode::ZoomWindow) {
                Drag::Window(local(p))
            } else {
                match drag_mode {
                    crate::select_tools::DragMode::Window => Drag::Window(local(p)),
                    crate::select_tools::DragMode::Freeform => Drag::Freeform(vec![local(p)]),
                    crate::select_tools::DragMode::Paint => {
                        if !mods.shift && !ctrl {
                            doc.selection.clear();
                        }
                        Drag::Paint
                    }
                }
            });
        }
        // Paint Selection takes what the pointer passes over.
        if matches!(self.drag, Some(Drag::Paint)) {
            if let Some(p) = response.interact_pointer_pos()
                && let Some(hit) = pick_at(local(p))
            {
                if ctrl && !mods.shift {
                    doc.selection.remove(&hit.entity);
                } else {
                    doc.selection.add(hit);
                }
            }
            if response.drag_stopped() || response.interact_pointer_pos().is_none() {
                self.drag = None;
            }
        }
        // Freeform Selection takes what lies inside the outline drawn.
        if let Some(Drag::Freeform(outline)) = &mut self.drag {
            if let Some(p) = response.interact_pointer_pos() {
                let q = local(p);
                if outline
                    .last()
                    .is_none_or(|l| (l[0] - q[0]).hypot(l[1] - q[1]) > 2.0)
                {
                    outline.push(q);
                }
            }
            #[allow(clippy::cast_possible_truncation)]
            let pts: Vec<egui::Pos2> = outline
                .iter()
                .map(|q| pos2(origin.x + q[0] as f32, origin.y + q[1] as f32))
                .collect();
            painter.add(egui::Shape::closed_line(
                pts,
                Stroke::new(1.0, highlight::window_border()),
            ));
            if response.drag_stopped() || response.interact_pointer_pos().is_none() {
                let outline = outline.clone();
                let inside = |q: [f64; 2]| crate::select_tools::in_outline(&outline, q);
                let mut hits: Vec<Selection> = prims
                    .iter()
                    .filter(|p| {
                        let pts = viewport::shape_points(&p.shape);
                        !pts.is_empty()
                            && pts
                                .iter()
                                .all(|w| viewport::project(&camera, rect, *w).is_some_and(inside))
                    })
                    .filter_map(|p| p.entity.clone())
                    .map(|e| Selection::new(e, None))
                    .collect();
                hits.extend(crate::select_tools::area_hits(
                    &meshes, &camera, rect, false, &inside,
                ));
                viewport::window_select(
                    &mut doc.selection,
                    hits,
                    Modifiers {
                        shift: mods.shift,
                        ctrl,
                    },
                );
                self.drag = None;
            }
        }
        if let Some(Drag::Window(a)) = self.drag.clone() {
            if let Some(p) = response
                .interact_pointer_pos()
                .or_else(|| response.hover_pos())
            {
                let b = local(p);
                #[allow(clippy::cast_possible_truncation)]
                let to = |q: [f64; 2]| pos2(origin.x + q[0] as f32, origin.y + q[1] as f32);
                let r = Rect::from_two_pos(to(a), to(b));
                let crossing = b[0] < a[0];
                if crossing {
                    painter.rect_filled(r, 0.0, highlight::crossing_fill());
                    let st = Stroke::new(1.0, highlight::crossing_border());
                    for (s, e) in [
                        (r.left_top(), r.right_top()),
                        (r.right_top(), r.right_bottom()),
                        (r.right_bottom(), r.left_bottom()),
                        (r.left_bottom(), r.left_top()),
                    ] {
                        painter.extend(egui::Shape::dashed_line(&[s, e], st, 4.0, 3.0));
                    }
                } else {
                    painter.rect_filled(r, 0.0, highlight::window_fill());
                    painter.rect_stroke(
                        r,
                        0.0,
                        Stroke::new(1.0, highlight::window_border()),
                        egui::StrokeKind::Middle,
                    );
                }
                if response.drag_stopped() {
                    if nav_mode == Some(NavMode::ZoomWindow) {
                        let c = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                        let w = (b[0] - a[0]).abs().max(4.0);
                        let h = (b[1] - a[1]).abs().max(4.0);
                        let f = (w / rect.width).max(h / rect.height);
                        viewport::pan(
                            &mut doc.camera,
                            rect,
                            rect.width / 2.0 - c[0],
                            rect.height / 2.0 - c[1],
                        );
                        let mid = [rect.width / 2.0, rect.height / 2.0];
                        viewport::zoom_at(&mut doc.camera, rect, f, mid);
                    } else {
                        let mut hits: Vec<Selection> =
                            viewport::window(&prims, &camera, rect, a, b)
                                .into_iter()
                                .filter_map(|h| h.entity.clone())
                                .map(|e| Selection::new(e, None))
                                .collect();
                        let (lo, hi) = (
                            [a[0].min(b[0]), a[1].min(b[1])],
                            [a[0].max(b[0]), a[1].max(b[1])],
                        );
                        let inside = |q: [f64; 2]| {
                            q[0] >= lo[0] && q[0] <= hi[0] && q[1] >= lo[1] && q[1] <= hi[1]
                        };
                        hits.extend(crate::select_tools::area_hits(
                            &meshes, &camera, rect, crossing, &inside,
                        ));
                        viewport::window_select(
                            &mut doc.selection,
                            hits,
                            Modifiers {
                                shift: mods.shift,
                                ctrl,
                            },
                        );
                    }
                    self.drag = None;
                }
            } else {
                self.drag = None;
            }
        }
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let hovered = response
            .hover_pos()
            .and_then(|p| pick_at(local(p)))
            .map(|h| h.entity.id().to_owned());
        let model_edge = if env.background.r() < 128 {
            Color32::from_gray(200)
        } else {
            Color32::BLACK
        };
        let style = crate::scene::Style::of(self.visual_style());
        let graphics = self.app.preferences.graphics.settings();
        let (dimming, smooth) = (graphics.hidden_edge_dimming, graphics.effects.anti_aliasing);
        let component_colors = self.component_colors;
        // Bodies show the root component's appearance, or its material's.
        let body_color = self.app.documents.active().and_then(|d| {
            let design = d.design();
            let material = design
                .component_material(design.root_component_key())
                .unwrap_or_default();
            let appearance = design
                .appearance(&cw_design::assets::AppearanceOwner::Root)
                .ok()
                .flatten();
            crate::materials::libraries().body_color(&material, appearance.as_deref())
        });
        let owners = component_colors.then(|| {
            self.app
                .documents
                .active()
                .map(|doc| doc.design().solid_body_components())
                .unwrap_or_default()
        });
        let overrides: std::collections::BTreeMap<_, _> = self
            .app
            .documents
            .active()
            .filter(|_| !component_colors)
            .into_iter()
            .flat_map(|doc| doc.design().solid_body_appearances())
            .filter_map(|(i, name)| Some((i, crate::materials::recipe_color(name)?)))
            .collect();
        let color = |b: usize| {
            if let Some(model) = &sheet_model {
                return crate::manufacturing::sheet_models::color(model, b, body_color);
            }
            if let Some(owners) = &owners {
                let owner = owners.get(b)?;
                let n = owners.iter().position(|o| o == owner)?;
                Some((COMPONENT_COLORS[n % COMPONENT_COLORS.len()], 255))
            } else {
                overrides
                    .get(&b)
                    .copied()
                    .or_else(|| body_color.map(|rgb| (rgb, 255)))
            }
        };
        let study_view = self.app.layout.active_workspace() == Some("SimulationEnvironment")
            && self
                .app
                .documents
                .active()
                .is_some_and(|d| d.simulation.paint(&d.doc, &painter, &camera, rect, origin));
        let stock_view = self.app.layout.active_workspace() == Some("CAMEnvironment")
            && self.stock_preview.as_ref().is_some_and(|session| {
                self.app
                    .documents
                    .active()
                    .is_some_and(|doc| session.paint(doc, &painter, &camera, rect, origin))
            });
        let traced =
            !study_view && !stock_view && self.in_canvas_picture(&painter, canvas, &meshes);
        if !study_view && !stock_view && !traced {
            let look = crate::scene::Look {
                style,
                selected: &selected,
                hovered: hovered.as_deref(),
                edge: model_edge,
                dimming,
                color: &color,
            };
            let mut pictures = std::mem::take(&mut self.pictures);
            pictures.show(
                &painter, slot, canvas, &meshes, &camera, rect, &look, smooth,
            );
            self.pictures = pictures;
        }
        if let Some(doc) = self.app.documents.active() {
            doc.paint_graphics(&painter, &camera, rect, origin, model_edge);
        }
        let overlay = Overlay {
            prims,
            origins,
            env,
            line_types,
        };
        overlay.paint(
            &painter,
            &camera,
            rect,
            origin,
            &selected,
            hovered.as_deref(),
            model_edge,
        );
        self.sketch_dimensions(ui, &painter, &camera, rect, origin, env.sketch_line);
        if let Some((plane, curves)) = drag_preview {
            crate::modeling::paint_curves(
                &painter,
                &camera,
                rect,
                origin,
                &plane,
                &curves,
                sketch_preview_color,
            );
        }
        if self.pane_active
            && let Some(request) = self.capture_request.take()
            && let Some(doc) = self.app.documents.active()
        {
            let count = (meshes.faces.iter().map(|face| face.body + 1).max()).unwrap_or(0);
            let capture = crate::mcp_view::Capture {
                meshes: meshes.clone(),
                scene: doc.scene,
                original: camera,
                camera,
                rect,
                selected: Vec::new(),
                overlay: None,
                graphics: doc.graphics_instances(),
                background: env.background,
                edge: model_edge,
                style,
                dimming,
                colors: (0..count).map(&color).collect(),
            };
            self.write_capture(request, &capture);
        }
        if let Some(services) = &self.services
            && let Ok(mut server) = services.mcp.try_borrow_mut()
            && server.settings.enabled
            // The active pane is drawn last. Preserve any external backend.
            && (self.mcp_capture || server.state.graphics.is_none())
            && let Some(doc) = self.app.documents.active()
            && doc.workspace == crate::documents::DEFAULT_WORKSPACE
        {
            let count = meshes
                .faces
                .iter()
                .map(|face| face.body + 1)
                .max()
                .unwrap_or(0);
            server.state.graphics = Some(Box::new(crate::mcp_view::Capture {
                meshes: meshes.clone(),
                scene: doc.scene,
                original: camera,
                camera,
                rect,
                selected,
                overlay: Some(overlay),
                graphics: doc.graphics_instances(),
                background: env.background,
                edge: model_edge,
                style,
                dimming,
                colors: (0..count).map(color).collect(),
            }));
            self.mcp_capture = true;
        }
        pressed
    }

    // ------------------------------------------------------------------ browser

    #[allow(clippy::too_many_lines)]
    fn browser_palette(&mut self, ui: &mut Ui, inner: Rect) {
        let pal = self.pal;
        let top_left = inner.min;
        if self.chrome.browser_collapsed {
            let b = Rect::from_min_size(top_left, vec2(size::PALETTE_TITLE, size::PALETTE_TITLE));
            ui.painter().rect_filled(b, 0.0, pal.surface_200);
            ui.painter().rect_stroke(
                b,
                0.0,
                Stroke::new(1.0, pal.palette_border()),
                egui::StrokeKind::Inside,
            );
            icons::paint(
                ui.painter(),
                icons::centred(b, 16.0),
                Icon::CaretRight,
                pal.icon,
            );
            if ui
                .interact(b, ui.scope_id().with("browser-expand"), Sense::click())
                .clicked()
            {
                self.chrome.browser_collapsed = false;
            }
            return;
        }
        let w = self.chrome.browser_size.x;
        let title = Rect::from_min_size(top_left, vec2(w, size::PALETTE_TITLE));
        ui.painter().rect_filled(title, 0.0, pal.surface_200);
        ui.painter().rect_stroke(
            title,
            0.0,
            Stroke::new(1.0, pal.palette_border()),
            egui::StrokeKind::Inside,
        );
        let collapse = Rect::from_min_size(
            pos2(title.left() + 4.0, title.center().y - 8.0),
            vec2(16.0, 16.0),
        );
        icons::paint(ui.painter(), collapse, Icon::CollapseLeft, pal.icon);
        if ui
            .interact(
                collapse,
                ui.scope_id().with("browser-collapse"),
                Sense::click(),
            )
            .clicked()
        {
            self.chrome.browser_collapsed = true;
        }
        ui.painter().text(
            pos2(collapse.right() + 6.0, title.center().y),
            Align2::LEFT_CENTER,
            "BROWSER",
            FontId::proportional(font::CAPTION),
            pal.text,
        );
        let minimise = Rect::from_min_size(
            pos2(title.right() - 22.0, title.center().y - 8.0),
            vec2(16.0, 16.0),
        );
        icons::paint(ui.painter(), minimise, Icon::Minus, pal.icon);
        if ui
            .interact(minimise, ui.scope_id().with("browser-min"), Sense::click())
            .clicked()
        {
            self.chrome.browser_minimised = !self.chrome.browser_minimised;
        }
        let dots = Rect::from_min_size(
            pos2(minimise.left() - 20.0, title.center().y - 8.0),
            vec2(16.0, 16.0),
        );
        icons::paint(ui.painter(), dots, Icon::Dots, pal.icon);
        let dots_r = ui.interact(dots, ui.scope_id().with("browser-dots"), Sense::click());
        let mut dock_acts = Vec::new();
        egui::Popup::menu(&dots_r).show(|ui| {
            if ui.button(menu_label("HideBrowserCommand")).clicked() {
                dock_acts.push(Act::Run("HideBrowserCommand".to_owned(), String::new()));
            }
        });
        self.apply(dock_acts);
        let mut comments_top = title.bottom();
        if !self.chrome.browser_minimised {
            let body = Rect::from_min_size(
                pos2(title.left(), title.bottom()),
                vec2(w, self.chrome.browser_size.y - size::PALETTE_TITLE),
            );
            comments_top = body.bottom();
            self.browser_rows(ui, body);
            // The bottom edge resizes the palette.
            let grip = Rect::from_min_size(pos2(body.left(), body.bottom() - 3.0), vec2(w, 6.0));
            let g = ui.interact(grip, ui.scope_id().with("browser-grip"), Sense::drag());
            if g.hovered() || g.dragged() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeVertical);
            }
            if g.dragged() {
                let y =
                    (self.chrome.browser_size.y + g.drag_delta().y).max(size::PALETTE_TITLE * 2.0);
                self.chrome.browser_size.y = y.min(inner.height() - size::COMMENTS);
            }
            let side = Rect::from_min_size(
                pos2(body.right() - 3.0, title.top()),
                vec2(6.0, body.bottom() - title.top()),
            );
            let s = ui.interact(side, ui.scope_id().with("browser-side"), Sense::drag());
            if s.hovered() || s.dragged() {
                ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeHorizontal);
            }
            if s.dragged() {
                self.chrome.browser_size.x = (w + s.drag_delta().x).max(size::BROWSER_MIN_WIDTH);
            }
        }
        if self.chrome.comments {
            let bar = Rect::from_min_size(
                pos2(title.left(), comments_top),
                vec2(size::BROWSER_WIDTH, size::COMMENTS),
            );
            ui.painter().rect_filled(bar, 0.0, pal.surface_200);
            ui.painter().rect_stroke(
                bar,
                0.0,
                Stroke::new(1.0, pal.palette_border()),
                egui::StrokeKind::Inside,
            );
            ui.painter().text(
                pos2(bar.left() + 26.0, bar.center().y),
                Align2::LEFT_CENTER,
                "COMMENTS",
                FontId::proportional(font::CAPTION),
                pal.text,
            );
            let plus = Rect::from_min_size(
                pos2(bar.right() - 22.0, bar.center().y - 8.0),
                vec2(16.0, 16.0),
            );
            icons::paint(ui.painter(), plus, Icon::Plus, pal.icon);
            if ui
                .interact(plus, ui.scope_id().with("comment-add"), Sense::click())
                .clicked()
            {
                self.status = format!("{} needs the vendor's cloud service", "Comments");
            }
        }
    }

    #[allow(clippy::too_many_lines)]
    fn browser_rows(&mut self, ui: &mut Ui, body: Rect) {
        let pal = self.pal;
        let Some(doc_id) = self.app.documents.active_id() else {
            return;
        };
        let views = self.named_view_names();
        let flat = self.flat_browser_lines();
        let Some(doc) = self.app.documents.get_mut(doc_id) else {
            return;
        };
        let units = doc.design().unit_context().length.to_string();
        let name = if doc.is_saved() {
            doc.name().to_owned()
        } else {
            "(Unsaved)".to_owned()
        };
        let tree = if doc.workspace == crate::manufacturing::WORKSPACE {
            crate::manufacturing::browser_tree(doc, &name, &units, &views)
        } else {
            Ok(browser::build(doc.design(), &name, &units, &views, flat))
        };
        let tree = match tree {
            Ok(tree) => tree,
            Err(reason) => {
                self.status = reason;
                return;
            }
        };
        let view = self.browsers.entry(doc_id).or_default();
        view.meet(&tree);
        let rows: Vec<(usize, browser::Node, bool)> = view
            .rows(&tree)
            .into_iter()
            .map(|r| (r.depth, r.node.clone(), r.expanded))
            .collect();
        let picked_rows = doc.selection.clone();
        let selected: Vec<String> = doc
            .selection
            .iter()
            .map(|s| s.entity.id().to_owned())
            .collect();
        let browser_entities = crate::shell::BrowserEntities::new(doc.design());
        let sheet_model = crate::manufacturing::sheet_models::shown(doc);
        let isolated = self.isolated.get(&doc_id).cloned().unwrap_or_default();
        let mut base_ctx = design_context(doc.design(), MenuSource::Browser);
        (base_ctx.anything_isolated, _) = self.isolation_state();
        let row_picked = |e: &crate::selection::EntityRef, under: Option<&_>| {
            let mut rows = picked_rows.rows_of(e).peekable();
            rows.peek().is_none() || rows.any(|r| Some(r) == under)
        };
        let mut toggle: Option<String> = None;
        let mut bulb: Option<(NodeKind, bool)> = None;
        let mut pick: Option<(Selection, Option<cw_design::OccurrencePath>)> = None;
        let mut show: Option<NodeKind> = None;
        let mut acts = Vec::new();
        let mods = ui.input(|i| i.modifiers);
        let painter = ui.painter_at(body);
        let scroll_id = ui.scope_id().with("browser-scroll");
        let mut offset: f32 = ui.data(|d| d.get_temp(scroll_id)).unwrap_or(0.0);
        #[allow(clippy::cast_precision_loss)]
        let content = rows.len() as f32 * size::ROW;
        if ui.rect_contains_pointer(body) {
            let dy = ui.input(|i| i.smooth_scroll_delta.y);
            offset = (offset - dy).clamp(0.0, (content - body.height()).max(0.0));
        }
        ui.data_mut(|d| d.insert_temp(scroll_id, offset));
        for (i, (depth, node, expanded)) in rows.iter().enumerate() {
            #[allow(clippy::cast_precision_loss)]
            let y = body.top() + i as f32 * size::ROW - offset;
            let row = Rect::from_min_size(pos2(body.left(), y), vec2(body.width(), size::ROW));
            if row.bottom() < body.top() || row.top() > body.bottom() {
                continue;
            }
            let entity = browser_entities.resolve(&node.kind);
            // A body has a row under every occurrence of its component.
            let under = matches!(node.kind, NodeKind::Body(_))
                .then(|| tree.occurrence_above(&node.key))
                .flatten();
            let is_sel = entity
                .as_ref()
                .is_some_and(|e| selected.iter().any(|s| s == e.id()) && row_picked(e, under))
                && crate::manufacturing::sheet_models::is_shown(sheet_model.as_deref(), &node.kind);
            let r = ui.interact(
                row.intersect(body),
                ui.scope_id().with(("row", &node.key)),
                Sense::click(),
            );
            let fill = match (is_sel, r.hovered()) {
                (true, true) => Some(pal.selected_hover),
                (true, false) => Some(pal.selected),
                (false, true) => Some(pal.browser_hover),
                (false, false) => None,
            };
            if let Some(f) = fill {
                painter.rect_filled(row, 0.0, f);
            }
            if is_sel {
                painter.rect_stroke(
                    row,
                    0.0,
                    Stroke::new(1.0, pal.selected_border),
                    egui::StrokeKind::Inside,
                );
            }
            #[allow(clippy::cast_precision_loss)]
            let mut x = row.left() + 4.0 + *depth as f32 * size::INDENT;
            let cy = row.center().y;
            if !node.children.is_empty() {
                let caret = Rect::from_center_size(
                    pos2(x + size::CARET / 2.0, cy),
                    vec2(size::CARET, size::CARET),
                );
                icons::paint(
                    &painter,
                    caret,
                    if *expanded {
                        Icon::CaretDown
                    } else {
                        Icon::CaretRight
                    },
                    pal.icon,
                );
                if ui
                    .interact(
                        caret.expand(3.0),
                        ui.scope_id().with(("caret", &node.key)),
                        Sense::click(),
                    )
                    .clicked()
                {
                    toggle = Some(node.key.clone());
                }
            }
            x += size::CARET + 4.0;
            if let Some(on) = node.bulb {
                let eye = Rect::from_center_size(pos2(x + 8.0, cy), vec2(16.0, 16.0));
                icons::paint(
                    &painter,
                    eye,
                    if on { Icon::Eye } else { Icon::EyeOff },
                    pal.icon,
                );
                if ui
                    .interact(eye, ui.scope_id().with(("eye", &node.key)), Sense::click())
                    .clicked()
                {
                    bulb = Some((node.kind.clone(), !on));
                }
            }
            x += size::ROW_ICON + 4.0;
            let icon = match &node.kind {
                NodeKind::Document(_) => Icon::Design,
                NodeKind::DocumentSettings => Icon::Gear,
                NodeKind::Units | NodeKind::DesignType => Icon::Feature,
                NodeKind::NamedViews | NodeKind::Folder(..) | NodeKind::BendLines => Icon::Folder,
                NodeKind::NamedView(_) => Icon::NamedView,
                NodeKind::Body(_) | NodeKind::FlatLines(..) | NodeKind::SheetModelBody(..) => {
                    Icon::Body
                }
                NodeKind::Sketch(_) => Icon::Sketch,
                NodeKind::Construction(k) => match k.kind() {
                    cw_design::construction::ConstructionKind::Plane => Icon::Plane,
                    cw_design::construction::ConstructionKind::Axis => Icon::Axis,
                    cw_design::construction::ConstructionKind::Point => Icon::Point,
                },
                NodeKind::Occurrence(_) | NodeKind::CamRoot | NodeKind::Models => Icon::Component,
                NodeKind::ManufacturingModels | NodeKind::NestStudy(_) | NodeKind::Setups => {
                    Icon::Folder
                }
                NodeKind::Nest(..) => Icon::Viewports,
                NodeKind::NestSheet(..) | NodeKind::SheetModel(_) => Icon::Plane,
                NodeKind::CamObject(_) => Icon::Gear,
            };
            icons::paint(
                &painter,
                Rect::from_center_size(pos2(x + 8.0, cy), vec2(16.0, 16.0)),
                icon,
                pal.icon,
            );
            x += size::ROW_ICON + 5.0;
            let is_root = matches!(node.kind, NodeKind::Document(_));
            let f = if is_root || is_sel {
                FontId::new(
                    font::TREE,
                    egui::FontFamily::Name(crate::chrome::BOLD.into()),
                )
            } else {
                FontId::proportional(font::TREE)
            };
            let g = painter.text(pos2(x, cy), Align2::LEFT_CENTER, &node.label, f, pal.text);
            if is_root {
                icons::paint(
                    &painter,
                    Rect::from_center_size(pos2(g.right() + 12.0, cy), vec2(12.0, 12.0)),
                    Icon::Active,
                    pal.icon,
                );
            }
            if r.clicked()
                && let NodeKind::NamedView(v) = &node.kind
            {
                acts.push(Act::Run("NamedViewCommand".to_owned(), v.clone()));
            }
            if r.double_clicked()
                && let NodeKind::Sketch(k) = &node.kind
            {
                acts.push(Act::Run(
                    "SketchActivate".to_owned(),
                    crate::shell::timeline_entity_id(*k),
                ));
            }
            if r.clicked() || r.secondary_clicked() {
                show = Some(node.kind.clone());
            }
            if (r.clicked() || r.secondary_clicked())
                && let Some(e) = entity.clone()
            {
                pick = Some((Selection::new(e, None), under.cloned()));
            }
            let mut node_ctx = browser_context(&base_ctx, &node.kind, entity.as_ref());
            node_ctx.isolated_picked = isolated.contains(&node.kind);
            let nest_menu = crate::manufacturing::browser::menu(node);
            r.context_menu(|ui| {
                for &cmd in nest_menu {
                    if ui.button(crate::labels::menu_label(cmd)).clicked() {
                        acts.push(Act::Run(cmd.to_owned(), String::new()));
                    }
                }
                if !nest_menu.is_empty() {
                    ui.separator();
                }
                for (gi, group) in context_groups(&node_ctx).into_iter().enumerate() {
                    if gi > 0 {
                        ui.separator();
                    }
                    for cmd in group {
                        if ui.button(crate::labels::menu_label(cmd)).clicked() {
                            // Edit Sketch works on the node its menu opened on.
                            let argument = entity
                                .as_ref()
                                .filter(|_| crate::edit_feature::IDS.contains(&cmd))
                                .map_or(String::new(), |e| e.id().to_owned());
                            acts.push(Act::Run(cmd.to_owned(), argument));
                        }
                    }
                }
            });
        }
        if let Some(k) = toggle
            && let Some(v) = self.browsers.get_mut(&doc_id)
        {
            v.toggle(&k);
        }
        let flat = self.in_flat_pattern();
        if let Some((kind, on)) = bulb
            && let Some(d) = self.app.documents.get_mut(doc_id)
        {
            let r = browser::set_bulb(d.design_mut(), &kind, on);
            if flat {
                self.refresh_flat_view();
            }
            self.report_result("Visibility", r);
        }
        if let Some(kind) = show
            && let Some(d) = self.app.documents.get_mut(doc_id)
        {
            crate::manufacturing::sheet_models::show(d, &kind);
        }
        if let Some((s, Some(under))) = &pick {
            if let Some(d) = self.app.documents.get_mut(doc_id) {
                let adding = mods.shift || mods.ctrl || mods.command;
                d.selection.click_row(s.clone(), under.clone(), adding);
            }
        } else if let Some((s, _)) = pick
            && let Some(d) = self.app.documents.get_mut(doc_id)
        {
            viewport::click(
                &mut d.selection,
                Some(s),
                Modifiers {
                    shift: mods.shift,
                    ctrl: mods.ctrl || mods.command,
                },
            );
        }
        self.apply(acts);
    }

    // ------------------------------------------------------------------ view cube

    #[allow(clippy::too_many_lines)]
    fn view_cube(&mut self, ui: &mut Ui, inner: Rect) {
        if !self.chrome.view_cube {
            return;
        }
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let side = view_cube::size(
            self.app.preferences.general.view_cube_size(),
            inner.width().min(inner.height()),
        );
        let area = Rect::from_min_size(pos2(inner.right() - side, inner.top()), vec2(side, side));
        let (right, up, back) = doc.camera.basis();
        let scene = doc.scene;
        let c = area.center();
        let s = side * 0.3;
        #[allow(clippy::cast_possible_truncation)]
        let screen = |p: Vector3| {
            pos2(
                c.x + (p.dot(right) as f32) * s,
                c.y - (p.dot(up) as f32) * s,
            )
        };
        let (r, u, f) = (scene.right(), scene.up, scene.front);
        // (normal, two in-face axes, label) for each face; the front face is toward −F.
        let faces = [
            (u, r, -f, "TOP"),
            (-u, r, f, "BOTTOM"),
            (-f, r, u, "FRONT"),
            (f, -r, u, "BACK"),
            (r, f, u, "RIGHT"),
            (-r, -f, u, "LEFT"),
        ];
        let pointer = ui.input(|i| i.pointer.hover_pos());
        let near = pointer.is_some_and(|p| area.expand(side * 0.5).contains(p));
        let target = if near { 1.0 } else { view_cube::IDLE_OPACITY };
        let dt = ui.input(|i| i.stable_dt).min(0.1);
        let o = &mut self.chrome.view_cube_opacity;
        *o += (target - *o) * (dt * 8.0).min(1.0);
        if (*o - target).abs() > 0.01 {
            ui.ctx().request_repaint();
        }
        let alpha = *o;
        let painter = ui.painter_at(area.expand(2.0));
        let mut hover_dir: Option<Vector3> = None;
        let mut regions: Vec<(Vec<Pos2>, Vector3, f64)> = Vec::new();
        let cuts = [-1.0, -0.6, 0.6, 1.0];
        for (n, a, b, _) in &faces {
            let depth = n.dot(back);
            if depth <= 1e-6 {
                continue;
            }
            for i in 0..3 {
                for j in 0..3 {
                    let corner = |x: f64, y: f64| screen(*n + *a * x + *b * y);
                    let poly = vec![
                        corner(cuts[i], cuts[j]),
                        corner(cuts[i + 1], cuts[j]),
                        corner(cuts[i + 1], cuts[j + 1]),
                        corner(cuts[i], cuts[j + 1]),
                    ];
                    #[allow(clippy::cast_precision_loss)]
                    let dir = *n + *a * (i as f64 - 1.0) + *b * (j as f64 - 1.0);
                    regions.push((poly, dir, depth));
                }
            }
        }
        if let Some(p) = pointer {
            for (poly, dir, _) in &regions {
                if inside(poly, p) {
                    hover_dir = Some(*dir);
                }
            }
        }
        let fade = |col: Color32| col.gamma_multiply(alpha);
        for (poly, dir, _) in &regions {
            let same = hover_dir.is_some_and(|h| (h - *dir).length() < 1e-9);
            let fill = if same {
                view_cube::HOVER
            } else {
                view_cube::FACE
            };
            painter.add(egui::Shape::convex_polygon(
                poly.clone(),
                fade(fill),
                Stroke::NONE,
            ));
        }
        for (n, a, b, text) in &faces {
            if n.dot(back) <= 1e-6 {
                continue;
            }
            let pts: Vec<Pos2> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
                .iter()
                .map(|(x, y)| screen(*n + *a * *x + *b * *y))
                .collect();
            painter.add(egui::Shape::closed_line(
                pts,
                Stroke::new(1.0, fade(view_cube::OUTLINE)),
            ));
            #[allow(clippy::cast_possible_truncation)]
            let size_px = (side * 0.11 * (n.dot(back) as f32).sqrt()).max(6.0);
            painter.text(
                screen(*n),
                Align2::CENTER_CENTER,
                *text,
                FontId::proportional(size_px),
                fade(Color32::from_gray(80)),
            );
        }
        if let Some(h) = hover_dir {
            for (poly, dir, _) in &regions {
                if (h - *dir).length() < 1e-9 {
                    painter.add(egui::Shape::closed_line(
                        poly.clone(),
                        Stroke::new(1.0, view_cube::HOVER_OUTLINE),
                    ));
                }
            }
        }
        let resp = ui.interact(
            area,
            ui.scope_id().with("viewcube"),
            Sense::click_and_drag(),
        );
        let mut acts = Vec::new();
        if near {
            let home = Rect::from_min_size(area.min, vec2(16.0, 16.0));
            icons::paint(&painter, home, Icon::Home, fade(Color32::from_gray(90)));
            if ui
                .interact(home, ui.scope_id().with("cube-home"), Sense::click())
                .clicked()
            {
                acts.push(Act::Run("GoHomeCommand".to_owned(), String::new()));
            }
        }
        if resp.dragged_by(egui::PointerButton::Primary) {
            let d = resp.drag_delta();
            if let Some(doc) = self.app.documents.active_mut() {
                let scene = doc.scene;
                viewport::orbit(
                    &mut doc.camera,
                    &scene,
                    f64::from(d.x),
                    f64::from(d.y),
                    false,
                );
            }
        } else if resp.clicked()
            && let Some(dir) = hover_dir
            && let Some(doc) = self.app.documents.active()
        {
            let to = look_along(&doc.camera, &doc.scene, dir);
            self.transition_to(to);
        }
        resp.context_menu(|ui| {
            if ui.button("Go Home").clicked() {
                acts.push(Act::Run("GoHomeCommand".to_owned(), String::new()));
            }
            ui.separator();
            for (i, text) in CAMERA_TEXT.iter().enumerate() {
                if ui.button(*text).clicked() {
                    acts.push(Act::Run("ViewCameraCommand".to_owned(), i.to_string()));
                }
            }
            ui.separator();
            ui.menu_button("Set current view as Home", |ui| {
                if ui.button("Fixed Distance").clicked() {
                    acts.push(Act::Run("SetHomeCommand".to_owned(), "fixed".to_owned()));
                }
                if ui.button("Fit to View").clicked() {
                    acts.push(Act::Run("SetHomeCommand".to_owned(), "fit".to_owned()));
                }
            });
            if ui.button("Reset Home").clicked() {
                acts.push(Act::Run("ResetHomeCommand".to_owned(), String::new()));
            }
            ui.separator();
            ui.menu_button("Set current view as", |ui| {
                if ui.button("Front").clicked() {
                    acts.push(Act::Run("SetFrontCommand".to_owned(), String::new()));
                }
                if ui.button("Top").clicked() {
                    acts.push(Act::Run("SetTopCommand".to_owned(), String::new()));
                }
            });
            if ui.button("Reset Front").clicked() {
                acts.push(Act::Run("ResetFrontCommand".to_owned(), String::new()));
            }
            ui.separator();
            ui.menu_button("ViewCube Size", |ui| {
                for (i, text) in ["Automatic", "Tiny", "Small", "Normal", "Large"]
                    .iter()
                    .enumerate()
                {
                    let on = usize::try_from(self.app.preferences.general.view_cube_size()).ok()
                        == Some(i);
                    if ui.radio(on, *text).clicked() {
                        acts.push(Act::Run("ViewCubeSizeCommand".to_owned(), i.to_string()));
                    }
                }
            });
        });
        self.apply(acts);
    }

    // ------------------------------------------------------------------ navigation bar

    fn nav_icon(id: &str) -> Icon {
        match id {
            "OrbitCommand" => Icon::Orbit,
            "LookAtCommand" => Icon::LookAt,
            "PanCommand" => Icon::Pan,
            "ZoomCommand" => Icon::Zoom,
            "ZoomFitCommandGroup" => Icon::Fit,
            "ViewDisplayCommand" => Icon::Display,
            "ViewLayoutGridCommand" => Icon::Grid,
            _ => Icon::Viewports,
        }
    }

    fn nav_bar(&mut self, ui: &mut Ui, canvas: Rect, acts: &mut Vec<Act>) {
        let pal = self.pal;
        let Some(bar) = self.app.layout.toolbar("NavToolbar").cloned() else {
            return;
        };
        let items: Vec<&crate::toolbars::ToolbarControl> = bar.controls.iter().collect();
        let width_of = |c: &crate::toolbars::ToolbarControl| match c {
            crate::toolbars::ToolbarControl::DropDown { .. } => 34.0,
            _ => 24.0,
        };
        let total: f32 = items.iter().map(|c| width_of(c)).sum();
        let r = Rect::from_min_size(
            pos2(
                canvas.center().x - total / 2.0,
                canvas.bottom() - size::NAV_BAR_BOTTOM - size::NAV_BAR,
            ),
            vec2(total, size::NAV_BAR),
        );
        ui.painter().rect_filled(r, 0.0, pal.surface_200);
        let mut x = r.left();
        for c in items {
            let w = width_of(c);
            let cell = Rect::from_min_size(pos2(x, r.top()), vec2(w, size::NAV_BAR));
            let id = c.id().to_owned();
            let resp = ui
                .interact(cell, ui.scope_id().with(("nav", &id)), Sense::click())
                .on_hover_text(label(&id));
            let mode_on = match id.as_str() {
                "OrbitCommand" => self.chrome.nav_mode == Some(NavMode::Orbit),
                "PanCommand" => self.chrome.nav_mode == Some(NavMode::Pan),
                "ZoomCommand" => self.chrome.nav_mode == Some(NavMode::Zoom),
                "ZoomFitCommandGroup" => self.chrome.nav_mode == Some(NavMode::ZoomWindow),
                _ => false,
            };
            if resp.hovered() || mode_on {
                ui.painter().rect_filled(cell, 0.0, pal.hover);
            }
            let icon = Rect::from_min_size(
                pos2(cell.left() + 4.0, cell.center().y - 8.0),
                vec2(16.0, 16.0),
            );
            icons::paint(ui.painter(), icon, Self::nav_icon(&id), pal.icon);
            if let crate::toolbars::ToolbarControl::DropDown { controls, .. } = c {
                let arrow = Rect::from_min_size(
                    pos2(cell.right() - 12.0, cell.center().y - 5.0),
                    vec2(10.0, 10.0),
                );
                icons::paint(ui.painter(), arrow, Icon::DropArrow, pal.icon);
                let split = matches!(id.as_str(), "OrbitCommand" | "ZoomFitCommandGroup");
                let on_arrow = resp
                    .interact_pointer_pos()
                    .is_some_and(|p| p.x >= cell.right() - 12.0);
                if split && resp.clicked() && !on_arrow {
                    acts.push(Act::Run(id.clone(), String::new()));
                } else if resp.clicked() {
                    egui::Popup::toggle_id(ui.ctx(), resp.id.with("menu"));
                }
                let controls = controls.clone();
                egui::Popup::menu(&resp)
                    .id(resp.id.with("menu"))
                    .open_memory(None)
                    .show(|ui| {
                        // Check lists put the application's items ahead of the layout's.
                        let built = !runtime_items(self, &id).is_empty();
                        if built {
                            self.runtime_menu(ui, &id, acts);
                        }
                        if controls.count() > 0 {
                            if built {
                                ui.separator();
                            }
                            self.controls_menu(ui, &controls, acts);
                        }
                    });
            } else if resp.clicked() {
                acts.push(Act::Run(id, String::new()));
            }
            x += w;
        }
    }

    // ------------------------------------------------------------------ messages

    fn message_tray(&mut self, ui: &mut Ui, inner: Rect) {
        let pal = self.pal;
        let tray = Rect::from_min_size(
            pos2(
                inner.right() - size::MESSAGE_TRAY,
                inner.bottom() - size::MESSAGE_TRAY,
            ),
            vec2(size::MESSAGE_TRAY, size::MESSAGE_TRAY),
        );
        if self.status.is_empty() {
            return;
        }
        icons::paint(
            ui.painter(),
            icons::centred(tray, 16.0),
            Icon::Alert,
            theme::hex(0xFA_A21B),
        );
        let font = FontId::proportional(font::BODY);
        let g = ui
            .painter()
            .layout(self.status.clone(), font, pal.tooltip_text, 360.0);
        let box_rect = Rect::from_min_size(
            pos2(
                tray.left() - g.size().x - 20.0,
                tray.bottom() - g.size().y - 12.0,
            ),
            g.size() + vec2(16.0, 12.0),
        );
        ui.painter().rect_filled(box_rect, 2.0, pal.tooltip);
        ui.painter()
            .galley(box_rect.min + vec2(8.0, 6.0), g, pal.tooltip_text);
        if ui
            .interact(
                tray.union(box_rect),
                ui.scope_id().with("tray"),
                Sense::click(),
            )
            .clicked()
        {
            self.status.clear();
        }
    }

    // ------------------------------------------------------------------ marking menu

    #[allow(clippy::too_many_lines)]
    fn marking_menu(&mut self, ui: &mut Ui, acts: &mut Vec<Act>) {
        let Some(at) = self.chrome.marking else {
            return;
        };
        let pal = self.pal;
        let ring = if self.marking_sketch {
            SKETCH_RING
        } else {
            MARKING_RING
        };
        let radius = 90.0;
        let mut close = ui.input(|i| i.key_pressed(egui::Key::Escape));
        let mut chosen: Option<String> = None;
        let mut sub = false;
        egui::Area::new(ui.scope_id().with("marking"))
            .fixed_pos(pos2(0.0, 0.0))
            .order(egui::Order::Foreground)
            .show(ui.ctx(), |ui| {
                let font = FontId::proportional(font::BODY);
                for (k, id) in ring.iter().enumerate() {
                    #[allow(clippy::cast_precision_loss)]
                    let a = std::f32::consts::FRAC_PI_4 * k as f32 - std::f32::consts::FRAC_PI_2;
                    let centre = at + vec2(a.cos(), a.sin()) * radius;
                    let text = if id.is_empty() {
                        "Sketch".to_owned()
                    } else if *id == "RepeatCommand" {
                        self.chrome
                            .last_command
                            .as_ref()
                            .map_or_else(|| "Repeat".to_owned(), |c| format!("Repeat {}", label(c)))
                    } else {
                        label(id)
                    };
                    let g = ui.painter().layout_no_wrap(text, font.clone(), pal.text);
                    let w = g.size().x + 40.0;
                    let rect = Rect::from_center_size(centre, vec2(w, 26.0));
                    let r = ui.interact(rect, ui.scope_id().with(("slot", k)), Sense::click());
                    ui.painter().rect_filled(rect, 2.0, pal.surface_200);
                    let border = if r.hovered() {
                        pal.accent
                    } else {
                        theme::over(pal.surface_100, theme::rgba(0, 0, 0, 0.2))
                    };
                    ui.painter().rect_stroke(
                        rect,
                        2.0,
                        Stroke::new(1.0, border),
                        egui::StrokeKind::Inside,
                    );
                    icons::paint_command(
                        ui.painter(),
                        Rect::from_min_size(
                            pos2(rect.left() + 4.0, rect.center().y - 9.0),
                            vec2(18.0, 18.0),
                        ),
                        &label(id),
                        pal.icon,
                    );
                    ui.painter().galley(
                        pos2(rect.left() + 26.0, rect.center().y - g.size().y / 2.0),
                        g,
                        pal.text,
                    );
                    if r.clicked() {
                        if id.is_empty() {
                            sub = true;
                        } else {
                            chosen = Some((*id).to_owned());
                        }
                    }
                }
                // The context list beside the ring.
                let list_at = at + vec2(radius + 90.0, -radius / 2.0);
                let mut ctx = self.menu_context(MenuSource::Canvas);
                ctx.over_geometry = self.marking_over_geometry;
                let groups = context_groups(&ctx);
                let mut y = list_at.y;
                let width = 200.0;
                let rows: usize = groups.iter().map(Vec::len).sum();
                #[allow(clippy::cast_precision_loss)]
                let height = rows as f32 * 24.0 + (groups.len() - 1) as f32 * 9.0 + 8.0;
                let frame = Rect::from_min_size(list_at, vec2(width, height));
                ui.painter().rect_filled(frame, 0.0, pal.surface_100);
                ui.painter().rect_stroke(
                    frame,
                    0.0,
                    Stroke::new(1.0, pal.divider_strong),
                    egui::StrokeKind::Inside,
                );
                y += 4.0;
                for (gi, g) in groups.iter().enumerate() {
                    if gi > 0 {
                        ui.painter().hline(
                            frame.x_range().shrink(4.0),
                            y + 4.0,
                            Stroke::new(1.0, pal.divider_light),
                        );
                        y += 9.0;
                    }
                    for id in g {
                        let text = crate::labels::menu_label(id);
                        let (cmd, arg) = context_command(id);
                        let row = Rect::from_min_size(pos2(frame.left(), y), vec2(width, 24.0));
                        let r = ui.interact(row, ui.scope_id().with(("ctx", *id)), Sense::click());
                        if r.hovered() {
                            ui.painter().rect_filled(row, 0.0, pal.hover);
                        }
                        ui.painter().text(
                            pos2(row.left() + 28.0, row.center().y),
                            Align2::LEFT_CENTER,
                            text,
                            font.clone(),
                            pal.text,
                        );
                        if r.clicked() {
                            acts.push(Act::Run(cmd.to_owned(), arg.to_owned()));
                            close = true;
                        }
                        y += 24.0;
                    }
                }
                let ring_rect =
                    Rect::from_center_size(at, vec2(radius * 2.0 + 200.0, radius * 2.0 + 40.0));
                if ui.input(|i| i.pointer.any_pressed())
                    && let Some(p) = ui.input(|i| i.pointer.interact_pos())
                    && !ring_rect.contains(p)
                    && !frame.contains(p)
                {
                    close = true;
                }
            });
        if sub {
            self.marking_sketch = true;
        }
        if let Some(c) = chosen {
            acts.push(Act::Run(c, String::new()));
            close = true;
        }
        if close {
            self.chrome.marking = None;
            self.marking_sketch = false;
        }
    }
}

fn inside(poly: &[Pos2], p: Pos2) -> bool {
    let mut sign = 0.0_f32;
    for i in 0..poly.len() {
        let a = poly[i];
        let b = poly[(i + 1) % poly.len()];
        let cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        if cross.abs() < f32::EPSILON {
            continue;
        }
        if sign == 0.0 {
            sign = cross.signum();
        } else if cross.signum() != sign {
            return false;
        }
    }
    true
}

/// Visible grid, construction geometry and sketch entities in model space.
pub(crate) struct Overlay {
    pub prims: Vec<Primitive>,
    pub origins: Vec<Option<OriginItem>>,
    pub env: theme::Environment,
    /// The construction curves and centre lines, by selection id.
    pub line_types: std::collections::HashMap<String, crate::sketch_constraints::LineType>,
}

/// The drawn pieces of a segment under a pattern of dash and gap lengths (px), `from` along
/// the pattern.
fn dashed(a: Pos2, b: Pos2, pattern: &[f32], from: f32) -> Vec<[Pos2; 2]> {
    let (length, period) = (a.distance(b), pattern.iter().sum::<f32>());
    if length <= 0.0 || period <= 0.0 || length > 1e5 {
        return vec![[a, b]];
    }
    let mut out = Vec::new();
    let mut at = -(from % period);
    while at < length {
        for (i, step) in pattern.iter().enumerate() {
            let (s, e) = (at.max(0.0), (at + step).min(length));
            if i % 2 == 0 && e > s {
                out.push([a.lerp(b, s / length), a.lerp(b, e / length)]);
            }
            at += step;
        }
    }
    out
}

impl Overlay {
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn paint(
        &self,
        painter: &egui::Painter,
        camera: &Camera,
        rect: ViewRect,
        origin: Pos2,
        selected: &[String],
        hovered: Option<&str>,
        model_edge: Color32,
    ) {
        let Self {
            prims,
            origins,
            env,
            line_types,
        } = self;
        let mut run: Option<(&str, f32)> = None;
        let grid_count = prims.len() - origins.len();
        #[allow(clippy::cast_possible_truncation)]
        let to_screen = |p: Point3| {
            viewport::project(camera, rect, p)
                .map(|q| pos2(origin.x + q[0] as f32, origin.y + q[1] as f32))
        };
        for (i, prim) in prims.iter().enumerate() {
            let id = prim.entity.as_ref().map(|e| e.id().to_owned());
            let is_sel = id.as_ref().is_some_and(|i| selected.contains(i));
            let is_hover = id.is_some() && id.as_deref() == hovered;
            let origin_item = i
                .checked_sub(grid_count)
                .and_then(|j| origins.get(j))
                .copied()
                .flatten();
            let base = match (&prim.source, &prim.shape, origin_item) {
                (Source::Grid, _, _) => env.grid,
                (Source::Sketch(_) | Source::SheetModel, _, _) => env.sketch_line,
                (Source::Profile(..), _, _) => env.sketch_profile,
                (_, _, Some(OriginItem::XAxis)) => highlight::AXIS_X,
                (_, _, Some(OriginItem::YAxis)) => highlight::AXIS_Y,
                (_, _, Some(OriginItem::ZAxis)) => highlight::AXIS_Z,
                (_, Shape::Polygon(_), _) => env.work_plane,
                _ => model_edge,
            };
            let (color, width) = if is_sel {
                (highlight::SELECTED_EDGE, highlight::SELECTED_EDGE_WIDTH)
            } else if is_hover {
                (highlight::HOVER_EDGE, highlight::HOVER_EDGE_WIDTH)
            } else {
                (base, 1.0)
            };
            let halo = if is_sel {
                Some((highlight::selected_halo(), highlight::SELECTED_HALO_WIDTH))
            } else if is_hover {
                Some((highlight::hover_halo(), highlight::HOVER_HALO_WIDTH))
            } else {
                None
            };
            match &prim.shape {
                Shape::Point(p) => {
                    if let Some(q) = to_screen(*p) {
                        if let Some((h, w)) = halo {
                            painter.circle_filled(q, 3.5 + w, h);
                        }
                        painter.circle_filled(q, 3.5, color);
                    }
                }
                Shape::Line(a, b) => {
                    if let (Some(a), Some(b)) = (to_screen(*a), to_screen(*b)) {
                        if let Some((h, w)) = halo {
                            painter.line_segment([a, b], Stroke::new(width + 2.0 * w, h));
                        }
                        let stroke = Stroke::new(width, color);
                        let dashes = prim
                            .entity
                            .as_ref()
                            .and_then(|e| Some((e.id(), line_types.get(e.id())?.dashes())));
                        if let Some((id, pattern)) = dashes {
                            // The pattern runs on through the pieces of a curve.
                            let from = run.filter(|(r, _)| *r == id).map_or(0.0, |(_, d)| d);
                            for [p, q] in dashed(a, b, pattern, from) {
                                painter.line_segment([p, q], stroke);
                            }
                            run = Some((id, from + a.distance(b)));
                        } else {
                            painter.line_segment([a, b], stroke);
                        }
                    }
                }
                Shape::Polygon(pts) => {
                    let s: Option<Vec<Pos2>> = pts.iter().map(|p| to_screen(*p)).collect();
                    if let Some(s) = s {
                        let fill = if is_sel {
                            highlight::selected_fill()
                        } else if is_hover {
                            highlight::hover_fill()
                        } else if matches!(prim.source, Source::Profile(..)) {
                            env.sketch_profile
                        } else {
                            env.work_plane
                        };
                        if let Some((h, w)) = halo {
                            painter.add(egui::Shape::closed_line(
                                s.clone(),
                                Stroke::new(width + 2.0 * w, h),
                            ));
                        }
                        painter.add(egui::Shape::convex_polygon(
                            s,
                            fill,
                            Stroke::new(
                                width,
                                if is_sel || is_hover {
                                    color
                                } else {
                                    base.to_opaque()
                                },
                            ),
                        ));
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_dash_pattern_runs_on_through_the_pieces_of_a_curve() {
        let pieces = |a: f32, b: f32, from: f32| {
            dashed(pos2(a, 0.0), pos2(b, 0.0), &[6.0, 4.0], from)
                .into_iter()
                .map(|[p, q]| (p.x.round() as i32, q.x.round() as i32))
                .collect::<Vec<_>>()
        };
        assert_eq!(pieces(0.0, 23.0, 0.0), [(0, 6), (10, 16), (20, 23)]);
        assert_eq!(pieces(0.0, 5.0, 3.0), [(0, 3)]);
        assert!(pieces(0.0, 2.0, 7.0).is_empty());
    }

    #[test]
    fn cube_parts_look_along_their_direction() {
        let scene = SceneOrientation::z_up();
        let cam = Camera::new_design(&scene, 1.5);
        let front = look_along(&cam, &scene, cube_direction(&scene, [0.0, 0.0, 1.0]));
        assert_eq!(front.view_orientation(&scene), ViewOrientation::Front);
        let top = look_along(&cam, &scene, cube_direction(&scene, [0.0, 1.0, 0.0]));
        assert_eq!(top.view_orientation(&scene), ViewOrientation::Top);
        let iso = look_along(&cam, &scene, cube_direction(&scene, [1.0, 1.0, 1.0]));
        assert_eq!(iso.view_orientation(&scene), ViewOrientation::IsoTopRight);
        assert!((iso.distance() - cam.distance()).abs() < 1e-9);
    }

    #[test]
    fn transitions_end_at_the_target() {
        let scene = SceneOrientation::z_up();
        let a = Camera::new_design(&scene, 1.0);
        let mut b = a;
        b.set_view_orientation(ViewOrientation::Front, &scene);
        let end = blend(&a, &b, 1.0);
        assert!((end.eye - b.eye).length() < 1e-9);
        let mid = blend(&a, &b, 0.5);
        assert!((mid.distance() - a.distance()).abs() < 1e-6);
    }

    #[test]
    fn grid_grows_when_zoomed_out() {
        assert!((grid_major(10.0) - 25.0).abs() < 1e-12);
        assert!((grid_major(1000.0) - 125.0).abs() < 1e-12);
        assert!((grid_major(1001.0) - 625.0).abs() < 1e-12);
    }

    #[test]
    fn points_inside_polygons() {
        let sq = [
            pos2(0.0, 0.0),
            pos2(10.0, 0.0),
            pos2(10.0, 10.0),
            pos2(0.0, 10.0),
        ];
        assert!(inside(&sq, pos2(5.0, 5.0)));
        assert!(!inside(&sq, pos2(15.0, 5.0)));
    }

    #[test]
    fn browser_menus_by_node() {
        let base = MenuContext::new(MenuSource::Browser);
        let units = browser_context(&base, &NodeKind::Units, None);
        assert_eq!(
            context_groups(&units),
            vec![vec!["FusionChangeActiveUnitsCommand"]]
        );
        let views = browser_context(&base, &NodeKind::NamedViews, None);
        assert_eq!(context_groups(&views), vec![vec!["AddNamedViewCommand"]]);
    }
}
