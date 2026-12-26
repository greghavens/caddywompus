//! The design's animation data (`Design.animationManager`) and the storyboard collection.
//!
//! The document-wide settings — recording mode, watermark flag, view-recording flag and
//! appearance scope — live on one root object, not on individual storyboards. The recording
//! mode is stored in the model's own enumeration, which is a permutation of the API values:
//! API 0 ↔ model 1, API 1 ↔ model 0, API 2 ↔ model 2.
//!
//! Members that need the Animation workspace user interface (playback, full screen, explode
//! and video utilities) go through a [`PlaybackHost`]; a headless process has none and gets
//! the same failures as the original's server mode.

use std::collections::BTreeMap;

use cw_math::{Matrix4, Vector3};

use super::action::{
    self, Action, ActionId, ActionPayload, ActorKey, CameraPose, set_view_transition,
    set_visibility_transition,
};
use super::storyboard::{Storyboard, play_interval};
use crate::enums::{AnimationActionType, RecordingMode};
use crate::error::{ApiError, ApiResult, require_non_negative};
use crate::host::{AssemblyView, OccurrencePath, random_uuid};

/// The localized prefix of generated storyboard names (English).
pub const STORYBOARD_NAME_PREFIX: &str = "Storyboard";

/// The Animation workspace user interface, as the model needs it.
pub trait PlaybackHost {
    /// Whether playback is running.
    fn is_playing(&self) -> bool;
    /// Starts asynchronous playback of a storyboard over `[begin, end]`; true when accepted.
    fn play_range(&mut self, storyboard_id: &str, begin: f64, end: f64) -> bool;
    /// Whether the workspace is in full-screen mode.
    fn is_full_screen(&self) -> bool;
    /// Toggles full-screen mode once.
    fn toggle_full_screen(&mut self);
    /// Refreshes the view-recording indicator.
    fn refresh_recording_state(&mut self);
    /// Whether the Animation workspace is the active workspace.
    fn is_animation_workspace_active(&self) -> bool;
    /// Activates the Animation workspace.
    fn activate_animation_workspace(&mut self);
}

/// An appearance reference: the materials layer owns appearances; the animation model only
/// stores which one an override uses.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AppearanceRef {
    /// The appearance id in the design's appearance library.
    pub id: String,
    /// Whether the appearance has a visual material (an appearance without one cannot be
    /// used as an override).
    pub has_visual_material: bool,
}

/// Scope of a component appearance override.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AppearanceScope {
    /// Only the storyboard the override was made in (model value 1).
    ThisStoryboard,
    /// Every storyboard (model value 2).
    AllStoryboards,
}

impl AppearanceScope {
    /// The model value.
    #[must_use]
    pub const fn model_value(self) -> i32 {
        match self {
            Self::ThisStoryboard => 1,
            Self::AllStoryboards => 2,
        }
    }
}

/// An appearance override of one component.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AppearanceOverride {
    /// The override appearance.
    pub appearance: AppearanceRef,
    /// Whether the override is toggled on.
    pub enabled: bool,
}

/// Maps an API recording mode to the model enumeration. Any API value other than 1 or 2,
/// including out-of-range integers, is stored as model 1 (start from time 0).
#[must_use]
pub const fn recording_mode_to_model(api: i32) -> i32 {
    match api {
        1 => 0,
        2 => 2,
        _ => 1,
    }
}

/// Maps a model recording mode to the API value: model 0 → 1, model 2 → 2, anything else → 0.
#[must_use]
pub const fn recording_mode_from_model(model: i32) -> RecordingMode {
    match model {
        0 => RecordingMode::OverlappedByHalfSeconds,
        2 => RecordingMode::Sequential,
        _ => RecordingMode::StartFromTime0,
    }
}

/// The design's animation data.
pub struct AnimationManager {
    storyboards: Vec<Storyboard>,
    active_id: String,
    /// The active storyboard after it was deleted from the collection: the design keeps it
    /// alive (and active) until another storyboard is activated.
    retired: Option<Storyboard>,
    name_counter: u64,
    next_action: u64,
    recording_mode_model: i32,
    watermark: bool,
    view_recording: bool,
    appearance_scope: i32,
    overrides_all: BTreeMap<OccurrencePath, AppearanceOverride>,
    overrides_one: BTreeMap<(String, OccurrencePath), AppearanceOverride>,
    playback: Option<Box<dyn PlaybackHost>>,
}

impl std::fmt::Debug for AnimationManager {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AnimationManager")
            .field("storyboards", &self.storyboards)
            .field("active", &self.active_id)
            .field("recording_mode_model", &self.recording_mode_model)
            .field("has_ui", &self.playback.is_some())
            .finish_non_exhaustive()
    }
}

impl Default for AnimationManager {
    fn default() -> Self {
        Self::new()
    }
}

impl AnimationManager {
    /// Fresh animation data with exactly one storyboard, "Storyboard1", which is active (what
    /// a design gets when it first has animation data), no user interface attached. The root's
    /// defaults: recording mode overlapped by half a second (model 0), watermark shown,
    /// view recording on.
    #[must_use]
    pub fn new() -> Self {
        let mut m = Self {
            storyboards: Vec::new(),
            active_id: String::new(),
            retired: None,
            name_counter: 0,
            next_action: 0,
            recording_mode_model: 0,
            watermark: true,
            view_recording: true,
            appearance_scope: 1,
            overrides_all: BTreeMap::new(),
            overrides_one: BTreeMap::new(),
            playback: None,
        };
        let name = m.next_storyboard_name();
        let first = Storyboard::new(random_uuid(), name);
        first.id.clone_into(&mut m.active_id);
        m.storyboards.push(first);
        m
    }

    /// Attaches (or detaches, with `None`) the Animation workspace user interface.
    pub fn set_playback_host(&mut self, host: Option<Box<dyn PlaybackHost>>) {
        self.playback = host;
    }

    fn ui(&mut self) -> ApiResult<&mut Box<dyn PlaybackHost>> {
        self.playback
            .as_mut()
            .ok_or_else(|| ApiError::bad_call("the animation user interface is not available"))
    }

    pub(crate) fn has_ui(&self) -> bool {
        self.playback.is_some()
    }

    pub(crate) fn animation_workspace_active(&self) -> bool {
        self.playback
            .as_ref()
            .is_some_and(|p| p.is_animation_workspace_active())
    }

    pub(crate) fn alloc_action(&mut self) -> ActionId {
        self.next_action += 1;
        ActionId(self.next_action)
    }

    /// The storyboard-name counter. It is saved with the design, so a number is never reused,
    /// not even after reopening the file.
    #[must_use]
    pub const fn storyboard_name_counter(&self) -> u64 {
        self.name_counter
    }

    /// Restores the saved storyboard-name counter when a design is opened.
    pub fn restore_storyboard_name_counter(&mut self, counter: u64) {
        self.name_counter = counter;
    }

    /// Increments the collection counter and returns the prefix followed directly by it.
    /// Existing names are not checked.
    fn next_storyboard_name(&mut self) -> String {
        self.name_counter += 1;
        format!("{STORYBOARD_NAME_PREFIX}{}", self.name_counter)
    }

    // ---- root settings ------------------------------------------------------------------

    /// `recordingMode` (get).
    #[must_use]
    pub const fn recording_mode(&self) -> RecordingMode {
        recording_mode_from_model(self.recording_mode_model)
    }

    /// `recordingMode` (set) with a raw API integer; never fails.
    pub fn set_recording_mode(&mut self, api_value: i32) -> bool {
        self.recording_mode_model = recording_mode_to_model(api_value);
        true
    }

    /// `isWatermarkShown` (get).
    #[must_use]
    pub const fn is_watermark_shown(&self) -> bool {
        self.watermark
    }

    /// `isWatermarkShown` (set).
    pub fn set_watermark_shown(&mut self, value: bool) -> bool {
        self.watermark = value;
        true
    }

    /// `Storyboard.isViewRecordingOn` (get): document-wide, the same for every storyboard.
    #[must_use]
    pub const fn is_view_recording_on(&self) -> bool {
        self.view_recording
    }

    /// `Storyboard.isViewRecordingOn` (set): stores the flag and refreshes the recording
    /// indicator when a user interface exists (silently skipped otherwise).
    pub fn set_view_recording_on(&mut self, value: bool) -> bool {
        self.view_recording = value;
        if let Some(ui) = self.playback.as_mut() {
            ui.refresh_recording_state();
        }
        true
    }

    /// The model value of the appearance scope last set by `setAppearance`.
    #[must_use]
    pub const fn appearance_scope(&self) -> i32 {
        self.appearance_scope
    }

    /// `isAnimationWorkspaceActive`.
    ///
    /// # Errors
    /// Code 3 without a user interface.
    pub fn is_animation_workspace_active(&mut self) -> ApiResult<bool> {
        Ok(self.ui()?.is_animation_workspace_active())
    }

    /// `activateAnimationWorkspace()`: idempotent.
    ///
    /// # Errors
    /// Code 3 without a user interface.
    pub fn activate_animation_workspace(&mut self) -> ApiResult<bool> {
        let ui = self.ui()?;
        if !ui.is_animation_workspace_active() {
            ui.activate_animation_workspace();
        }
        Ok(true)
    }

    // ---- collection ---------------------------------------------------------------------

    /// `Storyboards.count`.
    #[must_use]
    pub fn count(&self) -> usize {
        self.storyboards.len()
    }

    /// Storyboards in collection order.
    #[must_use]
    pub fn storyboards(&self) -> &[Storyboard] {
        &self.storyboards
    }

    /// `Storyboards.item(index)`.
    ///
    /// # Errors
    /// Code 3 for `index >= count`.
    pub fn item(&self, index: usize) -> ApiResult<&Storyboard> {
        self.storyboards
            .get(index)
            .ok_or_else(|| ApiError::bad_call("storyboard index out of range"))
    }

    /// `Storyboards.itemByName(name)`: the first storyboard whose name matches exactly
    /// (case-sensitive), `Ok(None)` when none does.
    ///
    /// # Errors
    /// Code 3 for an empty name.
    pub fn item_by_name(&self, name: &str) -> ApiResult<Option<&Storyboard>> {
        if name.is_empty() {
            return Err(ApiError::bad_call("the storyboard name must not be empty"));
        }
        Ok(self.storyboards.iter().find(|s| s.name == name))
    }

    fn index_of(&self, id: &str) -> ApiResult<usize> {
        self.storyboards
            .iter()
            .position(|s| s.id == id)
            .ok_or_else(|| ApiError::deleted("the storyboard no longer exists"))
    }

    /// The storyboard with an id.
    ///
    /// # Errors
    /// Code 4 when it no longer exists.
    pub fn storyboard(&self, id: &str) -> ApiResult<&Storyboard> {
        if let Some(r) = self.retired.as_ref().filter(|r| r.id == id) {
            return Ok(r);
        }
        let i = self.index_of(id)?;
        Ok(&self.storyboards[i])
    }

    pub(crate) fn storyboard_mut(&mut self, id: &str) -> ApiResult<&mut Storyboard> {
        if self.retired.as_ref().is_some_and(|r| r.id == id) {
            return Ok(self.retired.as_mut().expect("checked"));
        }
        let i = self.index_of(id)?;
        Ok(&mut self.storyboards[i])
    }

    /// Makes a storyboard of the collection the active one; a retired active storyboard is
    /// released.
    fn set_active(&mut self, i: usize) {
        self.storyboards[i].id.clone_into(&mut self.active_id);
        self.retired = None;
    }

    /// `activeStoryboard`. After the active storyboard is deleted this is still that
    /// storyboard, although it is no longer in the collection.
    #[must_use]
    pub fn active_storyboard(&self) -> &Storyboard {
        self.storyboard(&self.active_id)
            .expect("the active storyboard is kept alive")
    }

    /// `Storyboards.add(isCleanStoryboard)`: appends a new, inactive storyboard named from
    /// the counter. A storyboard that is not clean starts where the active storyboard ends,
    /// through scratch-zone actions: for every component actor of the active storyboard
    /// except the root, an instant visibility action over `[−1, 0]` with the value of its
    /// last visibility action (when it has any), and a transform action over `[−1, −0.5]`
    /// carrying its animated transform at the active storyboard's end (when it has any move
    /// or rotation) — a rotation when it has a rotation action, otherwise a move by the
    /// transform's translation, kept even when it is the identity. Its appearance overrides for
    /// that storyboard only are copied, each keeping its on/off state. When the design has an
    /// active camera, one camera action over `[−1, 0]` holds the active storyboard's camera at
    /// its end. Returns the new storyboard's id.
    pub fn add(&mut self, view: &dyn AssemblyView, is_clean: bool) -> String {
        let name = self.next_storyboard_name();
        let mut sb = Storyboard::new(random_uuid(), name);
        if !is_clean {
            let src = self.active_storyboard().clone();
            let end = src.end();
            for actor in src.actors() {
                let ActorKey::Component(path) = &actor else {
                    continue;
                };
                if path.is_root() {
                    continue;
                }
                let own = src.actor_actions(&actor, AnimationActionType::None);
                if let Some(ActionPayload::Visibility { visible }) = own
                    .iter()
                    .rev()
                    .find(|a| matches!(a.payload, ActionPayload::Visibility { .. }))
                    .map(|a| a.payload.clone())
                {
                    let id = self.alloc_action();
                    sb.add_action(Action {
                        id,
                        actor: actor.clone(),
                        payload: ActionPayload::Visibility { visible },
                        start: -1.0,
                        end: 0.0,
                        instant: true,
                        enabled: true,
                    });
                }
                if own.iter().any(|a| a.is_transform()) {
                    let m = src.animation_transform(path, end);
                    let payload = if own
                        .iter()
                        .any(|a| matches!(a.payload, ActionPayload::Rotation { .. }))
                    {
                        ActionPayload::Rotation { matrix: m }
                    } else {
                        ActionPayload::Move {
                            translation: m.translation(),
                        }
                    };
                    let id = self.alloc_action();
                    sb.add_action(Action {
                        id,
                        actor: actor.clone(),
                        payload,
                        start: -1.0,
                        end: -0.5,
                        instant: false,
                        enabled: true,
                    });
                }
            }
            let copied: Vec<(OccurrencePath, AppearanceOverride)> = self
                .overrides_one
                .iter()
                .filter(|((sid, path), _)| *sid == src.id && !path.is_root())
                .map(|((_, path), o)| (path.clone(), o.clone()))
                .collect();
            for (path, o) in copied {
                self.overrides_one.insert((sb.id.clone(), path), o);
            }
            if let Some(camera) = view.active_camera() {
                let camera = src.camera_at_end().unwrap_or(camera);
                let id = self.alloc_action();
                sb.add_action(Action {
                    id,
                    actor: ActorKey::Camera,
                    payload: ActionPayload::View { camera },
                    start: -1.0,
                    end: 0.0,
                    instant: false,
                    enabled: true,
                });
            }
        }
        let id = sb.id.clone();
        self.storyboards.push(sb);
        id
    }

    /// `Storyboard.activate()`.
    ///
    /// # Errors
    /// Code 4 when the storyboard no longer exists.
    pub fn activate(&mut self, id: &str) -> ApiResult<bool> {
        if self.retired.as_ref().is_some_and(|r| r.id == id) {
            return Ok(true);
        }
        let i = self.index_of(id)?;
        self.set_active(i);
        Ok(true)
    }

    /// `Storyboard.copy(name, target, before)`: clones the storyboard with a new random id,
    /// the source's name unless `name` is non-empty, inserted at the end when there is no
    /// target, else at the target's position (+1 when `before` is false). The copy is not
    /// activated. Returns the copy's id.
    ///
    /// # Errors
    /// Code 4 when the source or the target no longer exists.
    pub fn copy(
        &mut self,
        id: &str,
        name: &str,
        target: Option<&str>,
        before: bool,
    ) -> ApiResult<String> {
        let src = self.storyboard(id)?.clone();
        let index = match target {
            None => self.storyboards.len(),
            Some(t) => self.index_of(t)? + usize::from(!before),
        };
        let mut copy = src;
        copy.id = random_uuid();
        if !name.is_empty() {
            name.clone_into(&mut copy.name);
        }
        for a in &mut copy.actions {
            self.next_action += 1;
            a.id = ActionId(self.next_action);
        }
        let new_id = copy.id.clone();
        self.storyboards.insert(index, copy);
        Ok(new_id)
    }

    /// `Storyboard.deleteMe()`: refused (code 3) when fewer than two storyboards exist.
    /// Deleting the active storyboard chooses no new active one: the design keeps the
    /// deleted storyboard as its active storyboard (outside the collection) until another
    /// storyboard is activated.
    ///
    /// # Errors
    /// Code 3 for the last storyboard, code 4 for a deleted one.
    pub fn delete(&mut self, id: &str) -> ApiResult<bool> {
        let i = self.index_of(id)?;
        if self.storyboards.len() < 2 {
            return Err(ApiError::bad_call("the last storyboard cannot be deleted"));
        }
        let removed = self.storyboards.remove(i);
        if removed.id == self.active_id {
            self.retired = Some(removed);
        }
        Ok(true)
    }

    /// `Storyboard.moveTo(target, before)`: the storyboard is removed, the target's index
    /// looked up after the removal, and it is inserted there (`before`) or after it.
    ///
    /// # Errors
    /// Code 3 for a missing target or the storyboard itself.
    pub fn move_to(&mut self, id: &str, target: Option<&str>, before: bool) -> ApiResult<bool> {
        let Some(target) = target else {
            return Err(ApiError::bad_call("the target storyboard is missing"));
        };
        if target == id {
            return Err(ApiError::bad_call(
                "a storyboard cannot move relative to itself",
            ));
        }
        let i = self.index_of(id)?;
        self.index_of(target)?;
        let sb = self.storyboards.remove(i);
        let t = self.index_of(target)?;
        self.storyboards.insert(t + usize::from(!before), sb);
        Ok(true)
    }

    /// `Storyboard.name` (set): refused for an empty name; duplicates are allowed.
    ///
    /// # Errors
    /// Code 3 for an empty name, code 4 for a deleted storyboard.
    pub fn rename(&mut self, id: &str, name: &str) -> ApiResult<bool> {
        if name.is_empty() {
            return Err(ApiError::bad_call("the storyboard name must not be empty"));
        }
        name.clone_into(&mut self.storyboard_mut(id)?.name);
        Ok(true)
    }

    /// `Storyboard.isActive`.
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard.
    pub fn is_active(&self, id: &str) -> ApiResult<bool> {
        Ok(self.storyboard(id)?.id == self.active_id)
    }

    // ---- playback -----------------------------------------------------------------------

    /// `Storyboard.playheadPosition` (set): a time of 0 or more (−0 included) is stored
    /// exactly, with no upper clamp, so it may lie past the storyboard end; a negative or NaN
    /// time is ignored entirely and the call still succeeds. Setting a valid time on a
    /// storyboard that is not active makes it the active one first.
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard.
    pub fn set_playhead(&mut self, id: &str, t: f64) -> ApiResult<bool> {
        self.storyboard(id)?;
        if t >= 0.0 {
            if let Ok(i) = self.index_of(id) {
                self.set_active(i);
            }
            self.storyboard_mut(id)?.playhead = t;
        }
        Ok(true)
    }

    /// `Storyboard.play(fromCurrentPosition, begin, end)`: `Ok(false)` without playing when
    /// the interval is empty; otherwise the user interface plays the range.
    ///
    /// # Errors
    /// Code 3 without a user interface (only when the interval is valid).
    pub fn play(&mut self, id: &str, from_current: bool, begin: f64, end: f64) -> ApiResult<bool> {
        let sb = self.storyboard(id)?;
        let Some((start, stop)) = play_interval(from_current, sb.playhead, begin, end, sb.end())
        else {
            return Ok(false);
        };
        let sid = sb.id.clone();
        Ok(self.ui()?.play_range(&sid, start, stop))
    }

    /// `Storyboard.isInPlayMode`: playing, and this is the active storyboard.
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard.
    pub fn is_in_play_mode(&self, id: &str) -> ApiResult<bool> {
        let active = self.storyboard(id)?.id == self.active_id;
        Ok(active && self.playback.as_ref().is_some_and(|p| p.is_playing()))
    }

    /// `Storyboard.isInFullScreenMode` (get).
    ///
    /// # Errors
    /// Code 3 without a user interface.
    pub fn is_in_full_screen_mode(&mut self) -> ApiResult<bool> {
        Ok(self.ui()?.is_full_screen())
    }

    /// `Storyboard.isInFullScreenMode` (set): toggles once when the mode differs.
    ///
    /// # Errors
    /// Code 3 without a user interface.
    pub fn set_full_screen_mode(&mut self, value: bool) -> ApiResult<bool> {
        let ui = self.ui()?;
        if ui.is_full_screen() != value {
            ui.toggle_full_screen();
        }
        Ok(true)
    }

    /// `Storyboard.reverse()`.
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard.
    pub fn reverse(&mut self, id: &str, view: &dyn AssemblyView) -> ApiResult<bool> {
        let mut next = self.next_action;
        let mut alloc = || {
            next += 1;
            ActionId(next)
        };
        self.storyboard_mut(id)?.reverse(view, &mut alloc);
        self.next_action = next;
        Ok(true)
    }

    // ---- actions ------------------------------------------------------------------------

    #[allow(clippy::too_many_arguments)]
    fn create_transform_action(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        component: Option<&OccurrencePath>,
        payload: ActionPayload,
        start: f64,
        end: f64,
        trail: bool,
    ) -> ApiResult<ActionId> {
        let Some(component) = component else {
            return Err(ApiError::bad_call("the component is missing"));
        };
        require_non_negative(start, "the start time")?;
        if !(end >= start) {
            return Err(ApiError::bad_call(
                "the end time must not be before the start time",
            ));
        }
        if !view.resolves(component) {
            return Err(ApiError::bad_call(
                "the component is not part of the assembly",
            ));
        }
        let aid = self.alloc_action();
        let actor = ActorKey::Component(component.clone());
        let sb = self.storyboard_mut(id)?;
        sb.add_action(Action {
            id: aid,
            actor: actor.clone(),
            payload,
            start,
            end,
            instant: false,
            enabled: true,
        });
        if sb.trail_visible(&actor) != trail {
            sb.trails.insert(actor, trail);
        }
        Ok(aid)
    }

    /// Records a camera move (a view action) on the camera actor over `[start, end]`, as
    /// the Animation workspace does when the view changes with view recording on.
    ///
    /// # Errors
    /// Code 3 for a negative start or `end < start`; code 2 for a deleted storyboard.
    pub fn record_view(
        &mut self,
        id: &str,
        camera: CameraPose,
        start: f64,
        end: f64,
    ) -> ApiResult<ActionId> {
        require_non_negative(start, "the start time")?;
        if !(end >= start) {
            return Err(ApiError::bad_call("the end time is before the start time"));
        }
        self.storyboard(id)?;
        let aid = self.alloc_action();
        self.storyboard_mut(id)?.add_action(Action {
            id: aid,
            actor: ActorKey::Camera,
            payload: ActionPayload::View { camera },
            start,
            end,
            instant: false,
            enabled: true,
        });
        Ok(aid)
    }

    /// `Storyboard.moveComponent(component, translation, start, end, trail)`: `end == start`
    /// is accepted; the trail flag applies to the whole actor.
    ///
    /// # Errors
    /// Code 3 for a missing component, a negative start, `end < start` or an unresolvable
    /// component.
    #[allow(clippy::too_many_arguments)]
    pub fn move_component(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        component: Option<&OccurrencePath>,
        translation: Vector3,
        start: f64,
        end: f64,
        trail: bool,
    ) -> ApiResult<ActionId> {
        self.create_transform_action(
            id,
            view,
            component,
            ActionPayload::Move { translation },
            start,
            end,
            trail,
        )
    }

    /// `Storyboard.rotateComponent(component, rotation, start, end, trail)`: the matrix is
    /// stored exactly as supplied (no orthonormality check at creation).
    ///
    /// # Errors
    /// As [`Self::move_component`].
    #[allow(clippy::too_many_arguments)]
    pub fn rotate_component(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        component: Option<&OccurrencePath>,
        rotation: Matrix4,
        start: f64,
        end: f64,
        trail: bool,
    ) -> ApiResult<ActionId> {
        self.create_transform_action(
            id,
            view,
            component,
            ActionPayload::Rotation { matrix: rotation },
            start,
            end,
            trail,
        )
    }

    fn toggle_visibility_at(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
        time: f64,
    ) -> ApiResult<ActionId> {
        let visible = self.storyboard(id)?.visibility_at(view, path, time);
        let aid = self.alloc_action();
        self.storyboard_mut(id)?.add_action(Action {
            id: aid,
            actor: ActorKey::Component(path.clone()),
            payload: ActionPayload::Visibility { visible: !visible },
            start: time,
            end: time,
            instant: true,
            enabled: true,
        });
        Ok(aid)
    }

    /// `Storyboard.showHide(entities, time)`: for each component in order, an instant
    /// visibility action at `time` with the opposite of its visibility there. Actions made
    /// before a failing entry stay. `None` entries stand for null or non-component objects.
    ///
    /// # Errors
    /// Code 3 for an empty list, a negative time (including the documented default −1), a
    /// non-component entry or an unresolvable component.
    pub fn show_hide(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        entities: &[Option<OccurrencePath>],
        time: f64,
    ) -> ApiResult<Vec<ActionId>> {
        if entities.is_empty() {
            return Err(ApiError::bad_call("no components were given"));
        }
        require_non_negative(time, "the time")?;
        self.storyboard(id)?;
        let mut out = Vec::new();
        for e in entities {
            let Some(path) = e else {
                return Err(ApiError::bad_call("an entry is not an animation component"));
            };
            if !view.resolves(path) {
                return Err(ApiError::bad_call(
                    "the component is not part of the assembly",
                ));
            }
            out.push(self.toggle_visibility_at(id, view, path, time)?);
        }
        Ok(out)
    }

    /// `AnimationActor.showHide(time)`: always adds an instant visibility action with the
    /// opposite state at `time`.
    ///
    /// # Errors
    /// Code 3 for a negative time.
    pub fn actor_show_hide(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
        time: f64,
    ) -> ApiResult<ActionId> {
        require_non_negative(time, "the time")?;
        self.toggle_visibility_at(id, view, path, time)
    }

    /// `AnimationActor.getActions(type)`.
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard.
    pub fn actor_actions(
        &self,
        id: &str,
        actor: &ActorKey,
        kind: AnimationActionType,
    ) -> ApiResult<Vec<ActionId>> {
        Ok(self
            .storyboard(id)?
            .actor_actions(actor, kind)
            .iter()
            .map(|a| a.id)
            .collect())
    }

    /// `AnimationActor.deleteMe()`: deletes every action of the actor.
    ///
    /// # Errors
    /// Code 3 when the actor has no actions.
    pub fn delete_actor(&mut self, id: &str, actor: &ActorKey) -> ApiResult<bool> {
        let sb = self.storyboard_mut(id)?;
        let ids: Vec<ActionId> = sb
            .actor_actions(actor, AnimationActionType::None)
            .iter()
            .map(|a| a.id)
            .collect();
        if ids.is_empty() {
            return Err(ApiError::bad_call("the actor has no actions"));
        }
        sb.remove_actions(&ids);
        sb.prune_actors();
        Ok(true)
    }

    /// `AnimationActor.areTrailLinesVisible` (set).
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard.
    pub fn set_trail_visible(
        &mut self,
        id: &str,
        actor: &ActorKey,
        value: bool,
    ) -> ApiResult<bool> {
        self.storyboard_mut(id)?.trails.insert(actor.clone(), value);
        Ok(true)
    }

    /// `AnimationActor.restoreHome()` for a component actor, in the active storyboard.
    ///
    /// Each visited occurrence is put back at its design position. The restore actions are
    /// recorded by the Animation workspace user interface, so without a [`PlaybackHost`] no
    /// action is created. With one, each visited occurrence gets one restore action at once
    /// ([`Self::record_restore`]). A leaf visits only itself. An occurrence with children
    /// visits itself (window start `L0`, the end when the call starts), then its immediate
    /// children with move or rotation actions (`L0 + 1`), then each child's own children
    /// with such actions as one batch per visited child, the counter shared across
    /// siblings and raised before every batch. Before each occurrence is recorded, `S`
    /// (from 0) is raised to the end of that occurrence's action found by walking back from
    /// its latest action starting at or before the current end to the first one ending at
    /// or before it. Finally `E = max(playhead, L0)` (`S + 1` when not after `S`), and for
    /// each visited occurrence in path order, separately for its moves and its rotations,
    /// the earliest action of the trailing run that ends after the occurrence's window
    /// start is retimed to `[S, E]`: only restore actions recorded past `L0` qualify, so
    /// nothing moves unless the playhead is past the end.
    ///
    /// An occurrence that does not resolve, or that is not an actor of the storyboard (it has
    /// no action), changes nothing and raises no error. Returns the
    /// actor's action with the latest start (the first of equal starts), `None` when the
    /// actor has no action.
    ///
    /// # Errors
    /// Code 4 when the active storyboard was deleted and released.
    pub fn restore_home(
        &mut self,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
    ) -> ApiResult<Option<ActionId>> {
        let id = self.active_storyboard().id().to_owned();
        let is_actor = self
            .active_storyboard()
            .actor_order
            .contains(&ActorKey::Component(path.clone()));
        if is_actor && view.resolves(path) && self.has_ui() {
            let has_transforms = |m: &Self, p: &OccurrencePath| {
                m.active_storyboard()
                    .actor_actions(&ActorKey::Component(p.clone()), AnimationActionType::None)
                    .iter()
                    .any(|a| a.is_transform())
            };
            let children = view.children(path);
            if children.is_empty() {
                self.record_restore(&id, view, path)?;
            } else {
                let l0 = self.storyboard(&id)?.end();
                let mut s = 0.0_f64;
                let mut windows: Vec<(OccurrencePath, f64)> = Vec::new();
                let mut visit = |m: &mut Self, p: &OccurrencePath, n: f64| -> ApiResult<()> {
                    let sb = m.storyboard(&id)?;
                    let end = sb.end();
                    let own = sb
                        .actor_actions(&ActorKey::Component(p.clone()), AnimationActionType::None);
                    if let Some(a) = own
                        .iter()
                        .filter(|a| a.start <= end)
                        .rev()
                        .find(|a| a.end <= end)
                    {
                        s = s.max(a.end);
                    }
                    windows.push((p.clone(), n));
                    m.record_restore(&id, view, p)
                };
                visit(self, path, l0)?;
                for c in &children {
                    if has_transforms(self, c) {
                        visit(self, c, l0 + 1.0)?;
                    }
                }
                let mut counter = l0 + 1.0;
                // Depth first: each visited child's children form one batch.
                fn batches(
                    view: &dyn AssemblyView,
                    list: &[OccurrencePath],
                    out: &mut Vec<Vec<OccurrencePath>>,
                ) {
                    for k in list {
                        let kids = view.children(k);
                        out.push(kids.clone());
                        batches(view, &kids, out);
                    }
                }
                let mut all = Vec::new();
                batches(view, &children, &mut all);
                for batch in all {
                    counter += 1.0;
                    for k in batch {
                        if has_transforms(self, &k) {
                            visit(self, &k, counter)?;
                        }
                    }
                }
                let mut e = self.storyboard(&id)?.playhead.max(l0);
                if e <= s {
                    e = s + 1.0;
                }
                windows.sort_by(|a, b| a.0.cmp(&b.0));
                for (p, n) in windows {
                    for kind in [AnimationActionType::Move, AnimationActionType::Rotation] {
                        let sb = self.storyboard_mut(&id)?;
                        let list = sb.actor_actions(&ActorKey::Component(p.clone()), kind);
                        let pick = list
                            .iter()
                            .rev()
                            .take_while(|a| a.end > n)
                            .last()
                            .map(|a| a.id);
                        if let Some(aid) = pick {
                            if let Some(a) = sb.action_mut(aid) {
                                a.start = s;
                            }
                            sb.resort();
                            if let Some(a) = sb.action_mut(aid) {
                                a.end = e;
                            }
                        }
                    }
                }
            }
        }
        let sb = self.storyboard(&id)?;
        Ok(sb
            .actor_actions(
                &ActorKey::Component(path.clone()),
                AnimationActionType::None,
            )
            .iter()
            .fold(None, |best: Option<&Action>, a| match best {
                Some(b) if b.start >= a.start => Some(b),
                _ => Some(a),
            })
            .map(|a| a.id))
    }

    /// Records the restore action of one occurrence, as the Animation workspace recorder
    /// does once the occurrence is back at its design position. With `L` the current end
    /// and `P` the playhead, the action ends at `E = max(P, L)`. Its payload is the inverse
    /// of the occurrence's accumulated animation at `E` (ancestors and restores already
    /// recorded included) with 0.001 cm added to its x translation: a move when its rotation
    /// part is the identity, else a rotation. Nothing is recorded when the transform at `L`
    /// equals the design transform or is the identity, or when the inverse is the identity
    /// within 0.01. The start is the larger of the occurrence's own last move or rotation
    /// end before `E` and the recording-mode start ([`Self::recording_start`]).
    fn record_restore(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
    ) -> ApiResult<()> {
        let sb = self.storyboard(id)?;
        let l = sb.end();
        let p = sb.playhead;
        let e = p.max(l);
        let at_l = sb.transform_at(view, path, l);
        if at_l.is_equal_to(&view.original_transform(path)) || at_l.is_equal_to(&Matrix4::IDENTITY)
        {
            return Ok(());
        }
        let inverse = sb.animation_transform(path, e).inverse();
        // Inversion always yields a matrix; a singular transform inverts to non-finite
        // cells and cannot be undone.
        if !inverse.m.iter().flatten().all(|c| c.is_finite()) {
            return Err(ApiError::internal(
                "the animated transform cannot be undone",
            ));
        }
        let near_identity = (0..4).all(|r| {
            (0..4).all(|c| (inverse.m[r][c] - if r == c { 1.0 } else { 0.0 }).abs() <= 0.01)
        });
        if near_identity {
            return Ok(());
        }
        let payload_matrix = Matrix4::from_translation(Vector3::new(0.001, 0.0, 0.0)) * inverse;
        let rotation_left = (0..3).any(|r| {
            (0..3).any(|c| (payload_matrix.m[r][c] - if r == c { 1.0 } else { 0.0 }).abs() > 1e-12)
        });
        let (payload, kind) = if rotation_left {
            (
                ActionPayload::Rotation {
                    matrix: payload_matrix,
                },
                AnimationActionType::Rotation,
            )
        } else {
            (
                ActionPayload::Move {
                    translation: payload_matrix.translation(),
                },
                AnimationActionType::Move,
            )
        };
        let key = ActorKey::Component(path.clone());
        let mut base: f64 = 0.0;
        for k in [AnimationActionType::Move, AnimationActionType::Rotation] {
            if let Some(a) = latest_starting(&sb.actor_actions(&key, k), e)
                && a.end < e
            {
                base = base.max(a.end);
            }
        }
        let start = base.max(self.recording_start(sb, &key, kind, p));
        let aid = self.alloc_action();
        self.storyboard_mut(id)?.add_action(Action {
            id: aid,
            actor: key,
            payload,
            start,
            end: e,
            instant: false,
            enabled: true,
        });
        Ok(())
    }

    /// The start the recording mode gives an action of `kind` recorded for `actor` at the
    /// playhead `p`. `X` is the action, over every actor in actor order (each actor's
    /// actions by start, stopping at its first action ending at or after `p`), with the
    /// latest end strictly before `p` (the first found on equal ends); `Y` is the actor's
    /// latest-starting action of `kind` that starts and ends at or before `p`.
    /// Overlapped by half seconds: 0 when `p − 0.5 ≤ 0`; `X.end` when `X` is the actor's own
    /// action of `kind`; otherwise the larger of `X.end − 0.5` (0 without `X`) and `Y.end`,
    /// never below 0. From time 0: `Y.end`, else 0. Sequential: `X.end`, else 0.
    fn recording_start(
        &self,
        sb: &Storyboard,
        actor: &ActorKey,
        kind: AnimationActionType,
        p: f64,
    ) -> f64 {
        let mut x: Option<&Action> = None;
        for k in &sb.actor_order {
            for a in sb.actor_actions(k, AnimationActionType::None) {
                if a.end >= p {
                    break;
                }
                if x.is_none_or(|b| a.end > b.end) {
                    x = Some(a);
                }
            }
        }
        let y = latest_starting(&sb.actor_actions(actor, kind), p);
        match recording_mode_from_model(self.recording_mode_model) {
            RecordingMode::OverlappedByHalfSeconds => {
                if p - 0.5 <= 0.0 {
                    return 0.0;
                }
                if let Some(x) = x
                    && &x.actor == actor
                    && x.action_type() == kind
                {
                    return x.end;
                }
                let mut base = x.map_or(0.0, |x| x.end - 0.5);
                if let Some(y) = y
                    && y.end > base
                {
                    base = y.end;
                }
                base.max(0.0)
            }
            RecordingMode::StartFromTime0 => y.map_or(0.0, |y| y.end),
            RecordingMode::Sequential => x.map_or(0.0, |x| x.end),
        }
    }

    /// `AnimationAction.deleteMe()`.
    ///
    /// # Errors
    /// Code 4 for a deleted storyboard or action.
    pub fn delete_action(&mut self, id: &str, action: ActionId) -> ApiResult<bool> {
        let sb = self.storyboard_mut(id)?;
        if sb.remove_actions(&[action]).is_empty() {
            return Err(ApiError::deleted("the action no longer exists"));
        }
        sb.prune_actors();
        Ok(true)
    }

    fn with_action(
        &mut self,
        id: &str,
        action: ActionId,
        f: impl FnOnce(&mut Action) -> ApiResult<()>,
    ) -> ApiResult<bool> {
        let sb = self.storyboard_mut(id)?;
        let a = sb
            .action_mut(action)
            .ok_or_else(|| ApiError::deleted("the action no longer exists"))?;
        f(a)?;
        sb.resort();
        Ok(true)
    }

    /// `AnimationAction.start` (set).
    ///
    /// # Errors
    /// See [`action::set_start`].
    pub fn set_action_start(&mut self, id: &str, action: ActionId, s: f64) -> ApiResult<bool> {
        self.with_action(id, action, |a| action::set_start(a, s))
    }

    /// `AnimationAction.end` (set).
    ///
    /// # Errors
    /// See [`action::set_end`].
    pub fn set_action_end(&mut self, id: &str, action: ActionId, e: f64) -> ApiResult<bool> {
        self.with_action(id, action, |a| action::set_end(a, e))
    }

    /// `AnimationAction.duration` (set).
    ///
    /// # Errors
    /// See [`action::set_duration`].
    pub fn set_action_duration(&mut self, id: &str, action: ActionId, d: f64) -> ApiResult<bool> {
        self.with_action(id, action, |a| action::set_duration(a, d))
    }

    /// `AnimationAction.moveTo(position)`.
    ///
    /// # Errors
    /// See [`action::move_to`].
    pub fn move_action(&mut self, id: &str, action: ActionId, p: f64) -> ApiResult<bool> {
        self.with_action(id, action, |a| action::move_to(a, p))
    }

    /// `AnimationAction.setDurationTransition(start, end)`.
    ///
    /// # Errors
    /// See [`action::set_duration_transition`].
    pub fn set_action_duration_transition(
        &mut self,
        id: &str,
        action: ActionId,
        s: f64,
        e: f64,
    ) -> ApiResult<bool> {
        self.with_action(id, action, |a| action::set_duration_transition(a, s, e))
    }

    /// `AnimationVisibilityAction.setTransition` / `AnimationViewAction.setTransition`.
    ///
    /// # Errors
    /// See [`action::set_visibility_transition`] and [`action::set_view_transition`].
    pub fn set_action_transition(
        &mut self,
        id: &str,
        action: ActionId,
        is_instant: bool,
        s: f64,
        e: f64,
    ) -> ApiResult<bool> {
        self.with_action(id, action, |a| match a.payload {
            ActionPayload::View { .. } => set_view_transition(a, is_instant, s, e),
            _ => set_visibility_transition(a, is_instant, s, e),
        })
    }

    /// `AnimationMoveAction.translation` (set).
    ///
    /// # Errors
    /// Code 3 when the action is not a move.
    pub fn set_move_translation(
        &mut self,
        id: &str,
        action: ActionId,
        t: Vector3,
    ) -> ApiResult<bool> {
        self.with_action(id, action, |a| match &mut a.payload {
            ActionPayload::Move { translation } => {
                *translation = t;
                Ok(())
            }
            _ => Err(ApiError::bad_call("not a move action")),
        })
    }

    /// `AnimationRotationAction.rotation` (set): must be a proper rotation.
    ///
    /// # Errors
    /// Code 3 for a non-rotation action or an improper matrix.
    pub fn set_rotation_matrix(
        &mut self,
        id: &str,
        action: ActionId,
        m: Matrix4,
    ) -> ApiResult<bool> {
        action::check_proper_rotation(&m)?;
        self.with_action(id, action, |a| match &mut a.payload {
            ActionPayload::Rotation { matrix } => {
                *matrix = m;
                Ok(())
            }
            _ => Err(ApiError::bad_call("not a rotation action")),
        })
    }

    // ---- components ---------------------------------------------------------------------

    /// `AnimationComponent.getTransform(time)`, evaluated in the active storyboard.
    ///
    /// # Errors
    /// Code 3 for a negative time.
    pub fn component_transform(
        &self,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
        time: f64,
    ) -> ApiResult<Matrix4> {
        require_non_negative(time, "the time")?;
        Ok(self.active_storyboard().transform_at(view, path, time))
    }

    /// `AnimationComponent.getVisibility(time)`, evaluated in the active storyboard.
    ///
    /// # Errors
    /// Code 3 for a negative time.
    pub fn component_visibility(
        &self,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
        time: f64,
    ) -> ApiResult<bool> {
        require_non_negative(time, "the time")?;
        Ok(self.active_storyboard().visibility_at(view, path, time))
    }

    /// The override in effect for a component in a storyboard: the storyboard's own, else
    /// the all-storyboards one.
    #[must_use]
    pub fn appearance_override(
        &self,
        storyboard: &str,
        path: &OccurrencePath,
    ) -> Option<&AppearanceOverride> {
        self.overrides_one
            .get(&(storyboard.to_owned(), path.clone()))
            .or_else(|| self.overrides_all.get(path))
    }

    /// `Storyboard.setAppearance(components, appearance, applyToAllStoryboards)`: sets the
    /// appearance scope, then finds or makes an enabled override per component. Components
    /// before an invalid entry stay changed.
    ///
    /// # Errors
    /// Code 3 for an empty list, a missing appearance, one without a visual material, or an
    /// unresolvable component.
    pub fn set_appearance(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        components: &[OccurrencePath],
        appearance: Option<&AppearanceRef>,
        all_storyboards: bool,
    ) -> ApiResult<bool> {
        if components.is_empty() {
            return Err(ApiError::bad_call("no components were given"));
        }
        let Some(appearance) = appearance else {
            return Err(ApiError::bad_call("the appearance is missing"));
        };
        if !appearance.has_visual_material {
            return Err(ApiError::bad_call("the appearance has no visual material"));
        }
        self.storyboard(id)?;
        let scope = if all_storyboards {
            AppearanceScope::AllStoryboards
        } else {
            AppearanceScope::ThisStoryboard
        };
        self.appearance_scope = scope.model_value();
        for path in components {
            if !view.resolves(path) {
                return Err(ApiError::bad_call(
                    "the component is not part of the assembly",
                ));
            }
            let o = AppearanceOverride {
                appearance: appearance.clone(),
                enabled: true,
            };
            match scope {
                AppearanceScope::AllStoryboards => {
                    self.overrides_all.insert(path.clone(), o);
                }
                AppearanceScope::ThisStoryboard => {
                    self.overrides_one.insert((id.to_owned(), path.clone()), o);
                }
            }
        }
        Ok(true)
    }

    /// `Storyboard.toggleAppearanceOverrideStatus(components, toggledOn)`: components without
    /// an override fail (code 3); earlier components stay toggled.
    ///
    /// # Errors
    /// Code 3 for an empty list, an unresolvable component or a component without override.
    pub fn toggle_appearance_override(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        components: &[OccurrencePath],
        on: bool,
    ) -> ApiResult<bool> {
        if components.is_empty() {
            return Err(ApiError::bad_call("no components were given"));
        }
        for path in components {
            if !view.resolves(path) {
                return Err(ApiError::bad_call(
                    "the component is not part of the assembly",
                ));
            }
            let key = (id.to_owned(), path.clone());
            let o = if let Some(o) = self.overrides_one.get_mut(&key) {
                o
            } else if let Some(o) = self.overrides_all.get_mut(path) {
                o
            } else {
                return Err(ApiError::bad_call(
                    "the component has no appearance override",
                ));
            };
            o.enabled = on;
        }
        Ok(true)
    }
}

/// The latest-starting action of a list (in start order) that starts and ends at or before
/// `t`.
fn latest_starting<'a>(list: &[&'a Action], t: f64) -> Option<&'a Action> {
    list.iter()
        .rev()
        .find(|a| a.start <= t && a.end <= t)
        .copied()
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::host::{StaticAssembly, StaticOccurrence};
    use std::cell::RefCell;
    use std::rc::Rc;

    #[derive(Default)]
    pub(crate) struct UiLog {
        pub played: Vec<(String, f64, f64)>,
        pub full_screen: bool,
        pub toggles: u32,
        pub refreshes: u32,
        pub active: bool,
    }

    pub(crate) struct TestUi(pub Rc<RefCell<UiLog>>);

    impl PlaybackHost for TestUi {
        fn is_playing(&self) -> bool {
            !self.0.borrow().played.is_empty()
        }
        fn play_range(&mut self, id: &str, b: f64, e: f64) -> bool {
            self.0.borrow_mut().played.push((id.to_owned(), b, e));
            true
        }
        fn is_full_screen(&self) -> bool {
            self.0.borrow().full_screen
        }
        fn toggle_full_screen(&mut self) {
            let mut l = self.0.borrow_mut();
            l.full_screen = !l.full_screen;
            l.toggles += 1;
        }
        fn refresh_recording_state(&mut self) {
            self.0.borrow_mut().refreshes += 1;
        }
        fn is_animation_workspace_active(&self) -> bool {
            self.0.borrow().active
        }
        fn activate_animation_workspace(&mut self) {
            self.0.borrow_mut().active = true;
        }
    }

    pub(crate) fn assembly() -> (StaticAssembly, OccurrencePath) {
        let mut a = StaticAssembly::new("root");
        let p = a
            .add(
                &OccurrencePath::root(),
                1,
                StaticOccurrence {
                    name: "part:1".into(),
                    transform: Matrix4::IDENTITY,
                    visible: true,
                    block: None,
                },
            )
            .unwrap();
        (a, p)
    }

    #[test]
    fn recording_mode_is_permuted_in_the_model() {
        let mut m = AnimationManager::new();
        assert_eq!(m.recording_mode(), RecordingMode::OverlappedByHalfSeconds);
        m.set_recording_mode(0);
        assert_eq!(m.recording_mode_model, 1);
        assert_eq!(m.recording_mode(), RecordingMode::StartFromTime0);
        m.set_recording_mode(2);
        assert_eq!(m.recording_mode(), RecordingMode::Sequential);
        m.set_recording_mode(77);
        assert_eq!(m.recording_mode(), RecordingMode::StartFromTime0);
        assert!(m.is_watermark_shown());
        assert!(m.is_view_recording_on());
    }

    #[test]
    fn names_come_from_the_counter_without_collision_checks() {
        let mut m = AnimationManager::new();
        assert_eq!(m.item(0).unwrap().name(), "Storyboard1");
        let id2 = m.add(&StaticAssembly::new("root"), true);
        m.rename(&id2, "Storyboard3").unwrap();
        let id3 = m.add(&StaticAssembly::new("root"), true);
        assert_eq!(m.storyboard(&id3).unwrap().name(), "Storyboard3");
        // Exact, case-sensitive lookup returns the first match.
        assert_eq!(m.item_by_name("Storyboard3").unwrap().unwrap().id(), id2);
        assert!(m.item_by_name("storyboard3").unwrap().is_none());
        assert!(m.item_by_name("").is_err());
        assert!(m.item(3).is_err());
        // add does not activate.
        assert!(m.is_active(m.item(0).unwrap().id()).unwrap());
        assert!(m.rename(&id3, "").is_err());
    }

    #[test]
    fn copy_move_and_delete() {
        let mut m = AnimationManager::new();
        let first = m.item(0).unwrap().id().to_owned();
        let second = m.add(&StaticAssembly::new("root"), true);
        let c = m.copy(&first, "", None, true).unwrap();
        assert_eq!(m.item(2).unwrap().id(), c);
        assert_eq!(m.item(2).unwrap().name(), "Storyboard1");
        assert_ne!(c, first);
        let c2 = m.copy(&first, "X", Some(&first), false).unwrap();
        assert_eq!(m.item(1).unwrap().id(), c2);
        // move first after the last
        m.move_to(&first, Some(&c), false).unwrap();
        assert_eq!(m.storyboards().last().unwrap().id(), first);
        assert!(m.move_to(&first, Some(&first), true).is_err());
        assert!(m.move_to(&first, None, true).is_err());
        assert!(m.is_active(&first).unwrap());
        for id in [c, c2, second] {
            m.delete(&id).unwrap();
        }
        assert_eq!(m.delete(&first).unwrap_err().code_value(), 3);
    }

    #[test]
    fn move_component_validation_and_trail() {
        let (a, p) = assembly();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        assert!(
            m.move_component(&id, &a, None, Vector3::X, 0.0, 1.0, false)
                .is_err()
        );
        assert!(
            m.move_component(&id, &a, Some(&p), Vector3::X, -0.1, 1.0, false)
                .is_err()
        );
        assert!(
            m.move_component(&id, &a, Some(&p), Vector3::X, 1.0, 0.5, false)
                .is_err()
        );
        let bad = OccurrencePath(vec![42]);
        assert!(
            m.move_component(&id, &a, Some(&bad), Vector3::X, 0.0, 1.0, false)
                .is_err()
        );
        let act = m
            .move_component(&id, &a, Some(&p), Vector3::X, 1.0, 1.0, true)
            .unwrap();
        let sb = m.storyboard(&id).unwrap();
        assert_eq!(sb.action(act).unwrap().duration(), 0.0);
        assert!(sb.trail_visible(&ActorKey::Component(p.clone())));
    }

    #[test]
    fn show_hide_has_partial_effect_and_rejects_default_time() {
        let (a, p) = assembly();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        assert!(m.show_hide(&id, &a, &[Some(p.clone())], -1.0).is_err());
        assert!(m.show_hide(&id, &a, &[], 1.0).is_err());
        let r = m.show_hide(&id, &a, &[Some(p.clone()), None], 1.0);
        assert!(r.is_err());
        assert_eq!(m.storyboard(&id).unwrap().actions().len(), 1);
        assert!(!m.component_visibility(&a, &p, 1.0).unwrap());
        m.actor_show_hide(&id, &a, &p, 1.0).unwrap();
        assert!(m.component_visibility(&a, &p, 1.0).unwrap());
        assert!(m.component_visibility(&a, &p, -1.0).is_err());
    }

    #[test]
    fn play_needs_the_ui_only_for_a_valid_interval() {
        let (a, p) = assembly();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        m.move_component(&id, &a, Some(&p), Vector3::X, 0.0, 2.0, false)
            .unwrap();
        assert_eq!(m.play(&id, false, 3.0, 0.0), Ok(false));
        assert_eq!(m.play(&id, false, 0.0, 0.0).unwrap_err().code_value(), 3);
        let log = Rc::new(RefCell::new(UiLog::default()));
        m.set_playback_host(Some(Box::new(TestUi(log.clone()))));
        assert_eq!(m.play(&id, false, 0.5, -4.0), Ok(true));
        assert_eq!(log.borrow().played[0].1, 0.5);
        assert_eq!(log.borrow().played[0].2, 2.0);
        assert!(m.is_in_play_mode(&id).unwrap());
        m.set_full_screen_mode(true).unwrap();
        m.set_full_screen_mode(true).unwrap();
        assert_eq!(log.borrow().toggles, 1);
        m.set_view_recording_on(false);
        assert_eq!(log.borrow().refreshes, 1);
        m.activate_animation_workspace().unwrap();
        assert!(m.is_animation_workspace_active().unwrap());
    }

    #[test]
    fn headless_fails_like_server_mode() {
        let mut m = AnimationManager::new();
        assert_eq!(m.is_in_full_screen_mode().unwrap_err().code_value(), 3);
        assert_eq!(m.set_full_screen_mode(true).unwrap_err().code_value(), 3);
        assert_eq!(
            m.is_animation_workspace_active().unwrap_err().code_value(),
            3
        );
        let id = m.item(0).unwrap().id().to_owned();
        assert_eq!(m.is_in_play_mode(&id), Ok(false));
        assert!(m.set_view_recording_on(false));
    }

    #[test]
    fn continuing_storyboard_starts_where_the_previous_ended() {
        let (a, p) = assembly();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        m.move_component(
            &id,
            &a,
            Some(&p),
            Vector3::new(3.0, 0.0, 0.0),
            0.0,
            1.0,
            false,
        )
        .unwrap();
        let cont = m.add(&a, false);
        let clean = m.add(&StaticAssembly::new("root"), true);
        assert!(m.storyboard(&clean).unwrap().actions().is_empty());
        let sb = m.storyboard(&cont).unwrap();
        let t = sb.transform_at(&a, &p, 0.0);
        assert_eq!(t.translation(), Vector3::new(3.0, 0.0, 0.0));
    }

    #[test]
    fn appearance_overrides() {
        let (a, p) = assembly();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        let app = AppearanceRef {
            id: "steel".into(),
            has_visual_material: true,
        };
        assert!(
            m.toggle_appearance_override(&id, &a, std::slice::from_ref(&p), false)
                .is_err()
        );
        let novm = AppearanceRef {
            id: "x".into(),
            has_visual_material: false,
        };
        assert!(
            m.set_appearance(&id, &a, std::slice::from_ref(&p), Some(&novm), false)
                .is_err()
        );
        m.set_appearance(&id, &a, std::slice::from_ref(&p), Some(&app), true)
            .unwrap();
        assert_eq!(m.appearance_scope(), 2);
        let other = m.add(&StaticAssembly::new("root"), true);
        assert!(m.appearance_override(&other, &p).unwrap().enabled);
        m.toggle_appearance_override(&id, &a, std::slice::from_ref(&p), false)
            .unwrap();
        assert!(!m.appearance_override(&other, &p).unwrap().enabled);
    }

    #[test]
    fn action_setters_through_the_manager_resort() {
        let (a, p) = assembly();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        let x = m
            .move_component(&id, &a, Some(&p), Vector3::X, 0.0, 1.0, false)
            .unwrap();
        let y = m
            .move_component(&id, &a, Some(&p), Vector3::Y, 2.0, 3.0, false)
            .unwrap();
        m.move_action(&id, x, 5.0).unwrap();
        let order: Vec<ActionId> = m
            .storyboard(&id)
            .unwrap()
            .actions()
            .iter()
            .map(|a| a.id())
            .collect();
        assert_eq!(order, vec![y, x]);
        assert!(m.set_rotation_matrix(&id, x, Matrix4::IDENTITY).is_err());
        assert!(m.set_action_transition(&id, x, true, 0.0, 1.0).is_err());
        m.delete_actor(&id, &ActorKey::Component(p.clone()))
            .unwrap();
        assert!(m.delete_actor(&id, &ActorKey::Component(p)).is_err());
    }

    /// Root → A → (B → C, D); A, B and C moved, D never animated.
    fn three_levels() -> (StaticAssembly, [OccurrencePath; 4]) {
        let occ = |name: &str| StaticOccurrence {
            name: name.into(),
            transform: Matrix4::IDENTITY,
            visible: true,
            block: None,
        };
        let mut s = StaticAssembly::new("root");
        let a = s.add(&OccurrencePath::root(), 1, occ("A")).unwrap();
        let b = s.add(&a, 2, occ("B")).unwrap();
        let c = s.add(&b, 3, occ("C")).unwrap();
        let d = s.add(&a, 4, occ("D")).unwrap();
        (s, [a, b, c, d])
    }

    fn moved(
        m: &mut AnimationManager,
        s: &StaticAssembly,
        p: &OccurrencePath,
        t: Vector3,
        end: f64,
    ) {
        let id = m.active_storyboard().id().to_owned();
        m.move_component(&id, s, Some(p), t, 0.0, end, false)
            .unwrap();
    }

    fn with_ui() -> AnimationManager {
        let mut m = AnimationManager::new();
        m.set_playback_host(Some(Box::new(TestUi(Rc::new(RefCell::new(
            UiLog::default(),
        ))))));
        m
    }

    fn close_v(a: Vector3, b: Vector3) -> bool {
        (a - b).length() < 1e-12
    }

    #[test]
    fn restore_home_on_a_leaf_records_one_restore_with_the_ancestor_motion() {
        let (s, [a, _, c, d]) = three_levels();
        let mut m = with_ui();
        moved(&mut m, &s, &a, Vector3::new(1.0, 0.0, 0.0), 2.0);
        moved(&mut m, &s, &c, Vector3::new(0.0, 0.0, 1.0), 3.0);
        let original = m
            .active_storyboard()
            .actor_actions(&ActorKey::Component(c.clone()), AnimationActionType::None)[0]
            .id;
        // Both of c's actions start at 0: the first one (the original move) is returned.
        assert_eq!(m.restore_home(&s, &c).unwrap(), Some(original));
        let sb = m.active_storyboard();
        let list = sb.actor_actions(&ActorKey::Component(c.clone()), AnimationActionType::None);
        assert_eq!(list.len(), 2);
        let restore = list[1];
        assert_eq!((restore.start, restore.end), (0.0, 3.0));
        let ActionPayload::Move { translation } = restore.payload else {
            panic!("{:?}", restore.payload)
        };
        assert!(close_v(translation, Vector3::new(-0.999, 0.0, -1.0)));
        // The component ends 0.001 cm off its design position along +x.
        let end = sb.animation_transform(&c, 3.0).translation();
        assert!(close_v(end, Vector3::new(0.001, 0.0, 0.0)), "{end:?}");
        // A leaf without actions gets nothing; an unresolved occurrence changes nothing
        // and raises no error.
        assert_eq!(m.restore_home(&s, &d).unwrap(), None);
        let missing = OccurrencePath::root().child(99);
        assert_eq!(m.restore_home(&s, &missing).unwrap(), None);
    }

    #[test]
    fn restore_home_without_a_user_interface_records_nothing() {
        let (s, [a, ..]) = three_levels();
        let mut m = AnimationManager::new();
        moved(&mut m, &s, &a, Vector3::new(1.0, 0.0, 0.0), 2.0);
        let only = m.active_storyboard().all_actions()[0].id;
        assert_eq!(m.restore_home(&s, &a).unwrap(), Some(only));
        assert_eq!(m.active_storyboard().all_actions().len(), 1);
    }

    #[test]
    fn restore_home_undoes_a_rotation_with_its_inverse() {
        let (s, [a, ..]) = three_levels();
        let mut m = with_ui();
        let id = m.active_storyboard().id().to_owned();
        let r = Matrix4::rotation_about_unit_axis(0.5, Vector3::new(0.0, 0.0, 1.0));
        m.rotate_component(&id, &s, Some(&a), r, 0.0, 1.0, false)
            .unwrap();
        m.restore_home(&s, &a).unwrap().unwrap();
        let sb = m.active_storyboard();
        let list = sb.actor_actions(&ActorKey::Component(a.clone()), AnimationActionType::None);
        let ActionPayload::Rotation { matrix } = list[1].payload else {
            panic!()
        };
        let expected = Matrix4::from_translation(Vector3::new(0.001, 0.0, 0.0)) * r.inverse();
        assert!(matrix.is_equal_to(&expected));
        assert_eq!((list[1].start, list[1].end), (0.0, 1.0));
    }

    #[test]
    fn restore_home_with_children_retimes_restores_past_the_end() {
        let (s, [a, b, c, _]) = three_levels();
        let mut m = with_ui();
        moved(&mut m, &s, &a, Vector3::new(1.0, 0.0, 0.0), 2.0);
        moved(&mut m, &s, &b, Vector3::new(0.0, 1.0, 0.0), 1.0);
        moved(&mut m, &s, &c, Vector3::new(0.0, 0.0, 1.0), 3.0);
        let id = m.active_storyboard().id().to_owned();
        m.set_playhead(&id, 5.0).unwrap();
        let returned = m.restore_home(&s, &a).unwrap().unwrap();
        let sb = m.active_storyboard();
        let restore = |p: &OccurrencePath| {
            let list = sb.actor_actions(&ActorKey::Component(p.clone()), AnimationActionType::None);
            let r = list[1];
            let ActionPayload::Move { translation } = r.payload else {
                panic!()
            };
            (r.id, translation, r.start, r.end)
        };
        let (ra, ta, sa, ea) = restore(&a);
        assert_eq!(returned, ra);
        assert!(close_v(ta, Vector3::new(-0.999, 0.0, 0.0)));
        assert_eq!((sa, ea), (3.0, 5.0));
        let (_, tb, sb_, eb) = restore(&b);
        assert!(close_v(tb, Vector3::new(0.0, -1.0, 0.0)));
        assert_eq!((sb_, eb), (3.0, 5.0));
        let (_, tc, sc, ec) = restore(&c);
        assert!(close_v(tc, Vector3::new(0.0, 0.0, -1.0)));
        assert_eq!((sc, ec), (3.0, 5.0));
    }

    #[test]
    fn restore_home_with_the_playhead_at_zero_keeps_the_recorded_times() {
        let (s, [a, b, c, _]) = three_levels();
        let mut m = with_ui();
        moved(&mut m, &s, &a, Vector3::new(1.0, 0.0, 0.0), 2.0);
        moved(&mut m, &s, &b, Vector3::new(0.0, 1.0, 0.0), 1.0);
        moved(&mut m, &s, &c, Vector3::new(0.0, 0.0, 1.0), 3.0);
        m.restore_home(&s, &a).unwrap();
        let sb = m.active_storyboard();
        let times = |p: &OccurrencePath| {
            let list = sb.actor_actions(&ActorKey::Component(p.clone()), AnimationActionType::None);
            (list[1].start, list[1].end)
        };
        assert_eq!(times(&a), (2.0, 3.0));
        assert_eq!(times(&b), (1.0, 3.0));
        assert_eq!(times(&c), (0.0, 3.0));
    }

    #[test]
    fn overlapped_recording_starts_half_a_second_before_another_actor_ends() {
        let mut s = StaticAssembly::new("root");
        let occ = |n: &str| StaticOccurrence {
            name: n.into(),
            transform: Matrix4::IDENTITY,
            visible: true,
            block: None,
        };
        let c = s.add(&OccurrencePath::root(), 1, occ("C")).unwrap();
        let k = s.add(&OccurrencePath::root(), 2, occ("K")).unwrap();
        let mut m = with_ui();
        moved(&mut m, &s, &c, Vector3::new(0.0, 0.0, 1.0), 3.0);
        moved(&mut m, &s, &k, Vector3::new(1.0, 0.0, 0.0), 4.0);
        let id = m.active_storyboard().id().to_owned();
        m.set_playhead(&id, 5.0).unwrap();
        m.restore_home(&s, &c).unwrap();
        let sb = m.active_storyboard();
        let list = sb.actor_actions(&ActorKey::Component(c.clone()), AnimationActionType::None);
        assert_eq!((list[1].start, list[1].end), (3.5, 5.0));
    }

    #[test]
    fn storyboard_collection_rules() {
        let none = StaticAssembly::new("root");
        let mut m = AnimationManager::new();
        assert_eq!(m.count(), 1);
        let first = m.item(0).unwrap().id().to_owned();
        assert_eq!(m.item(0).unwrap().name(), "Storyboard1");
        assert!(m.is_active(&first).unwrap());
        assert_eq!(m.recording_mode(), RecordingMode::OverlappedByHalfSeconds);
        let s2 = m.add(&none, true);
        let s3 = m.add(&none, true);
        assert_eq!(m.storyboard(&s2).unwrap().name(), "Storyboard2");
        m.delete(&s3).unwrap();
        let s4 = m.add(&none, true);
        assert_eq!(m.storyboard(&s4).unwrap().name(), "Storyboard4");
        let c = m.copy(&first, "", None, true).unwrap();
        assert_eq!(m.storyboard(&c).unwrap().name(), "Storyboard1");
        let s5 = m.add(&none, true);
        assert_eq!(m.storyboard(&s5).unwrap().name(), "Storyboard5");
        // The counter is saved with the design and never reused after reopening.
        let saved = m.storyboard_name_counter();
        let mut reopened = AnimationManager::new();
        reopened.restore_storyboard_name_counter(saved);
        let s6 = reopened.add(&none, true);
        assert_eq!(reopened.storyboard(&s6).unwrap().name(), "Storyboard6");
        // Deleting the active storyboard leaves it active, outside the collection.
        m.activate(&s2).unwrap();
        m.delete(&s2).unwrap();
        assert_eq!(m.active_storyboard().id(), s2);
        assert!(m.storyboards().iter().all(|s| s.id() != s2));
        assert!(!m.is_active(&first).unwrap());
        assert!(m.is_active(&s2).unwrap());
        // Activating another storyboard releases it.
        m.activate(&first).unwrap();
        assert_eq!(m.storyboard(&s2).unwrap_err().code_value(), 4);
        // The playhead: negative and NaN are ignored without activating; a valid time
        // past the end is stored and activates.
        m.set_playhead(&s4, -1.0).unwrap();
        m.set_playhead(&s4, f64::NAN).unwrap();
        assert!(m.is_active(&first).unwrap());
        assert_eq!(m.storyboard(&s4).unwrap().playhead(), 0.0);
        m.set_playhead(&s4, 2.5).unwrap();
        assert!(m.is_active(&s4).unwrap());
        assert_eq!(m.storyboard(&s4).unwrap().playhead(), 2.5);
        assert_eq!(m.storyboard(&s4).unwrap().end(), 0.0);
        // The only storyboard cannot be deleted.
        let mut lone = AnimationManager::new();
        let only = lone.item(0).unwrap().id().to_owned();
        assert_eq!(lone.delete(&only).unwrap_err().code_value(), 3);
    }

    #[test]
    fn evaluation_rules() {
        let (mut s, [a, b, ..]) = three_levels();
        s.get_mut(&a).unwrap().transform = Matrix4::from_translation(Vector3::new(5.0, 0.0, 0.0));
        let mut m = AnimationManager::new();
        let id = m.active_storyboard().id().to_owned();
        m.move_component(
            &id,
            &s,
            Some(&b),
            Vector3::new(1.0, 0.0, 0.0),
            0.0,
            2.0,
            false,
        )
        .unwrap();
        m.move_component(
            &id,
            &s,
            Some(&b),
            Vector3::new(0.0, 1.0, 0.0),
            1.0,
            3.0,
            false,
        )
        .unwrap();
        let quarter = Matrix4::rotation_about_unit_axis(
            std::f64::consts::FRAC_PI_2,
            Vector3::new(0.0, 0.0, 1.0),
        );
        m.rotate_component(&id, &s, Some(&a), quarter, 1.0, 2.0, false)
            .unwrap();
        let sb = m.active_storyboard();
        // Actors in the order each first received an action.
        assert_eq!(
            sb.actors(),
            vec![
                ActorKey::Component(b.clone()),
                ActorKey::Component(a.clone())
            ]
        );
        // The animation applies after the design transform, about the world origin.
        let t = sb
            .transform_at(&s, &a, 2.0)
            .transform_point(cw_math::Point3::ORIGIN);
        assert!((t.x).abs() < 1e-12 && (t.y - 5.0).abs() < 1e-12, "{t:?}");
        // Overlapping moves: finished first, then running ones in start order, linearly.
        // b also carries its parent a's rotation, which is still running at 1.5.
        let own = {
            let mut only = sb.clone();
            only.actions
                .retain(|x| x.actor == ActorKey::Component(b.clone()));
            only.animation_transform(&b, 1.5).translation()
        };
        assert!((own.x - 0.75).abs() < 1e-12 && (own.y - 0.25).abs() < 1e-12);
        let hide = m.actor_show_hide(&id, &s, &b, 1.0).unwrap();
        m.set_action_transition(&id, hide, false, 1.0, 3.0).unwrap();
        let sb = m.active_storyboard();
        // A timed visibility change reports its new state as soon as t is past its start.
        assert!(sb.visibility_at(&s, &b, 1.0));
        assert!(!sb.visibility_at(&s, &b, 2.0));
        assert!(!sb.visibility_at(&s, &b, 3.0));
    }

    #[test]
    fn a_continuing_storyboard_starts_where_the_active_one_ends() {
        let (mut s, [a, b, c, _]) = three_levels();
        let pose = super::super::action::CameraPose {
            eye: cw_math::Point3::new(0.0, 0.0, 10.0),
            target: cw_math::Point3::ORIGIN,
            up: Vector3::Y,
        };
        s.camera = Some(pose);
        let mut m = AnimationManager::new();
        let id = m.active_storyboard().id().to_owned();
        let x = Vector3::new(1.0, 0.0, 0.0);
        m.move_component(&id, &s, Some(&c), x, 0.0, 2.0, false)
            .unwrap();
        let r = Matrix4::rotation_about_unit_axis(0.5, Vector3::new(0.0, 0.0, 1.0));
        m.rotate_component(&id, &s, Some(&c), r, 2.0, 3.0, false)
            .unwrap();
        m.actor_show_hide(&id, &s, &c, 1.0).unwrap();
        m.move_component(&id, &s, Some(&b), x, 0.0, 1.0, false)
            .unwrap();
        // a moves away and back: its seed is kept although it is the identity.
        m.move_component(&id, &s, Some(&a), x, 0.0, 1.0, false)
            .unwrap();
        m.move_component(&id, &s, Some(&a), -x, 1.0, 2.0, false)
            .unwrap();
        let end_c = m.active_storyboard().animation_transform(&c, 3.0);
        let next = m.add(&s, false);
        assert!(!m.is_active(&next).unwrap());
        let sb = m.storyboard(&next).unwrap();
        let of = |p: &OccurrencePath| {
            sb.actor_actions(&ActorKey::Component(p.clone()), AnimationActionType::None)
        };
        let cs = of(&c);
        assert_eq!(cs.len(), 2);
        let vis = cs.iter().find(|x| x.is_instant()).unwrap();
        assert_eq!((vis.start, vis.end), (-1.0, 0.0));
        assert_eq!(vis.payload, ActionPayload::Visibility { visible: false });
        let rot = cs.iter().find(|x| x.is_transform()).unwrap();
        assert_eq!((rot.start, rot.end), (-1.0, -0.5));
        assert_eq!(rot.payload, ActionPayload::Rotation { matrix: end_c });
        let bm = of(&b);
        assert_eq!(bm.len(), 1);
        assert_eq!(bm[0].payload, ActionPayload::Move { translation: x });
        let am = of(&a);
        assert_eq!(am.len(), 1);
        assert_eq!(
            am[0].payload,
            ActionPayload::Move {
                translation: Vector3::ZERO
            }
        );
        let cam = sb.actor_actions(&ActorKey::Camera, AnimationActionType::None);
        assert_eq!(cam.len(), 1);
        assert_eq!((cam[0].start, cam[0].end), (-1.0, 0.0));
        assert_eq!(cam[0].payload, ActionPayload::View { camera: pose });
        // Without an active camera no camera action is seeded; a clean storyboard is empty.
        s.camera = None;
        let plain = m.add(&s, false);
        let sb = m.storyboard(&plain).unwrap();
        assert!(
            sb.actor_actions(&ActorKey::Camera, AnimationActionType::None)
                .is_empty()
        );
        let clean = m.add(&s, true);
        assert!(m.storyboard(&clean).unwrap().all_actions().is_empty());
    }
}
