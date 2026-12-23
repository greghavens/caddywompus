//! A storyboard: a timeline in seconds holding actions applied to actors.
//!
//! The storyboard keeps its actions ordered by start time (a new action goes after every
//! action that starts no later than it), evaluates an actor's transform and visibility at a
//! time, and implements the time-reversal algorithm. Members that need the playback
//! utility, the appearance library or the collection live on
//! [`AnimationManager`](super::AnimationManager).

use std::collections::BTreeMap;

use cw_math::Matrix4;

use super::action::{Action, ActionId, ActionPayload, ActorKey, CameraPose};
use super::interpolate::{interpolate, normalized_time};
use crate::enums::AnimationActionType;
use crate::host::{AssemblyView, OccurrencePath};

/// A storyboard's model data.
#[derive(Clone, Debug, PartialEq)]
pub struct Storyboard {
    pub(crate) id: String,
    pub(crate) name: String,
    pub(crate) actions: Vec<Action>,
    pub(crate) playhead: f64,
    pub(crate) trails: BTreeMap<ActorKey, bool>,
    pub(crate) reversing: bool,
    /// Actors in the order each first received an action (insertion order, not time).
    pub(crate) actor_order: Vec<ActorKey>,
}

impl Storyboard {
    pub(crate) fn new(id: String, name: String) -> Self {
        Self {
            id,
            name,
            actions: Vec::new(),
            playhead: 0.0,
            trails: BTreeMap::new(),
            reversing: false,
            actor_order: Vec::new(),
        }
    }

    /// The storyboard id: a random UUID drawn when the storyboard is constructed.
    #[must_use]
    pub fn id(&self) -> &str {
        &self.id
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The play-range end: the latest end of any action of any actor (components, camera,
    /// annotations), never below 0. An empty storyboard, or one holding only scratch-zone
    /// actions, ends at 0.
    #[must_use]
    pub fn end(&self) -> f64 {
        self.actions.iter().map(|a| a.end).fold(0.0, f64::max)
    }

    /// The playhead (s). `-1` is the scratch zone.
    #[must_use]
    pub const fn playhead(&self) -> f64 {
        self.playhead
    }

    /// Every action including annotation actions, in storyboard order.
    #[must_use]
    pub fn all_actions(&self) -> &[Action] {
        &self.actions
    }

    /// The actions the API reports, annotation actions excluded: actor by actor in actor
    /// order, each actor's actions in storyboard order (by start time).
    #[must_use]
    pub fn actions(&self) -> Vec<&Action> {
        self.actor_order
            .iter()
            .filter(|k| !matches!(k, ActorKey::Annotation(_)))
            .flat_map(|k| self.actions.iter().filter(move |a| &a.actor == k))
            .collect()
    }

    /// One action by id.
    #[must_use]
    pub fn action(&self, id: ActionId) -> Option<&Action> {
        self.actions.iter().find(|a| a.id == id)
    }

    pub(crate) fn action_mut(&mut self, id: ActionId) -> Option<&mut Action> {
        self.actions.iter_mut().find(|a| a.id == id)
    }

    /// The actors the API reports, annotation actors included, in the order each actor first
    /// received an action (the order of insertion, not of action time). An actor whose last
    /// action is deleted leaves the list; given an action again it is appended at the end.
    #[must_use]
    pub fn actors(&self) -> Vec<ActorKey> {
        self.actor_order.clone()
    }

    /// Drops the actors that no longer have any action.
    pub(crate) fn prune_actors(&mut self) {
        let actions = &self.actions;
        self.actor_order
            .retain(|k| actions.iter().any(|a| &a.actor == k));
    }

    /// The actions of one actor; `AnimationActionType::None` means every type.
    #[must_use]
    pub fn actor_actions(&self, actor: &ActorKey, kind: AnimationActionType) -> Vec<&Action> {
        self.actions
            .iter()
            .filter(|a| {
                &a.actor == actor && (kind == AnimationActionType::None || a.action_type() == kind)
            })
            .collect()
    }

    /// The neighbour in time of an action for the same actor and action type.
    #[must_use]
    pub fn neighbour(&self, id: ActionId, next: bool) -> Option<&Action> {
        let this = self.action(id)?;
        let same: Vec<&Action> = self.actor_actions(&this.actor, this.action_type());
        let pos = same.iter().position(|a| a.id == id)?;
        if next {
            same.get(pos + 1).copied()
        } else {
            pos.checked_sub(1).and_then(|p| same.get(p).copied())
        }
    }

    /// Inserts an action ordered by start time, after every action starting no later.
    pub(crate) fn add_action(&mut self, action: Action) {
        let pos = self
            .actions
            .iter()
            .position(|a| a.start > action.start)
            .unwrap_or(self.actions.len());
        if !self.actor_order.contains(&action.actor) {
            self.actor_order.push(action.actor.clone());
        }
        self.actions.insert(pos, action);
    }

    /// Re-sorts after a time change, keeping the relative order of equal starts.
    pub(crate) fn resort(&mut self) {
        self.actions.sort_by(|a, b| a.start.total_cmp(&b.start));
    }

    pub(crate) fn remove_actions(&mut self, ids: &[ActionId]) -> Vec<Action> {
        let mut removed = Vec::new();
        self.actions.retain(|a| {
            if ids.contains(&a.id) {
                removed.push(a.clone());
                false
            } else {
                true
            }
        });
        removed
    }

    /// The camera pose the storyboard leaves the view in: the pose of its last camera action
    /// in storyboard order, `None` without camera actions.
    pub(crate) fn camera_at_end(&self) -> Option<CameraPose> {
        self.actions.iter().rev().find_map(|a| match a.payload {
            ActionPayload::View { camera } => Some(camera),
            _ => None,
        })
    }

    /// Whether an actor's trail lines are shown.
    #[must_use]
    pub fn trail_visible(&self, actor: &ActorKey) -> bool {
        self.trails.get(actor).copied().unwrap_or(false)
    }

    /// The accumulated animation transform of a component at time `t` (without the design
    /// transform). It takes the enabled transform actions of the component and of every
    /// ancestor occurrence (the root included) that have started by `t` — an action of
    /// positive length is not yet started at exactly its start — ordered by start time
    /// (creation order, then the reference sort, which keeps ties in creation order up to
    /// 32 actions). Starting from the identity, every completed action
    /// (`end ≤ t`) contributes its full transform, then every action still in progress
    /// contributes the in-between of identity → its final transform at its linear progress,
    /// each left-multiplied (`M := C·M`). An in-progress action therefore applies after the
    /// completed ones even when it started earlier.
    #[must_use]
    pub fn animation_transform(&self, path: &OccurrencePath, t: f64) -> Matrix4 {
        let mut keys = vec![ActorKey::Component(path.clone())];
        let mut p = path.parent();
        while let Some(q) = p {
            p = q.parent();
            keys.push(ActorKey::Component(q));
        }
        let mut started: Vec<&Action> = self
            .actions
            .iter()
            .filter(|a| {
                keys.contains(&a.actor)
                    && a.is_transform()
                    && a.enabled
                    && a.start <= t
                    && !(a.end > a.start && a.start == t)
            })
            .collect();
        // Creation order, then the reference sort by start time.
        started.sort_by_key(|a| a.id);
        crate::sort::sort_by(&mut started, |a, b| a.start < b.start);
        let mut m = Matrix4::IDENTITY;
        for a in started.iter().filter(|a| a.end <= t) {
            m = a.final_transform() * m;
        }
        for a in started.iter().filter(|a| a.end > t) {
            let p = normalized_time(t, a.start, a.end);
            m = interpolate(&Matrix4::IDENTITY, &a.final_transform(), p) * m;
        }
        m
    }

    /// The world transform of a component at time `t`: the animation transform applied
    /// after the design transform, `animation · design`, in world coordinates.
    #[must_use]
    pub fn transform_at(&self, view: &dyn AssemblyView, path: &OccurrencePath, t: f64) -> Matrix4 {
        self.animation_transform(path, t) * view.original_transform(path)
    }

    /// The camera at time `t` from the view actions: `None` before the first one ends or
    /// starts; inside an action, the pose between the previous action's pose (or `from`,
    /// the pose before any view action) and its own, linearly; after it, its pose.
    #[must_use]
    pub fn camera_at(&self, from: CameraPose, t: f64) -> Option<CameraPose> {
        let mut current = from;
        let mut any = false;
        for a in self.actions.iter().filter(|a| a.enabled) {
            let ActionPayload::View { camera } = a.payload else {
                continue;
            };
            if t < a.start {
                break;
            }
            any = true;
            let p = normalized_time(t, a.start, a.end);
            let mix = |x: f64, y: f64| x + (y - x) * p;
            current = CameraPose {
                eye: cw_math::Point3::new(
                    mix(current.eye.x, camera.eye.x),
                    mix(current.eye.y, camera.eye.y),
                    mix(current.eye.z, camera.eye.z),
                ),
                target: cw_math::Point3::new(
                    mix(current.target.x, camera.target.x),
                    mix(current.target.y, camera.target.y),
                    mix(current.target.z, camera.target.z),
                ),
                up: cw_math::Vector3::new(
                    mix(current.up.x, camera.up.x),
                    mix(current.up.y, camera.up.y),
                    mix(current.up.z, camera.up.z),
                ),
            };
        }
        any.then_some(current)
    }

    /// The visibility action in effect for a component at time `t`. The actor's visibility
    /// actions are walked in storyboard order (enabled or not, scratch zone included); an
    /// action starting after `t`, or of positive length starting exactly at `t`, is skipped.
    /// The first remaining action is taken without further checks; after it, the first
    /// action whose end is at or after `t` is taken and the walk stops, and otherwise an
    /// action replaces the one taken when it ends later.
    fn effective_visibility(&self, path: &OccurrencePath, t: f64) -> Option<&Action> {
        let key = ActorKey::Component(path.clone());
        let mut best: Option<&Action> = None;
        for a in self
            .actions
            .iter()
            .filter(|a| a.actor == key && matches!(a.payload, ActionPayload::Visibility { .. }))
        {
            if a.start > t || (a.start == t && a.end - a.start > 0.0) {
                continue;
            }
            match best {
                None => best = Some(a),
                Some(_) if a.end >= t => return Some(a),
                Some(b) if a.end > b.end => best = Some(a),
                Some(_) => {}
            }
        }
        best
    }

    /// The visibility of a component at time `t`: the value of the visibility action in
    /// effect, else the design visibility. A visibility change with a duration reports its
    /// new state as soon as `t` is past its start.
    #[must_use]
    pub fn visibility_at(&self, view: &dyn AssemblyView, path: &OccurrencePath, t: f64) -> bool {
        match self.effective_visibility(path, t).map(|a| &a.payload) {
            Some(ActionPayload::Visibility { visible }) => *visible,
            _ => view.original_visibility(path),
        }
    }

    /// The opacity a component is drawn with at time `t`, given its model opacity. While a
    /// visibility change with a duration runs (`start < t < end`, progress
    /// `q = (t − start)·opacity/(end − start)`, rounded to 32-bit) the component fades: it is
    /// drawn at `q` when becoming visible and at `1 − q` when being hidden (so a hidden
    /// component with a model opacity below 1 starts its fade above that opacity).
    /// Otherwise it is drawn at its model opacity when visible and not at all (0) when hidden.
    #[must_use]
    pub fn display_opacity_at(
        &self,
        view: &dyn AssemblyView,
        path: &OccurrencePath,
        t: f64,
        opacity: f64,
    ) -> f64 {
        if let Some(a) = self.effective_visibility(path, t)
            && !a.instant
            && a.start < t
            && t < a.end
            && let ActionPayload::Visibility { visible } = a.payload
        {
            let q = f64::from(((t - a.start) * opacity / (a.end - a.start)) as f32);
            return if visible { q } else { 1.0 - q };
        }
        if self.visibility_at(view, path, t) {
            opacity
        } else {
            0.0
        }
    }

    /// `Storyboard.reverse()`: mirrors the storyboard about its end `L`. The playhead goes
    /// to `L`, each actor gets a visibility pass then a transform pass, and the playhead is
    /// set to 0. `next_id` allocates ids for synthetic actions.
    pub(crate) fn reverse(
        &mut self,
        view: &dyn AssemblyView,
        next_id: &mut dyn FnMut() -> ActionId,
    ) {
        let l = self.end();
        self.playhead = l;
        self.reversing = true;
        let actors = self.actor_order.clone();
        for actor in actors {
            self.reverse_in_place(view, &actor, l, next_id);
            self.reverse_visibility(view, &actor, l, next_id);
            self.reverse_transforms(&actor, l, next_id);
        }
        self.prune_actors();
        self.playhead = 0.0;
        self.reversing = false;
    }

    fn reverse_visibility(
        &mut self,
        view: &dyn AssemblyView,
        actor: &ActorKey,
        l: f64,
        next_id: &mut dyn FnMut() -> ActionId,
    ) {
        let ActorKey::Component(path) = actor else {
            return;
        };
        let vis_ids: Vec<ActionId> = self
            .actions
            .iter()
            .filter(|a| &a.actor == actor && matches!(a.payload, ActionPayload::Visibility { .. }))
            .map(|a| a.id)
            .collect();
        let needed = !path.is_root()
            && self
                .actions
                .iter()
                .any(|a| vis_ids.contains(&a.id) && a.end > 0.0);
        if !needed {
            return;
        }
        let v0 = view.original_visibility(path);
        let vis_start = self.visibility_at(view, path, 0.0);
        let vis_end = self.visibility_at(view, path, l);
        let any_ends_at_l = self
            .actions
            .iter()
            .any(|a| vis_ids.contains(&a.id) && a.end == l);
        let removed = self.remove_actions(&vis_ids);
        for mut a in removed.into_iter().rev() {
            if a.end > 0.0 {
                if let ActionPayload::Visibility { visible } = &mut a.payload {
                    *visible = !*visible;
                }
                let (s, e) = (l - a.end.max(0.0), l - a.start.max(0.0));
                a.start = s;
                a.end = e;
                self.add_action(a);
            }
        }
        if !any_ends_at_l && (vis_start != vis_end || vis_end != v0) {
            let id = next_id();
            self.add_action(Action {
                id,
                actor: actor.clone(),
                payload: ActionPayload::Visibility { visible: vis_end },
                start: 0.0,
                end: 0.0,
                instant: true,
                enabled: true,
            });
        }
    }

    /// Reverses a camera or annotation actor in place: its actions keep their ids and are
    /// mirrored about `L`, each taking the value of its predecessor and the first one the
    /// value the actor had before it (the design camera or the annotation's design
    /// visibility). When the first action is not confined to the scratch zone, a new action
    /// over `[−1, 0]` holds the last action's value; when it is, the first action takes the
    /// last action's value instead and nothing is added.
    fn reverse_in_place(
        &mut self,
        view: &dyn AssemblyView,
        actor: &ActorKey,
        l: f64,
        next_id: &mut dyn FnMut() -> ActionId,
    ) {
        let initial = match actor {
            ActorKey::Camera => view
                .active_camera()
                .map(|camera| ActionPayload::View { camera }),
            ActorKey::Annotation(n) => Some(ActionPayload::Visibility {
                visible: view.original_annotation_visibility(*n),
            }),
            ActorKey::Component(_) => return,
        };
        let ids: Vec<ActionId> = self
            .actions
            .iter()
            .filter(|a| &a.actor == actor)
            .map(|a| a.id)
            .collect();
        let Some(&first) = ids.first() else {
            return;
        };
        let values: Vec<ActionPayload> = ids
            .iter()
            .filter_map(|id| self.action(*id).map(|a| a.payload.clone()))
            .collect();
        let last_value = values[values.len() - 1].clone();
        let first_action = self.action(first).expect("listed").clone();
        let scratch_only = first_action.start < 0.0 && first_action.end <= 0.0;
        for (i, id) in ids.iter().enumerate() {
            let value = if i == 0 {
                if scratch_only {
                    last_value.clone()
                } else {
                    initial.clone().unwrap_or_else(|| values[0].clone())
                }
            } else {
                values[i - 1].clone()
            };
            let a = self.action_mut(*id).expect("listed");
            a.payload = value;
            let (s, e) = (l - a.end, l - a.start);
            a.start = s;
            a.end = e;
        }
        if !scratch_only {
            let id = next_id();
            self.add_action(Action {
                id,
                actor: actor.clone(),
                payload: last_value,
                start: -1.0,
                end: 0.0,
                instant: false,
                enabled: true,
            });
        }
        self.resort();
    }

    fn reverse_transforms(
        &mut self,
        actor: &ActorKey,
        l: f64,
        next_id: &mut dyn FnMut() -> ActionId,
    ) {
        let transform: Vec<Action> = self
            .actions
            .iter()
            .filter(|a| &a.actor == actor && a.is_transform())
            .cloned()
            .collect();
        if !transform.iter().any(|a| a.end > 0.0) {
            return;
        }
        let mut net = Matrix4::IDENTITY;
        for a in &transform {
            net = a.final_transform() * net;
        }
        let ids: Vec<ActionId> = transform.iter().map(|a| a.id).collect();
        self.remove_actions(&ids);
        if !net.is_equal_to(&Matrix4::IDENTITY) {
            let id = next_id();
            self.add_action(Action {
                id,
                actor: actor.clone(),
                payload: ActionPayload::Rotation { matrix: net },
                start: -1.0,
                end: 0.0,
                instant: false,
                enabled: true,
            });
        }
        for mut a in transform.into_iter().filter(|a| a.end > 0.0) {
            let (s, e) = (l - a.end, l - a.start);
            a.start = s;
            a.end = e;
            a.payload = reversed_payload(&a.payload);
            self.add_action(a);
        }
    }
}

/// The payload a reversed transform action carries: a move goes back by its translation,
/// a rotation by its inverse.
fn reversed_payload(p: &ActionPayload) -> ActionPayload {
    match p {
        ActionPayload::Move { translation } => ActionPayload::Move {
            translation: -*translation,
        },
        ActionPayload::Rotation { matrix } => ActionPayload::Rotation {
            // A singular matrix inverts to non-finite cells; keep it as given then.
            matrix: Some(matrix.inverse())
                .filter(|inverse| inverse.m.iter().flatten().all(|c| c.is_finite()))
                .unwrap_or(*matrix),
        },
        other => other.clone(),
    }
}

/// The interval `Storyboard.play` plays, or `None` when it returns false without playing:
/// start = the playhead when `from_current`, else `begin` with any `begin ≤ 0` read as 0;
/// stop = the storyboard end when `end ≤ 0`, else `end`; playback needs `start < stop` (so
/// a NaN `begin` or `end` never plays).
#[must_use]
pub fn play_interval(
    from_current: bool,
    playhead: f64,
    begin: f64,
    end: f64,
    storyboard_end: f64,
) -> Option<(f64, f64)> {
    let start = if from_current {
        playhead
    } else if begin <= 0.0 {
        0.0
    } else {
        begin
    };
    // Written as `<= 0` substitutions so NaN survives them and then fails `start < stop`.
    let stop = if end <= 0.0 { storyboard_end } else { end };
    (start < stop).then_some((start, stop))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::host::{StaticAssembly, StaticOccurrence};
    use cw_math::{Point3, Vector3};

    fn assembly() -> (StaticAssembly, OccurrencePath) {
        let mut a = StaticAssembly::new("root");
        let p = a
            .add(
                &OccurrencePath::root(),
                1,
                StaticOccurrence {
                    name: "part:1".into(),
                    transform: Matrix4::from_translation(Vector3::new(0.0, 0.0, 1.0)),
                    visible: true,
                    block: None,
                },
            )
            .unwrap();
        (a, p)
    }

    fn mv(id: u64, path: &OccurrencePath, t: Vector3, s: f64, e: f64) -> Action {
        Action {
            id: ActionId(id),
            actor: ActorKey::Component(path.clone()),
            payload: ActionPayload::Move { translation: t },
            start: s,
            end: e,
            instant: false,
            enabled: true,
        }
    }

    #[test]
    fn actions_stay_ordered_by_start() {
        let (_, p) = assembly();
        let mut sb = Storyboard::new("id".into(), "Storyboard1".into());
        sb.add_action(mv(1, &p, Vector3::X, 2.0, 3.0));
        sb.add_action(mv(2, &p, Vector3::X, 0.0, 1.0));
        sb.add_action(mv(3, &p, Vector3::X, 2.0, 4.0));
        let ids: Vec<u64> = sb.actions.iter().map(|a| a.id.0).collect();
        assert_eq!(ids, vec![2, 1, 3]);
        assert_eq!(sb.end(), 4.0);
        assert_eq!(sb.neighbour(ActionId(1), true).unwrap().id, ActionId(3));
        assert_eq!(sb.neighbour(ActionId(1), false).unwrap().id, ActionId(2));
        assert!(sb.neighbour(ActionId(2), false).is_none());
    }

    #[test]
    fn api_actions_are_grouped_by_actor() {
        let (_, p) = assembly();
        let q = OccurrencePath::root().child(7);
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(mv(1, &p, Vector3::X, 2.0, 3.0));
        sb.add_action(mv(2, &q, Vector3::X, 0.0, 1.0));
        sb.add_action(mv(3, &p, Vector3::X, 1.0, 2.0));
        let ids: Vec<u64> = sb.actions().iter().map(|a| a.id.0).collect();
        assert_eq!(ids, vec![3, 1, 2]);
    }

    #[test]
    fn timed_visibility_fades_from_the_model_opacity() {
        let (a, p) = assembly();
        let mut sb = Storyboard::new("id".into(), "S".into());
        let fade = |id, visible, s, e| Action {
            id: ActionId(id),
            actor: ActorKey::Component(p.clone()),
            payload: ActionPayload::Visibility { visible },
            start: s,
            end: e,
            instant: false,
            enabled: true,
        };
        sb.add_action(fade(1, false, 0.0, 2.0));
        assert_eq!(sb.display_opacity_at(&a, &p, 1.0, 0.5), 0.75);
        assert_eq!(sb.display_opacity_at(&a, &p, 0.0, 0.5), 0.5);
        assert_eq!(sb.display_opacity_at(&a, &p, 2.0, 0.5), 0.0);
        sb.add_action(fade(2, true, 4.0, 6.0));
        assert_eq!(sb.display_opacity_at(&a, &p, 5.0, 0.5), 0.25);
        assert_eq!(sb.display_opacity_at(&a, &p, 6.0, 0.5), 0.5);
    }

    #[test]
    fn reverse_mirrors_components_camera_and_visibility() {
        use cw_math::Point3 as P;
        let (mut a, p) = assembly();
        let pose = |x: f64| CameraPose {
            eye: P::new(x, 0.0, 10.0),
            target: P::ORIGIN,
            up: Vector3::new(0.0, 1.0, 0.0),
        };
        a.camera = Some(pose(0.0));
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(mv(1, &p, Vector3::new(10.0, 0.0, 0.0), 0.0, 2.0));
        sb.add_action(mv(2, &p, Vector3::new(0.0, 4.0, 0.0), 2.0, 5.0));
        let cam = |id, x, s, e| Action {
            id: ActionId(id),
            actor: ActorKey::Camera,
            payload: ActionPayload::View { camera: pose(x) },
            start: s,
            end: e,
            instant: false,
            enabled: true,
        };
        sb.add_action(cam(3, 1.0, 0.0, 2.0));
        sb.add_action(cam(4, 2.0, 2.0, 5.0));
        sb.add_action(Action {
            id: ActionId(5),
            actor: ActorKey::Component(p.clone()),
            payload: ActionPayload::Visibility { visible: false },
            start: 1.0,
            end: 1.0,
            instant: true,
            enabled: true,
        });
        let mut next = 100;
        let mut alloc = || {
            next += 1;
            ActionId(next)
        };
        sb.reverse(&a, &mut alloc);
        assert_eq!(sb.playhead(), 0.0);
        let key = ActorKey::Component(p.clone());
        let moves: Vec<(ActionPayload, f64, f64)> = sb
            .actor_actions(&key, AnimationActionType::None)
            .iter()
            .filter(|x| x.is_transform())
            .map(|x| (x.payload.clone(), x.start, x.end))
            .collect();
        assert_eq!(
            moves,
            vec![
                (
                    ActionPayload::Rotation {
                        matrix: Matrix4::from_translation(Vector3::new(10.0, 4.0, 0.0))
                    },
                    -1.0,
                    0.0
                ),
                (
                    ActionPayload::Move {
                        translation: Vector3::new(0.0, -4.0, 0.0)
                    },
                    0.0,
                    3.0
                ),
                (
                    ActionPayload::Move {
                        translation: Vector3::new(-10.0, 0.0, 0.0)
                    },
                    3.0,
                    5.0
                ),
            ]
        );
        let cams: Vec<(u64, ActionPayload, f64, f64)> = sb
            .actor_actions(&ActorKey::Camera, AnimationActionType::None)
            .iter()
            .map(|x| (x.id.0, x.payload.clone(), x.start, x.end))
            .collect();
        let view = |x| ActionPayload::View { camera: pose(x) };
        assert_eq!(
            cams,
            vec![
                (103, view(2.0), -1.0, 0.0),
                (4, view(1.0), 0.0, 3.0),
                (3, view(0.0), 3.0, 5.0),
            ]
        );
        let vis: Vec<(bool, f64)> = sb
            .actor_actions(&key, AnimationActionType::Visibility)
            .iter()
            .map(|x| match x.payload {
                ActionPayload::Visibility { visible } => (visible, x.start),
                _ => unreachable!(),
            })
            .collect();
        assert_eq!(vis, vec![(false, 0.0), (true, 4.0)]);
    }

    #[test]
    fn the_visibility_in_effect_follows_the_walk_rule() {
        let (a, p) = assembly();
        let vis = |id, visible, s: f64, e: f64, instant| Action {
            id: ActionId(id),
            actor: ActorKey::Component(p.clone()),
            payload: ActionPayload::Visibility { visible },
            start: s,
            end: e,
            instant,
            enabled: true,
        };
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(vis(1, false, 1.0, 3.0, false));
        assert!(sb.visibility_at(&a, &p, 1.0));
        assert!(!sb.visibility_at(&a, &p, 2.0));
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(vis(1, true, 0.0, 0.0, true));
        sb.add_action(vis(2, false, 1.0, 3.0, false));
        assert!(sb.visibility_at(&a, &p, 0.0));
        assert!(!sb.visibility_at(&a, &p, 2.0));
        // Past every action: the one ending last wins; the first one taken is kept on a tie.
        sb.add_action(vis(3, true, 1.5, 3.0, false));
        assert!(!sb.visibility_at(&a, &p, 5.0));
    }

    #[test]
    fn transform_accumulates_linearly() {
        let (a, p) = assembly();
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(mv(1, &p, Vector3::new(10.0, 0.0, 0.0), 0.0, 2.0));
        sb.add_action(mv(2, &p, Vector3::new(0.0, 4.0, 0.0), 2.0, 4.0));
        let m = sb.transform_at(&a, &p, 1.0);
        assert_eq!(
            m.transform_point(Point3::ORIGIN),
            Point3::new(5.0, 0.0, 1.0)
        );
        let m = sb.transform_at(&a, &p, 3.0);
        assert_eq!(
            m.transform_point(Point3::ORIGIN),
            Point3::new(10.0, 2.0, 1.0)
        );
        let m = sb.transform_at(&a, &p, 99.0);
        assert_eq!(
            m.transform_point(Point3::ORIGIN),
            Point3::new(10.0, 4.0, 1.0)
        );
    }

    #[test]
    fn visibility_follows_instant_actions() {
        let (a, p) = assembly();
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(Action {
            id: ActionId(1),
            actor: ActorKey::Component(p.clone()),
            payload: ActionPayload::Visibility { visible: false },
            start: 1.0,
            end: 1.0,
            instant: true,
            enabled: true,
        });
        assert!(sb.visibility_at(&a, &p, 0.5));
        assert!(!sb.visibility_at(&a, &p, 1.0));
    }

    #[test]
    fn play_interval_rules() {
        assert_eq!(play_interval(true, 1.0, 5.0, 0.0, 4.0), Some((1.0, 4.0)));
        assert_eq!(play_interval(false, 1.0, -3.0, 2.0, 4.0), Some((0.0, 2.0)));
        assert_eq!(play_interval(false, 1.0, 3.0, -2.0, 4.0), Some((3.0, 4.0)));
        assert_eq!(play_interval(false, 1.0, 4.0, 0.0, 4.0), None);
        assert_eq!(play_interval(false, 1.0, f64::NAN, 3.0, 4.0), None);
        assert_eq!(play_interval(false, 1.0, 1.0, f64::NAN, 4.0), None);
        assert_eq!(play_interval(true, -1.0, 0.0, 0.0, 4.0), Some((-1.0, 4.0)));
    }

    #[test]
    fn reverse_mirrors_moves_and_seeds_the_scratch_zone() {
        let (a, p) = assembly();
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(mv(1, &p, Vector3::new(10.0, 0.0, 0.0), 0.0, 2.0));
        sb.add_action(mv(2, &p, Vector3::new(0.0, 4.0, 0.0), 2.0, 5.0));
        let before_end = sb.transform_at(&a, &p, 5.0);
        let before_start = sb.transform_at(&a, &p, 0.0);
        let mut next = 100;
        sb.reverse(&a, &mut || {
            next += 1;
            ActionId(next)
        });
        assert_eq!(sb.playhead(), 0.0);
        // The reversed storyboard starts where the original ended and ends at home.
        assert!(sb.transform_at(&a, &p, 0.0).is_equal_to(&before_end));
        assert!(sb.transform_at(&a, &p, 5.0).is_equal_to(&before_start));
        let moves: Vec<(f64, f64)> = sb
            .actions
            .iter()
            .filter(|x| x.start >= 0.0)
            .map(|x| (x.start, x.end))
            .collect();
        assert_eq!(moves, vec![(0.0, 3.0), (3.0, 5.0)]);
        let scratch = sb.actions.iter().find(|x| x.start == -1.0).unwrap();
        assert_eq!(scratch.end, 0.0);
        assert_eq!(scratch.action_type(), AnimationActionType::Rotation);
    }

    #[test]
    fn reverse_flips_visibility_and_drops_scratch_only_actions() {
        let (a, p) = assembly();
        let mut sb = Storyboard::new("id".into(), "S".into());
        sb.add_action(mv(9, &p, Vector3::X, 0.0, 4.0));
        let vis = |id, s: f64, e: f64, visible, instant| Action {
            id: ActionId(id),
            actor: ActorKey::Component(p.clone()),
            payload: ActionPayload::Visibility { visible },
            start: s,
            end: e,
            instant,
            enabled: true,
        };
        sb.add_action(vis(1, -1.0, -0.5, true, true));
        sb.add_action(vis(2, 1.0, 1.0, false, true));
        let mut next = 100;
        sb.reverse(&a, &mut || {
            next += 1;
            ActionId(next)
        });
        let vis_actions: Vec<&Action> = sb
            .actions
            .iter()
            .filter(|x| x.action_type() == AnimationActionType::Visibility)
            .collect();
        // Action 1 (scratch only) was dropped; action 2 was mirrored to [3, 3] and flipped;
        // the actor was hidden at L, so a time-0 action hides it at the start.
        assert_eq!(vis_actions.len(), 2);
        let mirrored = vis_actions.iter().find(|x| x.id == ActionId(2)).unwrap();
        assert_eq!((mirrored.start, mirrored.end), (3.0, 3.0));
        assert_eq!(
            mirrored.payload,
            ActionPayload::Visibility { visible: true }
        );
        let synthetic = vis_actions.iter().find(|x| x.id.0 > 100).unwrap();
        assert_eq!(synthetic.start, 0.0);
        assert_eq!(
            synthetic.payload,
            ActionPayload::Visibility { visible: false }
        );
        assert!(!sb.visibility_at(&a, &p, 0.0));
        assert!(sb.visibility_at(&a, &p, 4.0));
    }
}
