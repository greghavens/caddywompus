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

    /// The play-range end: the latest action end, never below 0. An empty storyboard ends
    /// at 0 (`UNCERTAIN.md` U-RND-ANI-END).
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

    /// The actions the API reports: annotation actions excluded.
    #[must_use]
    pub fn actions(&self) -> Vec<&Action> {
        self.actions
            .iter()
            .filter(|a| !matches!(a.actor, ActorKey::Annotation(_)))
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

    /// The actors the API reports, annotation actors excluded, in the order of their first
    /// action (`UNCERTAIN.md` U-ANI-13).
    #[must_use]
    pub fn actors(&self) -> Vec<ActorKey> {
        let mut out: Vec<ActorKey> = Vec::new();
        for a in &self.actions {
            if !matches!(a.actor, ActorKey::Annotation(_)) && !out.contains(&a.actor) {
                out.push(a.actor.clone());
            }
        }
        out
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

    /// Whether an actor's trail lines are shown.
    #[must_use]
    pub fn trail_visible(&self, actor: &ActorKey) -> bool {
        self.trails.get(actor).copied().unwrap_or(false)
    }

    /// The accumulated animation transform of a component actor at time `t` (without the
    /// design transform): starting from the identity, each transform action of the actor
    /// in storyboard order contributes the in-between of identity → its final transform
    /// at its linear progress, left-multiplied (`M := C·M`).
    #[must_use]
    pub fn animation_transform(&self, path: &OccurrencePath, t: f64) -> Matrix4 {
        let key = ActorKey::Component(path.clone());
        let mut m = Matrix4::IDENTITY;
        for a in self
            .actions
            .iter()
            .filter(|a| a.actor == key && a.is_transform() && a.enabled)
        {
            let p = normalized_time(t, a.start, a.end);
            let c = interpolate(&Matrix4::IDENTITY, &a.final_transform(), p);
            m = c * m;
        }
        m
    }

    /// The world transform of a component at time `t`: the animation transform applied
    /// after the design transform (`UNCERTAIN.md` U-ANI-14 for the composition order).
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

    /// The visibility of a component at time `t`: the design visibility, then each
    /// visibility action of the actor in order — an instant action applies from its time,
    /// a duration action once it has ended (`UNCERTAIN.md` U-ANI-20 for the fade).
    #[must_use]
    pub fn visibility_at(&self, view: &dyn AssemblyView, path: &OccurrencePath, t: f64) -> bool {
        let key = ActorKey::Component(path.clone());
        let mut v = view.original_visibility(path);
        for a in self.actions.iter().filter(|a| a.actor == key && a.enabled) {
            if let ActionPayload::Visibility { visible } = a.payload {
                let applies = if a.instant { t >= a.start } else { t >= a.end };
                if applies {
                    v = visible;
                }
            }
        }
        v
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
        let actors: Vec<ActorKey> = {
            let mut v: Vec<ActorKey> = Vec::new();
            for a in &self.actions {
                if !v.contains(&a.actor) {
                    v.push(a.actor.clone());
                }
            }
            v
        };
        for actor in actors {
            self.reverse_visibility(view, &actor, l, next_id);
            self.reverse_transforms(&actor, l, next_id);
        }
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
/// a rotation by its inverse (`UNCERTAIN.md` U-ANI-9 for the per-class inversion).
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
