//! Manual explode: `AnimationExplodeInput` and `Storyboard.manualExplode`.
//!
//! Each leaf component that has an explode direction moves along it. Leaves are grouped by
//! direction; within a group the leaf whose bounding-block centre projects lowest on the
//! direction stays put and the farthest moves by the group's largest projected block
//! extent, the others proportionally in between. One-step explodes move every leaf over the
//! same one-second window; sequential explodes give each leaf an equal slice of it, farthest
//! leaf first.

use std::collections::BTreeMap;

use cw_math::Vector3;

use super::action::{Action, ActionId, ActionPayload, ActorKey};
use super::manager::AnimationManager;
use crate::enums::{AnimationActionType, ExplosionType};
use crate::error::{ApiError, ApiResult};
use crate::host::{AssemblyView, OccurrencePath};

/// Tolerance of the axis test of an explode direction.
pub const AXIS_TOLERANCE: f64 = 1e-6;

/// Projection spread below which every leaf of a group moves by the full distance.
pub const SPREAD_TOLERANCE: f64 = 1e-4;

/// Tolerance under which the current time counts as zero (scratch-zone explode).
pub const ZERO_TIME_TOLERANCE: f64 = 1e-8;

/// Transient settings of a manual explode.
#[derive(Clone, Debug, PartialEq)]
pub struct AnimationExplodeInput {
    component: OccurrencePath,
    explode_all_levels: bool,
    explosion_type: ExplosionType,
    explosion_scale: f64,
    trails: bool,
    directions: BTreeMap<OccurrencePath, Vector3>,
}

impl AnimationExplodeInput {
    /// `Storyboard.createExplodeInput(component)`.
    ///
    /// # Errors
    /// Code 3 for a missing or unresolvable component.
    pub fn new(view: &dyn AssemblyView, component: Option<&OccurrencePath>) -> ApiResult<Self> {
        let Some(component) = component else {
            return Err(ApiError::bad_call("the component is missing"));
        };
        if !view.resolves(component) {
            return Err(ApiError::bad_call(
                "the component is not part of the assembly",
            ));
        }
        Ok(Self {
            component: component.clone(),
            explode_all_levels: true,
            explosion_type: ExplosionType::OneStep,
            explosion_scale: 1.0,
            trails: false,
            directions: BTreeMap::new(),
        })
    }

    /// The assembly being exploded.
    #[must_use]
    pub fn component(&self) -> &OccurrencePath {
        &self.component
    }

    /// `isExplodeAllLevels` (default true). Stored and returned; manual explode moves leaves
    /// regardless.
    #[must_use]
    pub const fn is_explode_all_levels(&self) -> bool {
        self.explode_all_levels
    }

    /// `isExplodeAllLevels` (set).
    pub fn set_explode_all_levels(&mut self, v: bool) {
        self.explode_all_levels = v;
    }

    /// `explosionType` (default one-step).
    #[must_use]
    pub const fn explosion_type(&self) -> ExplosionType {
        self.explosion_type
    }

    /// `explosionType` (set) with a raw integer: only 0 and 1 are accepted.
    ///
    /// # Errors
    /// Code 3 for any other value; the stored value is unchanged.
    pub fn set_explosion_type(&mut self, value: i32) -> ApiResult<()> {
        match ExplosionType::from_value(value) {
            Some(t) => {
                self.explosion_type = t;
                Ok(())
            }
            None => Err(ApiError::bad_call("invalid explosion type")),
        }
    }

    /// `explosionScale` (default 1.0).
    #[must_use]
    pub const fn explosion_scale(&self) -> f64 {
        self.explosion_scale
    }

    /// `explosionScale` (set): `0 ≤ v ≤ 4`, no clamping.
    ///
    /// # Errors
    /// Code 3 for NaN or a value outside the range; the stored value is unchanged.
    pub fn set_explosion_scale(&mut self, v: f64) -> ApiResult<()> {
        if v.is_nan() {
            return Err(ApiError::bad_call("the explosion scale is not a number"));
        }
        if !(0.0..=4.0).contains(&v) {
            return Err(ApiError::bad_call(
                "the explosion scale must be between 0 and 4",
            ));
        }
        self.explosion_scale = v;
        Ok(())
    }

    /// `areTrailLinesVisible` (default false).
    #[must_use]
    pub const fn are_trail_lines_visible(&self) -> bool {
        self.trails
    }

    /// `areTrailLinesVisible` (set).
    pub fn set_trail_lines_visible(&mut self, v: bool) {
        self.trails = v;
    }

    /// `setManualExplodeDirection(component, direction)`: the vector is normalised first and
    /// must then lie within 1e-6 of ±X, ±Y or ±Z; the component must be a leaf below the
    /// input's assembly. Setting a leaf again replaces its direction.
    ///
    /// # Errors
    /// Code 3 for a missing component, a zero or oblique direction, or a non-leaf.
    pub fn set_manual_explode_direction(
        &mut self,
        view: &dyn AssemblyView,
        component: Option<&OccurrencePath>,
        direction: Vector3,
    ) -> ApiResult<bool> {
        let Some(component) = component else {
            return Err(ApiError::bad_call("the component is missing"));
        };
        let Some(d) = axis_direction(direction) else {
            return Err(ApiError::bad_call(
                "the direction must be along the X, Y or Z axis",
            ));
        };
        let below = component.0.len() > self.component.0.len()
            && component.0.starts_with(&self.component.0);
        if !below || !view.resolves(component) || !view.children(component).is_empty() {
            return Err(ApiError::bad_call(
                "the component is not a leaf of the exploded assembly",
            ));
        }
        self.directions.insert(component.clone(), d);
        Ok(true)
    }

    /// `getManualExplodeDirection(component)`: the stored (normalised) direction, `None`
    /// when none was set.
    ///
    /// # Errors
    /// Code 3 for a missing component.
    pub fn manual_explode_direction(
        &self,
        component: Option<&OccurrencePath>,
    ) -> ApiResult<Option<Vector3>> {
        let Some(component) = component else {
            return Err(ApiError::bad_call("the component is missing"));
        };
        Ok(self.directions.get(component).copied())
    }
}

/// Normalises `v` and snaps it to the axis it lies within [`AXIS_TOLERANCE`] of.
fn axis_direction(v: Vector3) -> Option<Vector3> {
    let len = v.length();
    if !(len > 0.0) || !len.is_finite() {
        return None;
    }
    let n = v / len;
    [Vector3::X, Vector3::Y, Vector3::Z]
        .into_iter()
        .flat_map(|a| [a, -a])
        .find(|a| (n - *a).length() <= AXIS_TOLERANCE)
        .map(|_| n)
}

/// The explode vector of every leaf of one direction group (before the scale), in input
/// order, with the projection value `p` of each leaf. `None` when a leaf has no geometry.
#[must_use]
pub fn explode_vectors(
    view: &dyn AssemblyView,
    direction: Vector3,
    leaves: &[OccurrencePath],
) -> Option<Vec<(Vector3, f64)>> {
    let d = direction.try_normalized()?;
    let mut ps = Vec::with_capacity(leaves.len());
    let mut span_max: f64 = 0.0;
    for leaf in leaves {
        let block = view.bounding_block(leaf)?;
        let p = d.dot(block.center().as_vector());
        let proj: Vec<f64> = block
            .corners()
            .iter()
            .map(|c| d.dot(c.as_vector()))
            .collect();
        let lo = proj.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = proj.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        span_max = span_max.max(hi - lo);
        ps.push(p);
    }
    let pmin = ps.iter().copied().fold(f64::INFINITY, f64::min);
    let pmax = ps.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    Some(
        ps.iter()
            .map(|&p| {
                let v = if pmax - pmin <= SPREAD_TOLERANCE {
                    d * span_max
                } else {
                    d * (span_max * (p - pmin) / (pmax - pmin))
                };
                (v, p)
            })
            .collect(),
    )
}

/// The one-second window of an explode: the scratch zone `[−1, 0]` when the current time is
/// zero; otherwise from the current time when a move or rotation action that has begun by
/// then ends after 0, else from 0.
#[must_use]
pub fn explode_window(actions: &[Action], current: f64) -> (f64, f64) {
    if current.abs() <= ZERO_TIME_TOLERANCE {
        return (-1.0, 0.0);
    }
    let qualifies = actions.iter().any(|a| {
        a.start <= current
            && matches!(
                a.action_type(),
                AnimationActionType::Move | AnimationActionType::Rotation
            )
            && a.end > 0.0
    });
    let start = if qualifies { current } else { 0.0 };
    (start, start + 1.0)
}

impl AnimationManager {
    /// `Storyboard.manualExplode(input)`: creates one move action per exploded leaf and
    /// returns them.
    ///
    /// # Errors
    /// Code 3 when no direction is set, the scale is not positive, or there is no user
    /// interface; code 2 when a leaf has no geometry.
    pub fn manual_explode(
        &mut self,
        id: &str,
        view: &dyn AssemblyView,
        input: &AnimationExplodeInput,
    ) -> ApiResult<Vec<ActionId>> {
        if input.directions.is_empty() {
            return Err(ApiError::bad_call("no explode direction was set"));
        }
        if !(input.explosion_scale > 0.0) {
            return Err(ApiError::bad_call("the explosion scale must be positive"));
        }
        if !self.has_ui() {
            return Err(ApiError::bad_call("the explode utility is not available"));
        }
        let sb = self.storyboard(id)?;
        let window = explode_window(sb.all_actions(), sb.playhead());

        // Group leaves by direction, in first-seen order.
        let mut groups: Vec<(Vector3, Vec<OccurrencePath>)> = Vec::new();
        for (leaf, d) in &input.directions {
            match groups.iter_mut().find(|(g, _)| g.is_equal_to(*d)) {
                Some((_, v)) => v.push(leaf.clone()),
                None => groups.push((*d, vec![leaf.clone()])),
            }
        }
        let mut moves: Vec<(OccurrencePath, Vector3, f64)> = Vec::new();
        for (d, leaves) in &groups {
            let vectors = explode_vectors(view, *d, leaves)
                .ok_or_else(|| ApiError::internal("the explode vectors could not be computed"))?;
            for (leaf, (v, p)) in leaves.iter().zip(vectors) {
                moves.push((leaf.clone(), v * input.explosion_scale, p));
            }
        }
        let n = moves.len();
        let mut slices: Vec<(OccurrencePath, Vector3, f64, f64)> = Vec::with_capacity(n);
        match input.explosion_type {
            ExplosionType::OneStep => {
                for (leaf, v, _) in moves {
                    slices.push((leaf, v, window.0, window.1));
                }
            }
            ExplosionType::Sequential => {
                // The reference sort, descending: up to 32 leaves, equal projections keep the
                // grouped path order.
                crate::sort::sort_by(&mut moves, |a, b| a.2 > b.2);
                let step = 1.0 / n as f64;
                for (i, (leaf, v, _)) in moves.into_iter().enumerate() {
                    let s = window.0 + i as f64 * step;
                    let e = window.0 + (i + 1) as f64 * step;
                    slices.push((leaf, v, s, e));
                }
            }
        }
        let mut out = Vec::with_capacity(slices.len());
        for (leaf, v, s, e) in slices {
            let aid = self.alloc_action();
            let actor = ActorKey::Component(leaf);
            let sb = self.storyboard_mut(id)?;
            sb.add_action(Action {
                id: aid,
                actor: actor.clone(),
                payload: ActionPayload::Move { translation: v },
                start: s,
                end: e,
                instant: false,
                enabled: true,
            });
            sb.trails.insert(actor, input.trails);
            out.push(aid);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::animation::manager::tests::{TestUi, UiLog};
    use crate::host::{BoundingBlock, StaticAssembly, StaticOccurrence};
    use cw_math::{Matrix4, Point3};
    use std::cell::RefCell;
    use std::rc::Rc;

    fn stack() -> (StaticAssembly, OccurrencePath, Vec<OccurrencePath>) {
        let mut a = StaticAssembly::new("root");
        let asm = a
            .add(
                &OccurrencePath::root(),
                1,
                StaticOccurrence {
                    name: "asm:1".into(),
                    transform: Matrix4::IDENTITY,
                    visible: true,
                    block: None,
                },
            )
            .unwrap();
        let mut leaves = Vec::new();
        for (i, z) in [0.0, 2.0, 4.0].into_iter().enumerate() {
            leaves.push(
                a.add(
                    &asm,
                    10 + i as u64,
                    StaticOccurrence {
                        name: format!("plate:{i}"),
                        transform: Matrix4::IDENTITY,
                        visible: true,
                        block: Some(BoundingBlock::axis_aligned(
                            Point3::new(0.0, 0.0, z),
                            Point3::new(10.0, 10.0, z + 1.0),
                        )),
                    },
                )
                .unwrap(),
            );
        }
        (a, asm, leaves)
    }

    #[test]
    fn input_defaults_and_validation() {
        let (a, asm, leaves) = stack();
        let mut i = AnimationExplodeInput::new(&a, Some(&asm)).unwrap();
        assert!(i.is_explode_all_levels());
        assert_eq!(i.explosion_type(), ExplosionType::OneStep);
        assert_eq!(i.explosion_scale(), 1.0);
        assert!(i.set_explosion_type(2).is_err());
        assert!(i.set_explosion_scale(4.0).is_ok());
        assert!(i.set_explosion_scale(4.0001).is_err());
        assert!(i.set_explosion_scale(f64::NAN).is_err());
        assert_eq!(i.explosion_scale(), 4.0);
        i.set_explosion_scale(0.0).unwrap();
        assert!(
            i.set_manual_explode_direction(&a, Some(&leaves[0]), Vector3::new(0.0, 0.0, -5.0))
                .is_ok()
        );
        assert_eq!(
            i.manual_explode_direction(Some(&leaves[0])).unwrap(),
            Some(-Vector3::Z)
        );
        assert!(
            i.set_manual_explode_direction(&a, Some(&leaves[1]), Vector3::new(1.0, 1.0, 0.0))
                .is_err()
        );
        assert!(
            i.set_manual_explode_direction(&a, Some(&leaves[1]), Vector3::ZERO)
                .is_err()
        );
        assert!(
            i.set_manual_explode_direction(&a, Some(&asm), Vector3::Z)
                .is_err()
        );
        assert!(
            i.manual_explode_direction(Some(&leaves[2]))
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn vectors_scale_with_projection() {
        let (a, _, leaves) = stack();
        let v = explode_vectors(&a, Vector3::Z, &leaves).unwrap();
        // Centres at z = 0.5, 2.5, 4.5; spans 1; the lowest stays, the highest moves by 1.
        assert_eq!(v[0].0, Vector3::ZERO);
        assert!((v[1].0.z - 0.5).abs() < 1e-12);
        assert!((v[2].0.z - 1.0).abs() < 1e-12);
        // Along X all centres coincide: everyone moves by the full span 10.
        let vx = explode_vectors(&a, Vector3::X, &leaves).unwrap();
        assert!(vx.iter().all(|(v, _)| (v.x - 10.0).abs() < 1e-12));
    }

    #[test]
    fn explode_creates_moves_in_the_right_windows() {
        let (a, asm, leaves) = stack();
        let mut m = AnimationManager::new();
        let id = m.item(0).unwrap().id().to_owned();
        let mut i = AnimationExplodeInput::new(&a, Some(&asm)).unwrap();
        assert!(m.manual_explode(&id, &a, &i).is_err());
        for l in &leaves {
            i.set_manual_explode_direction(&a, Some(l), Vector3::Z)
                .unwrap();
        }
        // Headless: refused.
        assert_eq!(m.manual_explode(&id, &a, &i).unwrap_err().code_value(), 3);
        m.set_playback_host(Some(Box::new(TestUi(Rc::new(RefCell::new(
            UiLog::default(),
        ))))));
        i.set_explosion_scale(2.0).unwrap();
        let ids = m.manual_explode(&id, &a, &i).unwrap();
        assert_eq!(ids.len(), 3);
        let sb = m.storyboard(&id).unwrap();
        for aid in &ids {
            let act = sb.action(*aid).unwrap();
            assert_eq!((act.start(), act.end()), (-1.0, 0.0));
        }
        // Sequential at a non-zero playhead with no prior moves: window [0, 1], farthest
        // leaf first.
        m.set_playhead(&id, 3.0).unwrap();
        i.set_explosion_type(1).unwrap();
        let seq = m.manual_explode(&id, &a, &i).unwrap();
        let sb = m.storyboard(&id).unwrap();
        let first = sb.action(seq[0]).unwrap();
        assert_eq!(first.start(), 0.0);
        assert_eq!(first.actor(), &ActorKey::Component(leaves[2].clone()));
        let last = sb.action(seq[2]).unwrap();
        assert!((last.end() - 1.0).abs() < 1e-12);
    }

    #[test]
    fn window_rules() {
        assert_eq!(explode_window(&[], 0.0), (-1.0, 0.0));
        assert_eq!(explode_window(&[], 2.0), (0.0, 1.0));
        let a = Action {
            id: ActionId(1),
            actor: ActorKey::Camera,
            payload: ActionPayload::Move {
                translation: Vector3::X,
            },
            start: 0.0,
            end: 1.0,
            instant: false,
            enabled: true,
        };
        assert_eq!(explode_window(std::slice::from_ref(&a), 2.0), (2.0, 3.0));
        let mut scratch = a;
        scratch.start = -1.0;
        scratch.end = 0.0;
        assert_eq!(explode_window(&[scratch], 2.0), (0.0, 1.0));
    }

    #[test]
    fn sequential_ties_keep_the_path_order() {
        // Leaves with equal projections keep the order of the direction map (occurrence path
        // order, grouped by direction in first-seen order).
        let mut a = StaticAssembly::new("root");
        let occ = |block| StaticOccurrence {
            name: "p".into(),
            transform: Matrix4::IDENTITY,
            visible: true,
            block,
        };
        let asm = a.add(&OccurrencePath::root(), 1, occ(None)).unwrap();
        let leaves: Vec<_> = [0.0, 20.0]
            .into_iter()
            .enumerate()
            .map(|(i, x)| {
                let b = BoundingBlock::axis_aligned(
                    Point3::new(x, 0.0, 0.0),
                    Point3::new(x + 1.0, 1.0, 1.0),
                );
                a.add(&asm, 10 + i as u64, occ(Some(b))).unwrap()
            })
            .collect();
        let mut m = AnimationManager::new();
        m.set_playback_host(Some(Box::new(TestUi(Rc::new(RefCell::new(
            UiLog::default(),
        ))))));
        let id = m.item(0).unwrap().id().to_owned();
        let mut i = AnimationExplodeInput::new(&a, Some(&asm)).unwrap();
        for l in &leaves {
            i.set_manual_explode_direction(&a, Some(l), Vector3::Z)
                .unwrap();
        }
        i.set_explosion_type(1).unwrap();
        let ids = m.manual_explode(&id, &a, &i).unwrap();
        let sb = m.storyboard(&id).unwrap();
        assert_eq!(
            sb.action(ids[0]).unwrap().actor(),
            &ActorKey::Component(leaves[0].clone())
        );
    }
}
