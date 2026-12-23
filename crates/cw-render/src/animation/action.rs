//! Animation actions: what they carry and how their times may change.
//!
//! Times are seconds. The time members do not enforce a minimum action length on creation;
//! the individual `start` / `end` / `duration` setters clamp silently to a 0.1 s minimum,
//! `setDurationTransition` sets both times exactly. Every rule is a pure function here so the
//! storyboard and tests share one implementation.

use cw_math::{Matrix4, Point3, Vector3};

use crate::enums::AnimationActionType;
use crate::error::{ApiError, ApiResult, require_non_negative};
use crate::host::OccurrencePath;

/// The minimum length the `start` / `end` / `duration` setters keep.
pub const MIN_ACTION_LENGTH: f64 = 0.1;

/// Stable id of an action within its animation data.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ActionId(pub(crate) u64);

impl ActionId {
    /// The raw id.
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0
    }
}

/// What an actor is.
#[derive(Clone, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ActorKey {
    /// An animation component (an occurrence path; the root is the top component).
    Component(OccurrencePath),
    /// The camera (view actions).
    Camera,
    /// An annotation. Annotation actors are listed with the other actors; their actions have
    /// no API object and are left out of the API action list.
    Annotation(u64),
}

/// A camera pose carried by a view action.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraPose {
    /// Eye point (cm).
    pub eye: Point3,
    /// Target point (cm).
    pub target: Point3,
    /// Up vector.
    pub up: Vector3,
}

/// The payload of an action.
#[derive(Clone, Debug, PartialEq)]
pub enum ActionPayload {
    /// A move: a pure translation (cm).
    Move {
        /// The translation.
        translation: Vector3,
    },
    /// A rotation (or any transform) matrix, stored exactly as supplied.
    Rotation {
        /// The matrix.
        matrix: Matrix4,
    },
    /// A visibility change.
    Visibility {
        /// The visibility the action sets.
        visible: bool,
    },
    /// A camera move.
    View {
        /// The camera pose at the end of the action.
        camera: CameraPose,
    },
}

/// One action of a storyboard.
#[derive(Clone, Debug, PartialEq)]
pub struct Action {
    pub(crate) id: ActionId,
    pub(crate) actor: ActorKey,
    pub(crate) payload: ActionPayload,
    pub(crate) start: f64,
    pub(crate) end: f64,
    pub(crate) instant: bool,
    pub(crate) enabled: bool,
}

impl Action {
    /// The id.
    #[must_use]
    pub const fn id(&self) -> ActionId {
        self.id
    }

    /// The actor the action animates.
    #[must_use]
    pub const fn actor(&self) -> &ActorKey {
        &self.actor
    }

    /// The payload.
    #[must_use]
    pub const fn payload(&self) -> &ActionPayload {
        &self.payload
    }

    /// Start time (s).
    #[must_use]
    pub const fn start(&self) -> f64 {
        self.start
    }

    /// End time (s).
    #[must_use]
    pub const fn end(&self) -> f64 {
        self.end
    }

    /// `end − start`.
    #[must_use]
    pub fn duration(&self) -> f64 {
        self.end - self.start
    }

    /// Whether the action happens at one instant (visibility actions only).
    #[must_use]
    pub const fn is_instant(&self) -> bool {
        self.instant
    }

    /// The API action type.
    #[must_use]
    pub const fn action_type(&self) -> AnimationActionType {
        match self.payload {
            ActionPayload::Move { .. } => AnimationActionType::Move,
            ActionPayload::Rotation { .. } => AnimationActionType::Rotation,
            ActionPayload::Visibility { .. } => AnimationActionType::Visibility,
            ActionPayload::View { .. } => AnimationActionType::View,
        }
    }

    /// Whether the action changes the actor's transform.
    #[must_use]
    pub const fn is_transform(&self) -> bool {
        matches!(
            self.payload,
            ActionPayload::Move { .. } | ActionPayload::Rotation { .. }
        )
    }

    /// The transform the action contributes once complete: a move contributes its
    /// translation, a rotation its matrix; other kinds the identity.
    #[must_use]
    pub fn final_transform(&self) -> Matrix4 {
        match &self.payload {
            ActionPayload::Move { translation } => Matrix4::from_translation(*translation),
            ActionPayload::Rotation { matrix } => *matrix,
            _ => Matrix4::IDENTITY,
        }
    }
}

/// Converts an instant action to a duration action before a time change: it keeps its
/// times and stops being instant.
fn make_duration(action: &mut Action) {
    action.instant = false;
}

/// `AnimationAction.end = e`: `e < start` fails (code 3). Otherwise the end becomes
/// `max(start + 0.1, currentEnd + (e − currentEnd))` — a silent clamp to the minimum length.
///
/// # Errors
/// Code 3 for `e < start` (and for NaN, which compares false).
pub fn set_end(action: &mut Action, e: f64) -> ApiResult<()> {
    if !(e >= action.start) {
        return Err(ApiError::bad_call(
            "the end time must not be before the start time",
        ));
    }
    make_duration(action);
    let delta = e - action.end;
    action.end = (action.start + MIN_ACTION_LENGTH).max(action.end + delta);
    Ok(())
}

/// `AnimationAction.start = s`: negative fails (code 3). The end stays fixed and the start
/// becomes `min(currentStart + (s − currentStart), end − 0.1)`, stored as is — so an action
/// that ends before 0.1 s gets a negative start.
///
/// # Errors
/// Code 3 for a negative or NaN start.
pub fn set_start(action: &mut Action, s: f64) -> ApiResult<()> {
    require_non_negative(s, "the start time")?;
    make_duration(action);
    let delta = s - action.start;
    action.start = (action.start + delta).min(action.end - MIN_ACTION_LENGTH);
    Ok(())
}

/// `AnimationAction.duration = d`: negative fails (code 3); otherwise exactly
/// `end = start + d` with the end setter's clamp.
///
/// # Errors
/// Code 3 for a negative or NaN duration.
pub fn set_duration(action: &mut Action, d: f64) -> ApiResult<()> {
    require_non_negative(d, "the duration")?;
    let e = action.start + d;
    set_end(action, e)
}

/// `AnimationAction.moveTo(p)`: negative fails (code 3); the action is shifted so it starts
/// at `p`, the shift clamped so the start does not go below 0, the duration kept.
///
/// # Errors
/// Code 3 for a negative or NaN position.
pub fn move_to(action: &mut Action, p: f64) -> ApiResult<()> {
    require_non_negative(p, "the position")?;
    let delta = (p - action.start).max(-action.start);
    action.start += delta;
    action.end += delta;
    Ok(())
}

/// `setDurationTransition(s, e)`: `s < 0` or `e < s` fails (code 3); both times are set
/// exactly (no clamp, zero length allowed) and an instant action stays instant.
///
/// # Errors
/// Code 3 for invalid times.
pub fn set_duration_transition(action: &mut Action, s: f64, e: f64) -> ApiResult<()> {
    require_non_negative(s, "the start time")?;
    if !(e >= s) {
        return Err(ApiError::bad_call(
            "the end time must not be before the start time",
        ));
    }
    action.start = s;
    action.end = e;
    Ok(())
}

/// `AnimationVisibilityAction.setTransition(isInstant, start, end = −1)`: `start < 0` fails;
/// instant ignores `end` and makes the action instant at `start`; a duration transition
/// needs `end ≥ start` (so the default −1 fails) and sets both exactly.
///
/// # Errors
/// Code 3 for invalid times or a non-visibility action.
pub fn set_visibility_transition(
    action: &mut Action,
    is_instant: bool,
    start: f64,
    end: f64,
) -> ApiResult<()> {
    if !matches!(action.payload, ActionPayload::Visibility { .. }) {
        return Err(ApiError::bad_call("not a visibility action"));
    }
    require_non_negative(start, "the start time")?;
    if is_instant {
        action.instant = true;
        action.start = start;
        action.end = start;
        return Ok(());
    }
    if !(end >= start) {
        return Err(ApiError::bad_call(
            "the end time must not be before the start time",
        ));
    }
    action.instant = false;
    action.start = start;
    action.end = end;
    Ok(())
}

/// `AnimationViewAction.setTransition(isInstant, start, end = −1)`: view actions cannot be
/// instant (code 3), `start < 0` and `end < start` fail, otherwise both times are set.
///
/// # Errors
/// Code 3 as described.
pub fn set_view_transition(
    action: &mut Action,
    is_instant: bool,
    start: f64,
    end: f64,
) -> ApiResult<()> {
    if !matches!(action.payload, ActionPayload::View { .. }) {
        return Err(ApiError::bad_call("not a view action"));
    }
    require_non_negative(start, "the start time")?;
    if is_instant {
        return Err(ApiError::bad_call("a view action cannot be instant"));
    }
    if !(end >= start) {
        return Err(ApiError::bad_call(
            "the end time must not be before the start time",
        ));
    }
    action.start = start;
    action.end = end;
    Ok(())
}

/// Checks a `rotation` assignment on an existing action: the matrix must be orthonormal
/// with no scale or mirror.
///
/// # Errors
/// Code 3 when the 3×3 block is not a proper rotation within `1e-9`.
pub fn check_proper_rotation(m: &Matrix4) -> ApiResult<()> {
    let cols: [Vector3; 3] =
        core::array::from_fn(|c| Vector3::new(m.m[0][c], m.m[1][c], m.m[2][c]));
    let tol = 1e-9;
    let unit = cols.iter().all(|c| (c.length() - 1.0).abs() <= tol);
    let ortho = cols[0].dot(cols[1]).abs() <= tol
        && cols[1].dot(cols[2]).abs() <= tol
        && cols[0].dot(cols[2]).abs() <= tol;
    let proper = cols[0].cross(cols[1]).dot(cols[2]) > 0.0;
    if unit && ortho && proper {
        Ok(())
    } else {
        Err(ApiError::bad_call(
            "the rotation must be orthonormal without scale or mirror",
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn act(start: f64, end: f64) -> Action {
        Action {
            id: ActionId(1),
            actor: ActorKey::Camera,
            payload: ActionPayload::Move {
                translation: Vector3::X,
            },
            start,
            end,
            instant: false,
            enabled: true,
        }
    }

    #[test]
    fn end_setter_clamps_to_minimum_length() {
        let mut a = act(1.0, 3.0);
        set_end(&mut a, 1.05).unwrap();
        assert!((a.end - 1.1).abs() < 1e-15);
        set_end(&mut a, 5.0).unwrap();
        assert_eq!(a.end, 5.0);
        assert_eq!(set_end(&mut a, 0.5).unwrap_err().code_value(), 3);
        assert!(set_end(&mut a, f64::NAN).is_err());
    }

    #[test]
    fn start_setter_keeps_end_and_may_go_negative() {
        let mut a = act(1.0, 3.0);
        set_start(&mut a, 2.95).unwrap();
        assert!((a.start - 2.9).abs() < 1e-12);
        assert_eq!(a.end, 3.0);
        // An action ending before 0.1 s: a valid start gives a negative stored start.
        let mut b = act(0.0, 0.05);
        set_start(&mut b, 0.0).unwrap();
        assert!(b.start < 0.0);
        assert!((b.start + 0.05).abs() < 1e-12);
        assert!(set_start(&mut b, -0.1).is_err());
    }

    #[test]
    fn duration_and_move() {
        let mut a = act(2.0, 3.0);
        set_duration(&mut a, 0.0).unwrap();
        assert!((a.end - 2.1).abs() < 1e-12);
        move_to(&mut a, 0.0).unwrap();
        assert_eq!(a.start, 0.0);
        assert!((a.duration() - 0.1).abs() < 1e-12);
        assert!(move_to(&mut a, -1.0).is_err());
    }

    #[test]
    fn duration_transition_is_exact() {
        let mut a = act(2.0, 3.0);
        set_duration_transition(&mut a, 4.0, 4.0).unwrap();
        assert_eq!((a.start, a.end), (4.0, 4.0));
        assert!(set_duration_transition(&mut a, 4.0, 3.0).is_err());
        assert!(set_duration_transition(&mut a, -0.5, 3.0).is_err());
    }

    #[test]
    fn instant_becomes_duration_on_time_change() {
        let mut a = act(1.0, 1.0);
        a.payload = ActionPayload::Visibility { visible: false };
        a.instant = true;
        set_end(&mut a, 2.0).unwrap();
        assert!(!a.instant);
        set_duration_transition(&mut a, 0.5, 0.5).unwrap();
        assert!(!a.instant);
    }

    #[test]
    fn visibility_transition_rules() {
        let mut a = act(1.0, 2.0);
        a.payload = ActionPayload::Visibility { visible: true };
        assert!(set_visibility_transition(&mut a, false, 1.0, -1.0).is_err());
        set_visibility_transition(&mut a, true, 3.0, -1.0).unwrap();
        assert!(a.instant);
        assert_eq!((a.start, a.end), (3.0, 3.0));
        set_visibility_transition(&mut a, false, 1.0, 2.0).unwrap();
        assert!(!a.instant);
    }

    #[test]
    fn view_transition_cannot_be_instant() {
        let mut a = act(1.0, 2.0);
        a.payload = ActionPayload::View {
            camera: CameraPose {
                eye: Point3::new(0.0, 0.0, 10.0),
                target: Point3::ORIGIN,
                up: Vector3::Y,
            },
        };
        assert!(set_view_transition(&mut a, true, 1.0, 2.0).is_err());
        set_view_transition(&mut a, false, 0.0, 5.0).unwrap();
        assert_eq!((a.start, a.end), (0.0, 5.0));
    }

    #[test]
    fn rotation_assignment_needs_proper_rotation() {
        let r = Matrix4::rotation_about_unit_axis(0.3, Vector3::Z);
        assert!(check_proper_rotation(&r).is_ok());
        let mut s = r;
        s.m[0][0] *= 2.0;
        assert!(check_proper_rotation(&s).is_err());
        let mut mirror = Matrix4::IDENTITY;
        mirror.m[2][2] = -1.0;
        assert!(check_proper_rotation(&mirror).is_err());
    }
}
