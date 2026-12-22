//! §5 Sheet-metal rule overrides: the four override objects (bend radius, bend relief,
//! two-bend corner, three-bend corner).
//!
//! An override is **never null** when the owning type supports it (§5); `isOverridden` says
//! whether it is active. `isTemporary` (§1.6) is true on the override of an input before
//! `add` and false on the override a created feature hands out.
//!
//! **Input overrides** hold their own state:
//! - `setOverride` checks that the values the chosen shape needs are present (code 3
//!   otherwise), then turns the override on and stores **exactly** the values given, nulls
//!   included, so a value left out is erased;
//! - the shape and placement setters store unconditionally and return true; they never
//!   touch the values;
//! - the `xxxValue` getters return the stored value whatever the shape and whether the
//!   override is on, so a Square → Tear → Square switch keeps the size readable throughout;
//! - the `xxxValue` setters store the value and return true. A null is accepted and clears
//!   the value, except for `bendRadiusValue`, which refuses a null (code 3) and also turns
//!   the bend-radius override on. The other setters leave the active flag alone;
//! - `clearOverride` turns the override off and restores the defaults: a bend relief goes
//!   back to Tear without values, a two-bend corner to Tear at Intersection without a size,
//!   a three-bend corner to NoReplacement without a radius. A bend radius keeps its radius.
//!
//! **Feature overrides** (`isTemporary` false) are live views of the feature they belong to:
//! - the feature-side getters (`bendRadius`, `width`, `depth`, `remnant`, `size`,
//!   `radius`) answer only while the override is on and its shape uses the value;
//! - the `xxxValue` setters are refused with code 3 and the `xxxValue` getters read null;
//! - `setOverride` and `clearOverride` edit the feature (the edit needs the roll-back);
//! - the shape and placement setters return true and do nothing while the override is off;
//!   while it is on they edit the feature and return the edit's result.
//!
//! §5.6 support matrix: the owning feature types decide which overrides they expose. The
//! not-supported cases fail with code 3:
//! - base flange: no rule overrides at all;
//! - hem bend radius on Rolled/Rope/Teardrop: those hems define their curl with their own
//!   radius;
//! - hem corner reliefs: corner relief does not apply to hem geometry.

use std::fmt;
use std::rc::Rc;

use cw_features::ValueInput;

use crate::enums::{
    BendReliefShapes, ThreeBendReliefShapes, TwoBendCornerOverridePlacements, TwoBendReliefShapes,
};
use crate::error::SheetMetalError;
use crate::parameters::{
    Display, Quantity, SheetMetalParameter, Slot, parameter_number,
};
use crate::timeline::Timeline;
use crate::value::api;

/// The refusals of the `*Value` setters on a created feature's override (code 3).
const BEND_RADIUS_VALUE_MSG: &str =
    "bendRadiusValue is set on an input's override only, not on a created feature's";
const WIDTH_VALUE_MSG: &str =
    "widthValue is set on an input's override only, not on a created feature's";
const DEPTH_VALUE_MSG: &str =
    "depthValue is set on an input's override only, not on a created feature's";
const REMNANT_VALUE_MSG: &str =
    "remnantValue is set on an input's override only, not on a created feature's";
const SIZE_VALUE_MSG: &str =
    "sizeValue is set on an input's override only, not on a created feature's";
const RADIUS_VALUE_MSG: &str =
    "radiusValue is set on an input's override only, not on a created feature's";

/// A missing value the override's shape needs (code 3).
const BEND_RADIUS_NEEDED_MSG: &str = "a bend radius override needs its radius";
const RELIEF_VALUES_NEEDED_MSG: &str =
    "a straight or round bend relief override needs its width, depth and remnant";
const TWO_BEND_SIZE_NEEDED_MSG: &str = "a round or square corner relief override needs its size";
const THREE_BEND_RADIUS_NEEDED_MSG: &str =
    "a round-with-radius corner relief override needs its radius";

/// How a feature-side override applies a change to its feature, as a feature edit.
type HostWrite<T> = dyn Fn(&mut dyn FnMut(&mut T)) -> Result<(), SheetMetalError>;

/// The link between a feature-side override and the feature it belongs to: `read` gives
/// the feature's current override, `write` applies a change to it as a feature edit, and
/// `timeline` is the design that holds the feature's parameters.
pub(crate) struct OverrideHost<T> {
    timeline: Timeline,
    read: Rc<dyn Fn() -> T>,
    write: Rc<HostWrite<T>>,
}

impl<T> Clone for OverrideHost<T> {
    fn clone(&self) -> Self {
        Self {
            timeline: self.timeline.clone(),
            read: Rc::clone(&self.read),
            write: Rc::clone(&self.write),
        }
    }
}

impl<T> fmt::Debug for OverrideHost<T> {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("OverrideHost")
    }
}

impl<T> OverrideHost<T> {
    pub(crate) fn new(
        timeline: Timeline,
        read: impl Fn() -> T + 'static,
        write: impl Fn(&mut dyn FnMut(&mut T)) -> Result<(), SheetMetalError> + 'static,
    ) -> Self {
        Self {
            timeline,
            read: Rc::new(read),
            write: Rc::new(write),
        }
    }

    /// The feature parameter a value of the feature's override names.
    fn parameter(&self, value: Option<ValueInput>) -> Option<SheetMetalParameter> {
        let Some(ValueInput::Expression(name)) = value else {
            return None;
        };
        let number = parameter_number(&name)?;
        Some(SheetMetalParameter::new(self.timeline.clone(), number))
    }
}

/// The slot of one override length that a parameter holds.
fn length_slot<'a>(
    role: &'static str,
    rank: &mut u32,
    value: &'a mut Option<ValueInput>,
) -> Option<Slot<'a>> {
    let value = value.as_mut()?;
    let slot = Slot {
        role,
        ordinal: 0,
        quantity: Quantity::Length,
        display: Display::Millimetres,
        rank: Some(*rank),
        value,
    };
    *rank += 1;
    Some(slot)
}

/// The owner's check that an override may be turned on (§5.6).
#[derive(Clone)]
pub(crate) struct SupportCheck(Rc<dyn Fn() -> Result<(), SheetMetalError>>);

impl fmt::Debug for SupportCheck {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str("SupportCheck")
    }
}

/// The owner's support check, for the override types whose owner can refuse turning
/// them on through a check that reads live feature state.
macro_rules! override_support {
    ($ty:ident) => {
        impl $ty {
            /// Sets the owner's support check that `setOverride` runs: `check` fails with
            /// the refusal (code 3) when the owner does not support turning this override on.
            #[must_use]
            pub(crate) fn with_support(
                mut self,
                check: impl Fn() -> Result<(), SheetMetalError> + 'static,
            ) -> Self {
                self.support = Some(SupportCheck(Rc::new(check)));
                self
            }
        }
    };
}

/// The shared plumbing of the four override types: the state they store and, for a
/// feature's override, the feature link.
macro_rules! override_common {
    ($ty:ident) => {
        impl $ty {
            /// The created feature's stored copy of this override (§1.6): the same state with
            /// `isTemporary` false and no feature link.
            #[must_use]
            pub(crate) fn materialized(&self) -> Self {
                let mut copy = self.current();
                copy.temporary = false;
                copy.host = None;
                copy.support = None;
                copy
            }

            /// Refuses `setOverride` with `refusal` (code 3), or lifts the refusal with
            /// `None`: the owner's support for this override as plain data.
            pub(crate) fn set_refusal(&mut self, refusal: Option<&'static str>) {
                self.support = refusal.map(|message| {
                    SupportCheck(Rc::new(move || Err(SheetMetalError::BadApi(message))))
                });
            }

            /// The owner's support check, when it has one.
            fn check_support(&self) -> Result<(), SheetMetalError> {
                self.support.as_ref().map_or(Ok(()), |check| (check.0)())
            }

            /// A live view of a feature's override: reads come from the feature, changes go
            /// through `host` as feature edits.
            #[must_use]
            pub(crate) fn hosted(host: OverrideHost<Self>) -> Self {
                let mut view = (host.read)();
                view.temporary = false;
                view.host = Some(host);
                view
            }

            /// The state as it stands now: the feature's for a live view, else this one.
            fn current(&self) -> Self {
                match &self.host {
                    Some(host) => {
                        let mut state = (host.read)();
                        state.host = None;
                        state
                    }
                    None => {
                        let mut state = self.clone();
                        state.host = None;
                        state
                    }
                }
            }

            /// Applies `change`: to this object on an input, to the feature for a live view.
            fn change(&mut self, mut change: impl FnMut(&mut Self)) -> Result<(), SheetMetalError> {
                match self.host.clone() {
                    Some(host) => {
                        (host.write)(&mut |state: &mut Self| change(state))?;
                        let support = self.support.take();
                        *self = Self::hosted(host.clone());
                        self.support = support;
                        Ok(())
                    }
                    None => {
                        change(self);
                        Ok(())
                    }
                }
            }

            /// `isTemporary` (§5.1).
            #[must_use]
            pub const fn is_temporary(&self) -> bool {
                self.temporary
            }

            /// `isOverridden` (§5.1): true when the override is active; when false the
            /// feature uses the rule's value.
            #[must_use]
            pub fn is_overridden(&self) -> bool {
                self.current().overridden
            }
        }
    };
}

/// §5.2 BendRadiusOverride: one length value, no shape.
#[derive(Clone, Debug)]
pub struct BendRadiusOverride {
    temporary: bool,
    overridden: bool,
    radius: Option<ValueInput>,
    host: Option<OverrideHost<Self>>,
    support: Option<SupportCheck>,
}

override_common!(BendRadiusOverride);
override_support!(BendRadiusOverride);

impl BendRadiusOverride {
    /// An override attached to an input object (`isTemporary` true, §1.6).
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            radius: None,
            host: None,
            support: None,
        }
    }

    /// The stored override of a created feature (`isTemporary` false, §1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// `setOverride(radius)` (§5.2): turns the override on with this radius.
    ///
    /// # Errors
    /// Code 3 for a null radius; on a feature, the edit's failure.
    pub fn set_override(&mut self, radius: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        api(|| {
            let radius = radius
                .clone()
                .ok_or(SheetMetalError::BadApi(BEND_RADIUS_NEEDED_MSG))?;
            self.check_support()?;
            self.change(|state| {
                state.radius = Some(radius.clone());
                state.overridden = true;
            })?;
            Ok(true)
        })
    }

    /// `clearOverride` (§5.1): turns the override off; the radius stays stored.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn clear_override(&mut self) -> Result<bool, SheetMetalError> {
        api(|| {
            self.change(|state| state.overridden = false)?;
            Ok(true)
        })
    }

    /// `bendRadiusValue` getter (§5.2, §1.6): the stored radius of an input's override,
    /// whether or not it is on; null on a feature's.
    #[must_use]
    pub fn bend_radius_value(&self) -> Option<ValueInput> {
        if self.temporary {
            self.radius.clone()
        } else {
            None
        }
    }

    /// `bendRadiusValue` setter (§1.6): stores the radius and turns the override on.
    ///
    /// # Errors
    /// Code 3 on a feature's override or for a null radius.
    pub fn set_bend_radius_value(
        &mut self,
        radius: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(BEND_RADIUS_VALUE_MSG));
            }
            let radius = radius
                .clone()
                .ok_or(SheetMetalError::BadApi(BEND_RADIUS_NEEDED_MSG))?;
            self.radius = Some(radius);
            self.overridden = true;
            Ok(true)
        })
    }

    /// `bendRadius` (§5.2): the feature's radius parameter while the override is on; null
    /// on an input.
    #[must_use]
    pub fn bend_radius(&self) -> Option<SheetMetalParameter> {
        let host = self.host.as_ref()?;
        let state = self.current();
        host.parameter(state.overridden.then_some(state.radius).flatten())
    }

    /// The radius the compute uses: an input's stored radius, or a feature's while the
    /// override is on.
    pub(crate) fn stored_radius(&self) -> Option<ValueInput> {
        let state = self.current();
        (self.temporary || state.overridden)
            .then_some(state.radius)
            .flatten()
    }

    /// The values of an active override that parameters hold, in creation order.
    pub(crate) fn slots(&mut self, rank: &mut u32) -> Vec<Slot<'_>> {
        if !self.overridden {
            return Vec::new();
        }
        length_slot("BendRadius", rank, &mut self.radius)
            .into_iter()
            .collect()
    }
}

/// §5.3 BendReliefOverride: shape plus width, depth and remnant. Straight and Round use all
/// three values; Tear uses none.
#[derive(Clone, Debug)]
pub struct BendReliefOverride {
    temporary: bool,
    overridden: bool,
    shape: BendReliefShapes,
    width: Option<ValueInput>,
    depth: Option<ValueInput>,
    remnant: Option<ValueInput>,
    host: Option<OverrideHost<Self>>,
    support: Option<SupportCheck>,
}

override_common!(BendReliefOverride);
override_support!(BendReliefOverride);

impl BendReliefOverride {
    /// An override attached to an input object (§1.6): off, Tear, no values.
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            shape: BendReliefShapes::Tear,
            width: None,
            depth: None,
            remnant: None,
            host: None,
            support: None,
        }
    }

    /// The stored override of a created feature (§1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// `setOverride(shape, width, depth, remnant)` (§5.3): turns the override on with
    /// exactly these values, nulls included.
    ///
    /// # Errors
    /// Code 3 when Straight or Round is missing a value; on a feature, the edit's failure.
    pub fn set_override(
        &mut self,
        shape: BendReliefShapes,
        width: Option<ValueInput>,
        depth: Option<ValueInput>,
        remnant: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if shape != BendReliefShapes::Tear
                && (width.is_none() || depth.is_none() || remnant.is_none())
            {
                return Err(SheetMetalError::BadApi(RELIEF_VALUES_NEEDED_MSG));
            }
            self.check_support()?;
            self.change(|state| {
                state.shape = shape;
                state.width.clone_from(&width);
                state.depth.clone_from(&depth);
                state.remnant.clone_from(&remnant);
                state.overridden = true;
            })?;
            Ok(true)
        })
    }

    /// `clearOverride` (§5.1): off, back to Tear with no values.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn clear_override(&mut self) -> Result<bool, SheetMetalError> {
        api(|| {
            self.change(|state| {
                state.overridden = false;
                state.shape = BendReliefShapes::Tear;
                state.width = None;
                state.depth = None;
                state.remnant = None;
            })?;
            Ok(true)
        })
    }

    /// `shape` getter (§5.3).
    #[must_use]
    pub fn shape(&self) -> BendReliefShapes {
        self.current().shape
    }

    /// `shape` setter (§5.3): an input stores the shape; a feature's override does nothing
    /// while off and edits the feature while on.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn set_shape(&mut self, shape: BendReliefShapes) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary && !self.is_overridden() {
                return Ok(true);
            }
            self.change(|state| state.shape = shape)?;
            Ok(true)
        })
    }

    fn feature_value(
        &self,
        pick: impl Fn(&Self) -> Option<ValueInput>,
    ) -> Option<SheetMetalParameter> {
        let host = self.host.as_ref()?;
        let state = self.current();
        let uses = matches!(
            state.shape,
            BendReliefShapes::Straight | BendReliefShapes::Round
        );
        host.parameter((state.overridden && uses).then(|| pick(&state)).flatten())
    }

    /// A value the compute uses: an input's stored value, or a feature's while the override
    /// is on and its shape uses the value.
    fn stored(&self, pick: impl Fn(&Self) -> Option<ValueInput>) -> Option<ValueInput> {
        let state = self.current();
        let uses = matches!(
            state.shape,
            BendReliefShapes::Straight | BendReliefShapes::Round
        );
        (self.temporary || (state.overridden && uses))
            .then(|| pick(&state))
            .flatten()
    }

    /// The width the compute uses.
    pub(crate) fn stored_width(&self) -> Option<ValueInput> {
        self.stored(|s| s.width.clone())
    }

    /// The depth the compute uses.
    pub(crate) fn stored_depth(&self) -> Option<ValueInput> {
        self.stored(|s| s.depth.clone())
    }

    /// The remnant the compute uses.
    pub(crate) fn stored_remnant(&self) -> Option<ValueInput> {
        self.stored(|s| s.remnant.clone())
    }

    /// The values of an active override that parameters hold, in creation order: width and
    /// depth unless the shape is Tear, then the remnant.
    pub(crate) fn slots(&mut self, rank: &mut u32) -> Vec<Slot<'_>> {
        if !self.overridden {
            return Vec::new();
        }
        let tear = self.shape == BendReliefShapes::Tear;
        let (width, depth) = if tear {
            (None, None)
        } else {
            (
                length_slot("BendWidth", rank, &mut self.width),
                length_slot("BendDepth", rank, &mut self.depth),
            )
        };
        let remnant = length_slot("BendRemnant", rank, &mut self.remnant);
        [width, depth, remnant].into_iter().flatten().collect()
    }

    fn input_value(&self, value: &Option<ValueInput>) -> Option<ValueInput> {
        if self.temporary { value.clone() } else { None }
    }

    fn set_input_value(
        &mut self,
        message: &'static str,
        value: Option<ValueInput>,
        slot: fn(&mut Self) -> &mut Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(message));
            }
            *slot(self) = value.clone();
            Ok(true)
        })
    }

    /// `widthValue` getter (§5.3, §1.6): the stored width of an input's override.
    #[must_use]
    pub fn width_value(&self) -> Option<ValueInput> {
        self.input_value(&self.width)
    }

    /// `widthValue` setter (§1.6): stores the width (null clears it).
    ///
    /// # Errors
    /// Code 3 on a feature's override.
    pub fn set_width_value(&mut self, width: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        self.set_input_value(WIDTH_VALUE_MSG, width, |s| &mut s.width)
    }

    /// `width` (feature side, §5.3).
    #[must_use]
    pub fn width(&self) -> Option<SheetMetalParameter> {
        self.feature_value(|s| s.width.clone())
    }

    /// `depthValue` getter (§5.3).
    #[must_use]
    pub fn depth_value(&self) -> Option<ValueInput> {
        self.input_value(&self.depth)
    }

    /// `depthValue` setter (§1.6): stores the depth (null clears it).
    ///
    /// # Errors
    /// Code 3 on a feature's override.
    pub fn set_depth_value(&mut self, depth: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        self.set_input_value(DEPTH_VALUE_MSG, depth, |s| &mut s.depth)
    }

    /// `depth` (feature side, §5.3).
    #[must_use]
    pub fn depth(&self) -> Option<SheetMetalParameter> {
        self.feature_value(|s| s.depth.clone())
    }

    /// `remnantValue` getter (§5.3).
    #[must_use]
    pub fn remnant_value(&self) -> Option<ValueInput> {
        self.input_value(&self.remnant)
    }

    /// `remnantValue` setter (§1.6): stores the remnant (null clears it).
    ///
    /// # Errors
    /// Code 3 on a feature's override.
    pub fn set_remnant_value(
        &mut self,
        remnant: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        self.set_input_value(REMNANT_VALUE_MSG, remnant, |s| &mut s.remnant)
    }

    /// `remnant` (feature side, §5.3).
    #[must_use]
    pub fn remnant(&self) -> Option<SheetMetalParameter> {
        self.feature_value(|s| s.remnant.clone())
    }
}

/// §5.4 TwoBendCornerOverride: shape, size and placement. Round and Square use size and
/// placement; the other five shapes use neither.
#[derive(Clone, Debug)]
pub struct TwoBendCornerOverride {
    temporary: bool,
    overridden: bool,
    shape: TwoBendReliefShapes,
    size: Option<ValueInput>,
    placement: TwoBendCornerOverridePlacements,
    host: Option<OverrideHost<Self>>,
    support: Option<SupportCheck>,
}

override_common!(TwoBendCornerOverride);
override_support!(TwoBendCornerOverride);

impl TwoBendCornerOverride {
    /// An override attached to an input object (§1.6): off, Tear at Intersection, no size.
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            shape: TwoBendReliefShapes::Tear,
            size: None,
            placement: TwoBendCornerOverridePlacements::Intersection,
            host: None,
            support: None,
        }
    }

    /// The stored override of a created feature (§1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// `setOverride(shape, size, placement)` (§5.4): turns the override on with exactly
    /// these values.
    ///
    /// # Errors
    /// Code 3 when Round or Square has no size; on a feature, the edit's failure.
    pub fn set_override(
        &mut self,
        shape: TwoBendReliefShapes,
        size: Option<ValueInput>,
        placement: TwoBendCornerOverridePlacements,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if matches!(
                shape,
                TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
            ) && size.is_none()
            {
                return Err(SheetMetalError::BadApi(TWO_BEND_SIZE_NEEDED_MSG));
            }
            self.check_support()?;
            self.change(|state| {
                state.shape = shape;
                state.size.clone_from(&size);
                state.placement = placement;
                state.overridden = true;
            })?;
            Ok(true)
        })
    }

    /// `clearOverride` (§5.1): off, back to Tear at Intersection with no size.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn clear_override(&mut self) -> Result<bool, SheetMetalError> {
        api(|| {
            self.change(|state| {
                state.overridden = false;
                state.shape = TwoBendReliefShapes::Tear;
                state.size = None;
                state.placement = TwoBendCornerOverridePlacements::Intersection;
            })?;
            Ok(true)
        })
    }

    /// `shape` getter (§5.4).
    #[must_use]
    pub fn shape(&self) -> TwoBendReliefShapes {
        self.current().shape
    }

    /// `shape` setter (§5.4): as the bend relief's.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn set_shape(&mut self, shape: TwoBendReliefShapes) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary && !self.is_overridden() {
                return Ok(true);
            }
            self.change(|state| state.shape = shape)?;
            Ok(true)
        })
    }

    /// `placement` getter (§5.4): the stored placement, whatever the shape.
    #[must_use]
    pub fn placement(&self) -> TwoBendCornerOverridePlacements {
        self.current().placement
    }

    /// `placement` setter (§5.4): an input stores it; a feature's override does nothing
    /// while off and edits the feature while on, whatever the shape.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn set_placement(
        &mut self,
        placement: TwoBendCornerOverridePlacements,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary && !self.is_overridden() {
                return Ok(true);
            }
            self.change(|state| state.placement = placement)?;
            Ok(true)
        })
    }

    /// `sizeValue` getter (§5.4, §1.6): the stored size of an input's override.
    #[must_use]
    pub fn size_value(&self) -> Option<ValueInput> {
        if self.temporary {
            self.size.clone()
        } else {
            None
        }
    }

    /// `sizeValue` setter (§1.6): stores the size (null clears it).
    ///
    /// # Errors
    /// Code 3 on a feature's override.
    pub fn set_size_value(&mut self, size: Option<ValueInput>) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(SIZE_VALUE_MSG));
            }
            self.size.clone_from(&size);
            Ok(true)
        })
    }

    /// `size` (feature side, §5.4): while on and Round or Square.
    #[must_use]
    pub fn size(&self) -> Option<SheetMetalParameter> {
        let host = self.host.as_ref()?;
        let state = self.current();
        let uses = matches!(
            state.shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        );
        if state.overridden && uses {
            host.parameter(state.size)
        } else {
            None
        }
    }

    /// The size the compute uses: an input's stored size, or a feature's while the override
    /// is on and Round or Square.
    pub(crate) fn stored_size(&self) -> Option<ValueInput> {
        let state = self.current();
        let uses = matches!(
            state.shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        );
        (self.temporary || (state.overridden && uses))
            .then_some(state.size)
            .flatten()
    }

    /// The size of an active round or square override, which a parameter holds.
    pub(crate) fn slots(&mut self, rank: &mut u32) -> Vec<Slot<'_>> {
        let uses = matches!(
            self.shape,
            TwoBendReliefShapes::Round | TwoBendReliefShapes::Square
        );
        if !self.overridden || !uses {
            return Vec::new();
        }
        length_slot("TwoBendReliefSize", rank, &mut self.size)
            .into_iter()
            .collect()
    }
}

/// §5.5 ThreeBendCornerOverride: shape and radius. Only RoundWithRadius uses the radius.
#[derive(Clone, Debug)]
pub struct ThreeBendCornerOverride {
    temporary: bool,
    overridden: bool,
    shape: ThreeBendReliefShapes,
    radius: Option<ValueInput>,
    host: Option<OverrideHost<Self>>,
    support: Option<SupportCheck>,
}

override_common!(ThreeBendCornerOverride);

impl ThreeBendCornerOverride {
    /// An override attached to an input object (§1.6): off, NoReplacement, no radius.
    #[must_use]
    pub fn input() -> Self {
        Self {
            temporary: true,
            overridden: false,
            shape: ThreeBendReliefShapes::NoReplacement,
            radius: None,
            host: None,
            support: None,
        }
    }

    /// The stored override of a created feature (§1.6).
    #[must_use]
    pub fn feature() -> Self {
        Self {
            temporary: false,
            ..Self::input()
        }
    }

    /// `setOverride(shape, radius)` (§5.5): turns the override on with exactly these values.
    ///
    /// # Errors
    /// Code 3 when RoundWithRadius has no radius; on a feature, the edit's failure.
    pub fn set_override(
        &mut self,
        shape: ThreeBendReliefShapes,
        radius: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if shape == ThreeBendReliefShapes::RoundWithRadius && radius.is_none() {
                return Err(SheetMetalError::BadApi(THREE_BEND_RADIUS_NEEDED_MSG));
            }
            self.check_support()?;
            self.change(|state| {
                state.shape = shape;
                state.radius.clone_from(&radius);
                state.overridden = true;
            })?;
            Ok(true)
        })
    }

    /// `clearOverride` (§5.1): off, back to NoReplacement with no radius.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn clear_override(&mut self) -> Result<bool, SheetMetalError> {
        api(|| {
            self.change(|state| {
                state.overridden = false;
                state.shape = ThreeBendReliefShapes::NoReplacement;
                state.radius = None;
            })?;
            Ok(true)
        })
    }

    /// `shape` getter (§5.5).
    #[must_use]
    pub fn shape(&self) -> ThreeBendReliefShapes {
        self.current().shape
    }

    /// `shape` setter (§5.5): as the bend relief's.
    ///
    /// # Errors
    /// On a feature, the edit's failure.
    pub fn set_shape(&mut self, shape: ThreeBendReliefShapes) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary && !self.is_overridden() {
                return Ok(true);
            }
            self.change(|state| state.shape = shape)?;
            Ok(true)
        })
    }

    /// `radiusValue` getter (§5.5, §1.6): the stored radius of an input's override.
    #[must_use]
    pub fn radius_value(&self) -> Option<ValueInput> {
        if self.temporary {
            self.radius.clone()
        } else {
            None
        }
    }

    /// `radiusValue` setter (§1.6): stores the radius (null clears it).
    ///
    /// # Errors
    /// Code 3 on a feature's override.
    pub fn set_radius_value(
        &mut self,
        radius: Option<ValueInput>,
    ) -> Result<bool, SheetMetalError> {
        api(|| {
            if !self.temporary {
                return Err(SheetMetalError::BadApi(RADIUS_VALUE_MSG));
            }
            self.radius.clone_from(&radius);
            Ok(true)
        })
    }

    /// `radius` (feature side, §5.5): while on and RoundWithRadius.
    #[must_use]
    pub fn radius(&self) -> Option<SheetMetalParameter> {
        let host = self.host.as_ref()?;
        let state = self.current();
        if state.overridden && state.shape == ThreeBendReliefShapes::RoundWithRadius {
            host.parameter(state.radius)
        } else {
            None
        }
    }

    /// The radius the compute uses: an input's stored radius, or a feature's while the
    /// override is on and RoundWithRadius.
    pub(crate) fn stored_radius(&self) -> Option<ValueInput> {
        let state = self.current();
        let uses = state.shape == ThreeBendReliefShapes::RoundWithRadius;
        (self.temporary || (state.overridden && uses))
            .then_some(state.radius)
            .flatten()
    }

    /// The radius of an active round-with-radius override, which a parameter holds.
    pub(crate) fn slots(&mut self, rank: &mut u32) -> Vec<Slot<'_>> {
        if !self.overridden || self.shape != ThreeBendReliefShapes::RoundWithRadius {
            return Vec::new();
        }
        length_slot("ThreeBendReliefRadius", rank, &mut self.radius)
            .into_iter()
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::parameters::Numbers;
    use cw_features::FeatureErrorCode;
    use std::cell::RefCell;

    fn real(v: f64) -> Option<ValueInput> {
        Some(ValueInput::Real(v))
    }

    #[test]
    fn input_defaults() {
        let relief = BendReliefOverride::input();
        assert!(relief.is_temporary());
        assert!(!relief.is_overridden());
        assert_eq!(relief.shape(), BendReliefShapes::Tear);
        assert!(relief.width_value().is_none());
        let two = TwoBendCornerOverride::input();
        assert_eq!(two.shape(), TwoBendReliefShapes::Tear);
        assert_eq!(
            two.placement(),
            TwoBendCornerOverridePlacements::Intersection
        );
        assert!(two.size_value().is_none());
        let three = ThreeBendCornerOverride::input();
        assert_eq!(three.shape(), ThreeBendReliefShapes::NoReplacement);
        assert!(three.radius_value().is_none());
    }

    #[test]
    fn set_override_needs_the_shape_values_and_stores_exactly_what_is_given() {
        let mut relief = BendReliefOverride::input();
        let err = relief
            .set_override(BendReliefShapes::Straight, real(0.1), None, real(0.2))
            .unwrap_err();
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
        assert_eq!(err.message(), RELIEF_VALUES_NEEDED_MSG);
        assert_eq!(
            cw_features::get_last_error().message(),
            RELIEF_VALUES_NEEDED_MSG
        );
        assert!(!relief.is_overridden());
        assert!(
            relief
                .set_override(BendReliefShapes::Round, real(0.1), real(0.05), real(0.2))
                .unwrap()
        );
        // Tear with nulls erases the values.
        assert!(
            relief
                .set_override(BendReliefShapes::Tear, None, None, None)
                .unwrap()
        );
        assert!(relief.width_value().is_none());
        relief.set_shape(BendReliefShapes::Straight).unwrap();
        assert!(relief.width_value().is_none());
        let mut radius = BendRadiusOverride::input();
        assert_eq!(
            radius.set_override(None).unwrap_err().message(),
            BEND_RADIUS_NEEDED_MSG
        );
        let mut two = TwoBendCornerOverride::input();
        assert_eq!(
            two.set_override(
                TwoBendReliefShapes::Square,
                None,
                TwoBendCornerOverridePlacements::Vertex
            )
            .unwrap_err()
            .message(),
            TWO_BEND_SIZE_NEEDED_MSG
        );
        let mut three = ThreeBendCornerOverride::input();
        assert_eq!(
            three
                .set_override(ThreeBendReliefShapes::RoundWithRadius, None)
                .unwrap_err()
                .message(),
            THREE_BEND_RADIUS_NEEDED_MSG
        );
        assert!(
            three
                .set_override(ThreeBendReliefShapes::FullRound, None)
                .unwrap()
        );
    }

    #[test]
    fn input_values_survive_shape_changes() {
        // Square → Tear → Square keeps the size and placement readable at every step.
        let mut two = TwoBendCornerOverride::input();
        two.set_override(
            TwoBendReliefShapes::Square,
            real(0.7),
            TwoBendCornerOverridePlacements::Tangent,
        )
        .unwrap();
        for shape in [TwoBendReliefShapes::Tear, TwoBendReliefShapes::Square] {
            assert!(two.set_shape(shape).unwrap());
            assert_eq!(two.size_value(), real(0.7));
            assert_eq!(two.placement(), TwoBendCornerOverridePlacements::Tangent);
        }
        // The placement setter always stores on an input.
        two.set_shape(TwoBendReliefShapes::Tear).unwrap();
        assert!(
            two.set_placement(TwoBendCornerOverridePlacements::Vertex)
                .unwrap()
        );
        assert_eq!(two.placement(), TwoBendCornerOverridePlacements::Vertex);
        // The feature-side getter reads null on an input.
        assert!(two.size().is_none());
        // The compute still reads an input's stored size.
        assert_eq!(two.stored_size(), real(0.7));
    }

    #[test]
    fn value_setters_on_an_input() {
        // widthValue stores without turning the override on; a null clears.
        let mut relief = BendReliefOverride::input();
        assert!(relief.set_width_value(real(0.1)).unwrap());
        assert!(!relief.is_overridden());
        assert_eq!(relief.width_value(), real(0.1));
        assert!(relief.set_width_value(None).unwrap());
        assert!(relief.width_value().is_none());
        // bendRadiusValue turns the override on and refuses a null.
        let mut radius = BendRadiusOverride::input();
        assert!(radius.set_bend_radius_value(real(0.1)).unwrap());
        assert!(radius.is_overridden());
        assert_eq!(
            radius.set_bend_radius_value(None).unwrap_err().message(),
            BEND_RADIUS_NEEDED_MSG
        );
        // The stored radius stays readable after clearOverride.
        radius.clear_override().unwrap();
        assert!(!radius.is_overridden());
        assert_eq!(radius.bend_radius_value(), real(0.1));
        let mut two = TwoBendCornerOverride::input();
        assert!(two.set_size_value(real(0.3)).unwrap());
        assert!(!two.is_overridden());
        let mut three = ThreeBendCornerOverride::input();
        assert!(three.set_radius_value(real(0.3)).unwrap());
        assert_eq!(three.radius_value(), real(0.3));
    }

    #[test]
    fn clear_override_restores_the_defaults() {
        let mut relief = BendReliefOverride::input();
        relief
            .set_override(BendReliefShapes::Round, real(0.1), real(0.05), real(0.2))
            .unwrap();
        relief.clear_override().unwrap();
        assert_eq!(relief.shape(), BendReliefShapes::Tear);
        assert!(relief.width_value().is_none());
        let mut two = TwoBendCornerOverride::input();
        two.set_override(
            TwoBendReliefShapes::Round,
            real(0.4),
            TwoBendCornerOverridePlacements::Vertex,
        )
        .unwrap();
        two.clear_override().unwrap();
        assert_eq!(two.shape(), TwoBendReliefShapes::Tear);
        assert_eq!(
            two.placement(),
            TwoBendCornerOverridePlacements::Intersection
        );
        assert!(two.size_value().is_none());
    }

    #[test]
    fn feature_side_views_edit_the_feature() {
        // A feature's override is a live view: changes reach the stored state through the
        // host, and the shape and placement setters do nothing while the override is off.
        let stored = Rc::new(RefCell::new(TwoBendCornerOverride::feature()));
        let edits = Rc::new(RefCell::new(0));
        let timeline = Timeline::new();
        let host = {
            let read = Rc::clone(&stored);
            let write = Rc::clone(&stored);
            let edits = Rc::clone(&edits);
            let numbers = Rc::new(RefCell::new(Numbers::default()));
            let design = timeline.clone();
            OverrideHost::new(
                timeline.clone(),
                move || read.borrow().clone(),
                move |change| {
                    let mut state = write.borrow_mut();
                    change(&mut state);
                    // The feature keeps the override's values in parameters.
                    let mut rank = 0;
                    numbers
                        .borrow_mut()
                        .reconcile(&design, 0, state.slots(&mut rank));
                    *edits.borrow_mut() += 1;
                    Ok(())
                },
            )
        };
        let mut view = TwoBendCornerOverride::hosted(host);
        assert!(!view.is_temporary());
        assert!(view.set_shape(TwoBendReliefShapes::Round).unwrap());
        assert!(
            view.set_placement(TwoBendCornerOverridePlacements::Vertex)
                .unwrap()
        );
        assert_eq!(*edits.borrow(), 0);
        assert_eq!(view.shape(), TwoBendReliefShapes::Tear);
        view.set_override(
            TwoBendReliefShapes::Square,
            real(0.2),
            TwoBendCornerOverridePlacements::Tangent,
        )
        .unwrap();
        assert_eq!(*edits.borrow(), 1);
        assert!(stored.borrow().is_overridden());
        let size = view.size().unwrap();
        assert_eq!(size.name(), "d1");
        assert_eq!(size.role(), Some("TwoBendReliefSize"));
        assert_eq!(size.expression().as_deref(), Some("2 mm"));
        assert_eq!(size.value(), Some(0.2));
        assert!(view.size_value().is_none());
        // While on, the placement setter edits whatever the shape. A Tear shape uses no
        // size, so its parameter is deleted.
        view.set_shape(TwoBendReliefShapes::Tear).unwrap();
        assert!(view.size().is_none());
        assert!(!size.is_valid());
        view.set_placement(TwoBendCornerOverridePlacements::Vertex)
            .unwrap();
        assert_eq!(
            stored.borrow().placement(),
            TwoBendCornerOverridePlacements::Vertex
        );
        assert_eq!(*edits.borrow(), 3);
        // The *Value setters are refused.
        let err = view.set_size_value(real(0.4)).unwrap_err();
        assert_eq!(err.message(), SIZE_VALUE_MSG);
        assert_eq!(err.code(), FeatureErrorCode::BadApiCallError);
    }

    #[test]
    fn a_refused_feature_edit_changes_nothing() {
        let stored = Rc::new(RefCell::new(BendRadiusOverride::feature()));
        let read = Rc::clone(&stored);
        let mut view = BendRadiusOverride::hosted(OverrideHost::new(
            Timeline::new(),
            move || read.borrow().clone(),
            |_| Err(SheetMetalError::BadApi("refused")),
        ));
        assert_eq!(
            view.set_override(real(0.5)).unwrap_err().message(),
            "refused"
        );
        assert!(!view.is_overridden());
        assert!(view.bend_radius().is_none());
        assert_eq!(
            view.set_bend_radius_value(real(0.1)).unwrap_err().message(),
            BEND_RADIUS_VALUE_MSG
        );
    }

    #[test]
    fn materialized_copies_are_feature_side() {
        let mut input = BendRadiusOverride::input();
        input.set_override(real(0.5)).unwrap();
        let feature = input.materialized();
        assert!(!feature.is_temporary());
        assert!(feature.is_overridden());
        // The stored copy holds the value; parameters exist once a feature owns it.
        assert_eq!(feature.stored_radius(), real(0.5));
        assert!(feature.bend_radius().is_none());
        assert!(feature.bend_radius_value().is_none());
        assert!(input.is_temporary());
        assert!(!BendReliefOverride::input().materialized().is_temporary());
        assert!(!TwoBendCornerOverride::input().materialized().is_temporary());
        assert!(
            !ThreeBendCornerOverride::input()
                .materialized()
                .is_temporary()
        );
    }
}
