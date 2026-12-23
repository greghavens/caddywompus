//! The detached inputs of joint origins, joints and as-built joints
//! (design-structure.md §10.2, §11.1, §12.1).
//!
//! A fresh input holds no value objects: the getters of its angles and offsets return
//! `None` and an unset value counts as 0 when the input is used. Every value setter
//! refuses a null value (code 3) and stores the value unchecked; units are only evaluated
//! when the input is added. A fresh joint input has no motion: until a `setAs*` method is
//! called the joint it makes is rigid.

use super::geometry::JointGeometry;
use super::motion::JointType;
use crate::construction::ConstructionEntity;
use crate::error::{DesignError, DesignResult, api};
use crate::types::{ComponentKey, OccurrencePath, ValueInput};

/// A joint origin of a design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct JointOriginKey {
    pub(crate) design: u64,
    pub(crate) index: u64,
}

impl JointOriginKey {
    /// The index within the design.
    #[must_use]
    pub const fn index(self) -> u64 {
        self.index
    }
}

/// One side of a joint: a geometry or a joint origin.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum JointSide {
    /// A joint geometry.
    Geometry(JointGeometry),
    /// A joint origin, seen through an occurrence path when given.
    Origin {
        /// The origin.
        origin: JointOriginKey,
        /// The occurrence path it is seen through.
        context: Option<OccurrencePath>,
    },
}

/// A direction of a motion setter: `JointDirections` with its custom entity.
#[allow(clippy::large_enum_variant)]
#[derive(Clone, Debug, PartialEq)]
pub enum InputDirection {
    /// X of the aligned frame.
    X,
    /// Y of the aligned frame.
    Y,
    /// Z of the aligned frame.
    Z,
    /// Along a custom entity.
    Custom(ConstructionEntity),
    /// A value outside `JointDirections`: the input keeps it unchecked, and turning it
    /// into a degree of freedom when the joint is made fails internally.
    Other(i32),
}

impl InputDirection {
    /// The direction of an API value with its optional custom entity. The entity is
    /// dropped unless the value is Custom; a value outside 0–3 is kept as given.
    ///
    /// # Errors
    /// Code 3 for Custom without an entity.
    pub fn from_api(value: i32, custom: Option<&ConstructionEntity>) -> DesignResult<Self> {
        Ok(match value {
            0 => Self::X,
            1 => Self::Y,
            2 => Self::Z,
            3 => Self::Custom(
                custom
                    .cloned()
                    .ok_or_else(|| bad("a custom direction needs its entity"))?,
            ),
            v => Self::Other(v),
        })
    }

    /// The API value.
    #[must_use]
    pub const fn api_value(&self) -> i32 {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
            Self::Custom(_) => 3,
            Self::Other(v) => *v,
        }
    }
}

/// A motion as an input describes it.
#[derive(Clone, Debug, PartialEq)]
pub enum InputMotion {
    /// Rigid.
    Rigid,
    /// Revolute about an axis.
    Revolute(InputDirection),
    /// Slider along a direction.
    Slider(InputDirection),
    /// Cylindrical about an axis.
    Cylindrical(InputDirection),
    /// Pin-slot: rotation axis and slide direction.
    PinSlot(InputDirection, InputDirection),
    /// Planar: normal and optional custom primary slide direction.
    Planar(InputDirection, Option<ConstructionEntity>),
    /// Ball: pitch (Z or Custom) and yaw (X or Custom).
    Ball(InputDirection, InputDirection),
}

impl InputMotion {
    /// The joint type.
    #[must_use]
    pub const fn joint_type(&self) -> JointType {
        match self {
            Self::Rigid => JointType::Rigid,
            Self::Revolute(_) => JointType::Revolute,
            Self::Slider(_) => JointType::Slider,
            Self::Cylindrical(_) => JointType::Cylindrical,
            Self::PinSlot(..) => JointType::PinSlot,
            Self::Planar(..) => JointType::Planar,
            Self::Ball(..) => JointType::Ball,
        }
    }
}

fn bad(msg: &str) -> DesignError {
    DesignError::bad_call(msg.to_owned())
}

fn value(v: Option<ValueInput>, name: &str) -> DesignResult<ValueInput> {
    v.ok_or_else(|| DesignError::bad_call(format!("invalid argument {name}")))
}

/// The motion setters shared by joint and as-built joint inputs.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MotionSetters {
    motion: Option<InputMotion>,
}

impl MotionSetters {
    /// `jointMotion`: `None` until a `setAs*` method is called.
    #[must_use]
    pub const fn motion(&self) -> Option<&InputMotion> {
        self.motion.as_ref()
    }

    /// `setAsRigidJointMotion()`.
    pub fn set_as_rigid(&mut self) -> bool {
        self.motion = Some(InputMotion::Rigid);
        true
    }

    /// `setAsRevoluteJointMotion(rotationAxis, customRotationAxisEntity)`.
    ///
    /// # Errors
    /// Code 3 for an invalid direction or Custom without an entity.
    pub fn set_as_revolute(
        &mut self,
        axis: i32,
        custom: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            self.motion = Some(InputMotion::Revolute(InputDirection::from_api(
                axis, custom,
            )?));
            Ok(true)
        })
    }

    /// `setAsSliderJointMotion(sliderDirection, customSliderDirectionEntity)`.
    ///
    /// # Errors
    /// Code 3 for an invalid direction or Custom without an entity.
    pub fn set_as_slider(
        &mut self,
        direction: i32,
        custom: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            self.motion = Some(InputMotion::Slider(InputDirection::from_api(
                direction, custom,
            )?));
            Ok(true)
        })
    }

    /// `setAsCylindricalJointMotion(rotationAxis, customRotationAxisEntity)`.
    ///
    /// # Errors
    /// Code 3 for an invalid direction or Custom without an entity.
    pub fn set_as_cylindrical(
        &mut self,
        axis: i32,
        custom: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            self.motion = Some(InputMotion::Cylindrical(InputDirection::from_api(
                axis, custom,
            )?));
            Ok(true)
        })
    }

    /// `setAsPinSlotJointMotion(rotationAxis, slideDirection, customRotationAxisEntity,
    /// customSlideDirectionEntity)`.
    ///
    /// # Errors
    /// Code 3 for an invalid direction or Custom without an entity.
    pub fn set_as_pin_slot(
        &mut self,
        axis: i32,
        slide: i32,
        custom_axis: Option<&ConstructionEntity>,
        custom_slide: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let a = InputDirection::from_api(axis, custom_axis)?;
            let s = InputDirection::from_api(slide, custom_slide)?;
            // A custom slide needs its own entity; a standard slide must differ from the
            // rotation axis value.
            match (&a, &s) {
                (InputDirection::Custom(x), InputDirection::Custom(y)) if x == y => {
                    return Err(bad("invalid parameter customSlideDirectionEntity"));
                }
                (_, InputDirection::Custom(_)) => {}
                _ if slide == axis => return Err(bad("invalid parameter slideDirection")),
                _ => {}
            }
            self.motion = Some(InputMotion::PinSlot(a, s));
            Ok(true)
        })
    }

    /// `setAsPlanarJointMotion(normalDirection, customNormalDirectionEntity,
    /// customPrimarySlideDirection)`.
    ///
    /// # Errors
    /// Code 3 for an invalid direction or Custom without an entity.
    pub fn set_as_planar(
        &mut self,
        normal: i32,
        custom_normal: Option<&ConstructionEntity>,
        custom_primary: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let n = InputDirection::from_api(normal, custom_normal)?;
            // The primary slide entity may not be the custom normal's entity.
            if let (InputDirection::Custom(x), Some(p)) = (&n, custom_primary)
                && x == p
            {
                return Err(bad("invalid parameter customPrimarySlideDirection"));
            }
            self.motion = Some(InputMotion::Planar(n, custom_primary.cloned()));
            Ok(true)
        })
    }

    /// `setAsBallJointMotion(pitchDirection, yawDirection, customPitchDirection,
    /// customYawDirection)`: the pitch must be Z or Custom and the yaw X or Custom.
    ///
    /// # Errors
    /// Code 3 for another pitch or yaw, or Custom without an entity.
    pub fn set_as_ball(
        &mut self,
        pitch: i32,
        yaw: i32,
        custom_pitch: Option<&ConstructionEntity>,
        custom_yaw: Option<&ConstructionEntity>,
    ) -> DesignResult<bool> {
        api(|| {
            let p = InputDirection::from_api(pitch, custom_pitch)?;
            let y = InputDirection::from_api(yaw, custom_yaw)?;
            if !matches!(p, InputDirection::Z | InputDirection::Custom(_)) {
                return Err(bad("the pitch direction must be Z or custom"));
            }
            if !matches!(y, InputDirection::X | InputDirection::Custom(_)) {
                return Err(bad("the yaw direction must be X or custom"));
            }
            if let (InputDirection::Custom(a), InputDirection::Custom(b)) = (&p, &y)
                && a == b
            {
                return Err(bad("invalid parameter customYawDirection"));
            }
            self.motion = Some(InputMotion::Ball(p, y));
            Ok(true)
        })
    }
}

/// `JointOriginInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointOriginInput {
    pub(crate) component: ComponentKey,
    pub(crate) geometry: JointGeometry,
    pub(crate) angle: Option<ValueInput>,
    pub(crate) offset_x: Option<ValueInput>,
    pub(crate) offset_y: Option<ValueInput>,
    pub(crate) offset_z: Option<ValueInput>,
    pub(crate) orient_one: Option<ValueInput>,
    pub(crate) orient_two: Option<ValueInput>,
    pub(crate) is_flipped: bool,
    pub(crate) x_axis_entity: Option<ConstructionEntity>,
    pub(crate) z_axis_entity: Option<ConstructionEntity>,
}

impl JointOriginInput {
    /// A fresh input on a geometry.
    pub(crate) const fn new(component: ComponentKey, geometry: JointGeometry) -> Self {
        Self {
            component,
            geometry,
            angle: None,
            offset_x: None,
            offset_y: None,
            offset_z: None,
            orient_one: None,
            orient_two: None,
            is_flipped: false,
            x_axis_entity: None,
            z_axis_entity: None,
        }
    }

    /// `geometry`.
    #[must_use]
    pub const fn geometry(&self) -> &JointGeometry {
        &self.geometry
    }

    /// `geometry` setter.
    pub fn set_geometry(&mut self, g: JointGeometry) {
        self.geometry = g;
    }

    /// `angle` (`None` until set).
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `offsetX`.
    #[must_use]
    pub const fn offset_x(&self) -> Option<&ValueInput> {
        self.offset_x.as_ref()
    }

    /// `offsetY`.
    #[must_use]
    pub const fn offset_y(&self) -> Option<&ValueInput> {
        self.offset_y.as_ref()
    }

    /// `offsetZ`.
    #[must_use]
    pub const fn offset_z(&self) -> Option<&ValueInput> {
        self.offset_z.as_ref()
    }

    /// `globalOrientParamOne`.
    #[must_use]
    pub const fn global_orient_param_one(&self) -> Option<&ValueInput> {
        self.orient_one.as_ref()
    }

    /// `globalOrientParamTwo`.
    #[must_use]
    pub const fn global_orient_param_two(&self) -> Option<&ValueInput> {
        self.orient_two.as_ref()
    }

    /// `angle` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_angle(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.angle = Some(value(v, "angle")?);
            Ok(true)
        })
    }

    /// `offsetX` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_offset_x(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.offset_x = Some(value(v, "offsetX")?);
            Ok(true)
        })
    }

    /// `offsetY` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_offset_y(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.offset_y = Some(value(v, "offsetY")?);
            Ok(true)
        })
    }

    /// `offsetZ` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_offset_z(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.offset_z = Some(value(v, "offsetZ")?);
            Ok(true)
        })
    }

    /// `globalOrientParamOne` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_global_orient_param_one(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.orient_one = Some(value(v, "globalOrientParamOne")?);
            Ok(true)
        })
    }

    /// `globalOrientParamTwo` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_global_orient_param_two(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.orient_two = Some(value(v, "globalOrientParamTwo")?);
            Ok(true)
        })
    }

    /// `isFlipped` (false on a fresh input).
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// `isFlipped` setter.
    pub fn set_is_flipped(&mut self, v: bool) {
        self.is_flipped = v;
    }

    /// `xAxisEntity` (`None` = inferred from the geometry).
    #[must_use]
    pub const fn x_axis_entity(&self) -> Option<&ConstructionEntity> {
        self.x_axis_entity.as_ref()
    }

    /// `xAxisEntity` setter.
    pub fn set_x_axis_entity(&mut self, e: Option<ConstructionEntity>) {
        self.x_axis_entity = e;
    }

    /// `zAxisEntity` (`None` = inferred from the geometry).
    #[must_use]
    pub const fn z_axis_entity(&self) -> Option<&ConstructionEntity> {
        self.z_axis_entity.as_ref()
    }

    /// `zAxisEntity` setter.
    pub fn set_z_axis_entity(&mut self, e: Option<ConstructionEntity>) {
        self.z_axis_entity = e;
    }
}

/// `JointInput`.
#[derive(Clone, Debug, PartialEq)]
pub struct JointInput {
    pub(crate) component: ComponentKey,
    pub(crate) one: JointSide,
    pub(crate) two: JointSide,
    pub(crate) angle: Option<ValueInput>,
    pub(crate) offset: Option<ValueInput>,
    pub(crate) offset_x: Option<ValueInput>,
    pub(crate) offset_y: Option<ValueInput>,
    pub(crate) angle_x: Option<ValueInput>,
    pub(crate) angle_y: Option<ValueInput>,
    pub(crate) is_flipped: bool,
    pub(crate) x_flipped: bool,
    pub(crate) setters: MotionSetters,
}

impl JointInput {
    /// A fresh input.
    pub(crate) fn new(component: ComponentKey, one: JointSide, two: JointSide) -> Self {
        Self {
            component,
            one,
            two,
            angle: None,
            offset: None,
            offset_x: None,
            offset_y: None,
            angle_x: None,
            angle_y: None,
            is_flipped: false,
            x_flipped: false,
            setters: MotionSetters::default(),
        }
    }

    /// `geometryOrOriginOne`.
    #[must_use]
    pub const fn one(&self) -> &JointSide {
        &self.one
    }

    /// `geometryOrOriginTwo`.
    #[must_use]
    pub const fn two(&self) -> &JointSide {
        &self.two
    }

    /// `geometryOrOriginOne` setter.
    pub fn set_one(&mut self, side: JointSide) {
        self.one = side;
    }

    /// `geometryOrOriginTwo` setter.
    pub fn set_two(&mut self, side: JointSide) {
        self.two = side;
    }

    /// `angle` (rotation about Z; `None` until set).
    #[must_use]
    pub const fn angle(&self) -> Option<&ValueInput> {
        self.angle.as_ref()
    }

    /// `offset` (along Z; `None` until set).
    #[must_use]
    pub const fn offset(&self) -> Option<&ValueInput> {
        self.offset.as_ref()
    }

    /// `angle` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_angle(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.angle = Some(value(v, "angle")?);
            Ok(true)
        })
    }

    /// `offset` setter.
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_offset(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.offset = Some(value(v, "offset")?);
            Ok(true)
        })
    }

    /// The X offset (sent as 0 unless set).
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_offset_x(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.offset_x = Some(value(v, "offsetX")?);
            Ok(true)
        })
    }

    /// The Y offset (sent as 0 unless set).
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_offset_y(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.offset_y = Some(value(v, "offsetY")?);
            Ok(true)
        })
    }

    /// The X angle (sent as 0 unless set).
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_angle_x(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.angle_x = Some(value(v, "angleX")?);
            Ok(true)
        })
    }

    /// The Y angle (sent as 0 unless set).
    ///
    /// # Errors
    /// Code 3 for a null value.
    pub fn set_angle_y(&mut self, v: Option<ValueInput>) -> DesignResult<bool> {
        api(|| {
            self.angle_y = Some(value(v, "angleY")?);
            Ok(true)
        })
    }

    /// `isFlipped` (false on a fresh input).
    #[must_use]
    pub const fn is_flipped(&self) -> bool {
        self.is_flipped
    }

    /// `isFlipped` setter.
    pub fn set_is_flipped(&mut self, v: bool) {
        self.is_flipped = v;
    }

    /// The hidden X-direction flip (false on a fresh input).
    #[must_use]
    pub const fn is_x_axis_alignment_flipped(&self) -> bool {
        self.x_flipped
    }

    /// The hidden X-direction flip setter.
    pub fn set_is_x_axis_alignment_flipped(&mut self, v: bool) {
        self.x_flipped = v;
    }

    /// The motion setters (`setAs*`, `jointMotion`).
    #[must_use]
    pub const fn motion(&self) -> &MotionSetters {
        &self.setters
    }

    /// The motion setters, to call a `setAs*` method.
    pub const fn motion_mut(&mut self) -> &mut MotionSetters {
        &mut self.setters
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn directions_need_their_custom_entity() {
        assert_eq!(
            InputDirection::from_api(2, None).unwrap(),
            InputDirection::Z
        );
        assert!(InputDirection::from_api(3, None).is_err());
        assert_eq!(
            InputDirection::from_api(4, None).unwrap(),
            InputDirection::Other(4)
        );
        let e = ConstructionEntity::Point([0.0; 3]);
        assert_eq!(
            InputDirection::from_api(3, Some(&e)).unwrap().api_value(),
            3
        );
    }

    #[test]
    fn a_fresh_motion_is_absent_and_ball_directions_are_restricted() {
        let mut m = MotionSetters::default();
        assert!(m.motion().is_none());
        assert!(m.set_as_ball(0, 0, None, None).is_err());
        assert!(m.set_as_ball(2, 1, None, None).is_err());
        assert!(m.motion().is_none());
        assert!(m.set_as_ball(2, 0, None, None).unwrap());
        assert_eq!(m.motion().unwrap().joint_type(), JointType::Ball);
        assert!(m.set_as_revolute(3, None).is_err());
        assert_eq!(m.motion().unwrap().joint_type(), JointType::Ball);
        assert!(m.set_as_rigid());
        assert_eq!(m.motion().unwrap().joint_type(), JointType::Rigid);
    }
}
