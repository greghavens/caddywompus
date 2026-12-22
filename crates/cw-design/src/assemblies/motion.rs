//! Joint motions, degrees of freedom and limits (design-structure.md §11.1, §11.3, §11.4,
//! §12.3).
//!
//! A motion is defined in the aligned frame of a joint's second side: the X, Y and Z
//! directions are that frame's axes. Every motion has an ordered list of degrees of
//! freedom (rotations and slides), each with a current value and limits. The values place
//! the first side relative to the second: value 0 everywhere is the as-joined pose.

use serde::{Deserialize, Serialize};

use super::frame::Frame;
use crate::construction::definition::RefSpec;
use crate::properties::solid::{add, cross, dot, scale, unit};
use crate::types::Transform;

/// `JointTypes`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum JointType {
    /// No freedom.
    Rigid = 0,
    /// One rotation.
    Revolute = 1,
    /// One slide.
    Slider = 2,
    /// A rotation and a slide along the same axis.
    Cylindrical = 3,
    /// A rotation and a slide along another axis.
    PinSlot = 4,
    /// A rotation about a normal and two slides in its plane.
    Planar = 5,
    /// Three rotations.
    Ball = 6,
}

impl JointType {
    /// The internal joint-type number the degrees of freedom classify as.
    #[must_use]
    pub const fn internal(self) -> u32 {
        match self {
            Self::Rigid => 0,
            Self::Revolute => 1,
            Self::Slider => 2,
            Self::Cylindrical => 4,
            Self::PinSlot => 6,
            Self::Planar => 7,
            Self::Ball => 8,
        }
    }

    /// The public type of an internal number (types 3, 5, 9, 10 and 11 have none).
    #[must_use]
    pub const fn from_internal(t: u32) -> Option<Self> {
        Some(match t {
            0 => Self::Rigid,
            1 => Self::Revolute,
            2 => Self::Slider,
            4 => Self::Cylindrical,
            6 => Self::PinSlot,
            7 => Self::Planar,
            8 => Self::Ball,
            _ => return None,
        })
    }

    /// The word a joint of this type is named with.
    #[must_use]
    pub const fn word(self) -> &'static str {
        match self {
            Self::Rigid => "Rigid",
            Self::Revolute => "Revolute",
            Self::Slider => "Slider",
            Self::Cylindrical => "Cylindrical",
            Self::PinSlot => "Pin-Slot",
            Self::Planar => "Planar",
            Self::Ball => "Ball",
        }
    }
}

/// `JointDirections`, with the custom entity a Custom direction carries.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Direction {
    /// The aligned frame's X.
    X,
    /// The aligned frame's Y.
    Y,
    /// The aligned frame's Z.
    Z,
    /// Along a custom entity.
    Custom(Box<RefSpec>),
}

impl Direction {
    /// The API value (X 0, Y 1, Z 2, Custom 3).
    #[must_use]
    pub const fn api_value(&self) -> i32 {
        match self {
            Self::X => 0,
            Self::Y => 1,
            Self::Z => 2,
            Self::Custom(_) => 3,
        }
    }

    /// The custom entity.
    #[must_use]
    pub const fn custom(&self) -> Option<&RefSpec> {
        match self {
            Self::Custom(r) => Some(r),
            _ => None,
        }
    }
}

/// A motion definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum MotionSpec {
    /// `RigidJointMotion`.
    Rigid,
    /// `RevoluteJointMotion`.
    Revolute {
        /// The rotation axis.
        axis: Direction,
    },
    /// `SliderJointMotion`.
    Slider {
        /// The slide direction.
        direction: Direction,
    },
    /// `CylindricalJointMotion`.
    Cylindrical {
        /// The rotation and slide axis.
        axis: Direction,
    },
    /// `PinSlotJointMotion`.
    PinSlot {
        /// The rotation axis.
        axis: Direction,
        /// The slide direction.
        slide: Direction,
    },
    /// `PlanarJointMotion`.
    Planar {
        /// The normal.
        normal: Direction,
        /// A custom primary slide direction.
        primary: Option<Box<RefSpec>>,
    },
    /// `BallJointMotion`.
    Ball {
        /// The pitch direction (Z or Custom).
        pitch: Direction,
        /// The yaw direction (X or Custom).
        yaw: Direction,
    },
}

/// Whether a degree of freedom rotates or slides.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum DofKind {
    /// A rotation (radians).
    Rotation,
    /// A slide (cm).
    Translation,
}

/// `JointMotionTypes` (the motions a motion link can couple).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[repr(i32)]
pub enum JointMotionType {
    /// Ball pitch.
    BallPitch = 0,
    /// Ball roll.
    BallRoll = 1,
    /// Ball yaw.
    BallYaw = 2,
    /// Cylindrical rotation.
    CylindricalRotate = 3,
    /// Cylindrical slide.
    CylindricalSlide = 4,
    /// Pin-slot rotation.
    PinSlotRotate = 5,
    /// Pin-slot slide.
    PinSlotSlide = 6,
    /// Planar rotation.
    PlanarRotate = 7,
    /// Planar first slide.
    PlanarSlideOne = 8,
    /// Planar second slide.
    PlanarSlideTwo = 9,
    /// Revolute rotation.
    RevoluteRotate = 10,
    /// Slider slide.
    SliderSlide = 11,
}

impl JointMotionType {
    /// The motion type of an API value.
    #[must_use]
    pub const fn from_api(v: i32) -> Option<Self> {
        Some(match v {
            0 => Self::BallPitch,
            1 => Self::BallRoll,
            2 => Self::BallYaw,
            3 => Self::CylindricalRotate,
            4 => Self::CylindricalSlide,
            5 => Self::PinSlotRotate,
            6 => Self::PinSlotSlide,
            7 => Self::PlanarRotate,
            8 => Self::PlanarSlideOne,
            9 => Self::PlanarSlideTwo,
            10 => Self::RevoluteRotate,
            11 => Self::SliderSlide,
            _ => return None,
        })
    }

    /// The joint type the motion belongs to and the index of its degree of freedom.
    #[must_use]
    pub const fn slot(self) -> (JointType, usize) {
        match self {
            Self::BallPitch => (JointType::Ball, 0),
            Self::BallYaw => (JointType::Ball, 1),
            Self::BallRoll => (JointType::Ball, 2),
            Self::CylindricalRotate => (JointType::Cylindrical, 0),
            Self::CylindricalSlide => (JointType::Cylindrical, 1),
            Self::PinSlotRotate => (JointType::PinSlot, 0),
            Self::PinSlotSlide => (JointType::PinSlot, 1),
            Self::PlanarRotate => (JointType::Planar, 0),
            Self::PlanarSlideOne => (JointType::Planar, 1),
            Self::PlanarSlideTwo => (JointType::Planar, 2),
            Self::RevoluteRotate => (JointType::Revolute, 0),
            Self::SliderSlide => (JointType::Slider, 0),
        }
    }
}

/// The limits of one degree of freedom (`JointLimits`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Limits {
    /// `minimumValue`.
    pub minimum: f64,
    /// `maximumValue`.
    pub maximum: f64,
    /// `restValue`.
    pub rest: f64,
    /// `isMinimumValueEnabled`.
    pub minimum_enabled: bool,
    /// `isMaximumValueEnabled`.
    pub maximum_enabled: bool,
    /// `isRestValueEnabled`.
    pub rest_enabled: bool,
}

impl Limits {
    /// Whether the limits are acceptable: with both ends enabled the maximum must not
    /// be below the minimum (equal is accepted).
    #[must_use]
    pub fn valid(&self) -> bool {
        !(self.minimum_enabled && self.maximum_enabled && self.maximum < self.minimum)
    }

    /// Whether a value lies inside the enabled limits.
    #[must_use]
    pub fn admits(&self, v: f64) -> bool {
        (!self.minimum_enabled || v >= self.minimum) && (!self.maximum_enabled || v <= self.maximum)
    }
}

impl MotionSpec {
    /// The public joint type.
    #[must_use]
    pub const fn joint_type(&self) -> JointType {
        match self {
            Self::Rigid => JointType::Rigid,
            Self::Revolute { .. } => JointType::Revolute,
            Self::Slider { .. } => JointType::Slider,
            Self::Cylindrical { .. } => JointType::Cylindrical,
            Self::PinSlot { .. } => JointType::PinSlot,
            Self::Planar { .. } => JointType::Planar,
            Self::Ball { .. } => JointType::Ball,
        }
    }

    /// The kinds of the degrees of freedom, in order.
    #[must_use]
    pub fn dofs(&self) -> Vec<DofKind> {
        use DofKind::{Rotation as R, Translation as T};
        match self {
            Self::Rigid => vec![],
            Self::Revolute { .. } => vec![R],
            Self::Slider { .. } => vec![T],
            Self::Cylindrical { .. } | Self::PinSlot { .. } => vec![R, T],
            Self::Planar { .. } => vec![R, T, T],
            Self::Ball { .. } => vec![R, R, R],
        }
    }

    /// The custom entities the motion refers to.
    #[must_use]
    pub fn custom_entities(&self) -> Vec<&RefSpec> {
        fn d<'a>(out: &mut Vec<&'a RefSpec>, x: &'a Direction) {
            if let Some(r) = x.custom() {
                out.push(r);
            }
        }
        let mut out = Vec::new();
        match self {
            Self::Rigid => {}
            Self::Revolute { axis } | Self::Cylindrical { axis } => d(&mut out, axis),
            Self::Slider { direction } => d(&mut out, direction),
            Self::PinSlot { axis, slide } => {
                d(&mut out, axis);
                d(&mut out, slide);
            }
            Self::Planar { normal, primary } => {
                d(&mut out, normal);
                if let Some(p) = primary {
                    out.push(p.as_ref());
                }
            }
            Self::Ball { pitch, yaw } => {
                d(&mut out, pitch);
                d(&mut out, yaw);
            }
        }
        out
    }
}

/// The unit vector of a direction in a frame; a custom direction uses `custom`.
#[must_use]
pub fn direction_vector(
    d: &Direction,
    frame: &Frame,
    custom: Option<[f64; 3]>,
) -> Option<[f64; 3]> {
    match d {
        Direction::X => Some(frame.x),
        Direction::Y => Some(frame.y),
        Direction::Z => Some(frame.z),
        Direction::Custom(_) => custom.and_then(unit),
    }
}

/// The default planar slides for a normal: Z → (X, Y), Y → (Z, X), X → (Z, Y); a custom
/// normal takes the frame's secondary-axis rule.
#[must_use]
pub fn planar_slides(normal: &Direction, frame: &Frame, n: [f64; 3]) -> ([f64; 3], [f64; 3]) {
    match normal {
        Direction::Z => (frame.x, frame.y),
        Direction::Y => (frame.z, frame.x),
        Direction::X => (frame.z, frame.y),
        Direction::Custom(_) => {
            let p = super::frame::secondary_axis(n, Some(frame.x));
            (p, cross(n, p))
        }
    }
}

/// The rotation by `angle` about the unit `axis` through `point`, as a placement.
#[must_use]
pub fn rotation_about(axis: [f64; 3], point: [f64; 3], angle: f64) -> Transform {
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    let [x, y, z] = axis;
    let r = [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ];
    let rp = [dot(r[0], point), dot(r[1], point), dot(r[2], point)];
    let tr = add(point, scale(rp, -1.0));
    [
        r[0][0], r[0][1], r[0][2], tr[0], //
        r[1][0], r[1][1], r[1][2], tr[1], //
        r[2][0], r[2][1], r[2][2], tr[2], //
        0.0, 0.0, 0.0, 1.0,
    ]
}

/// The translation by `v` as a placement.
#[must_use]
pub fn translation_by(v: [f64; 3]) -> Transform {
    crate::types::translation(v[0], v[1], v[2])
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::matrix;

    #[test]
    fn internal_types_map_back() {
        for t in [
            JointType::Rigid,
            JointType::Revolute,
            JointType::Slider,
            JointType::Cylindrical,
            JointType::PinSlot,
            JointType::Planar,
            JointType::Ball,
        ] {
            assert_eq!(JointType::from_internal(t.internal()), Some(t));
        }
        for t in [3, 5, 9, 10, 11] {
            assert_eq!(JointType::from_internal(t), None);
        }
    }

    #[test]
    fn limits_accept_equal_ends_only() {
        let mut l = Limits {
            minimum: 1.0,
            maximum: 1.0,
            minimum_enabled: true,
            maximum_enabled: true,
            ..Limits::default()
        };
        assert!(l.valid());
        l.maximum = 0.5;
        assert!(!l.valid());
        l.minimum_enabled = false;
        assert!(l.valid());
        assert!(l.admits(0.5) && !l.admits(0.6));
    }

    #[test]
    fn rotation_about_a_point_keeps_it() {
        let m = rotation_about(
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            std::f64::consts::FRAC_PI_2,
        );
        let p = matrix::apply_point(&m, [1.0, 0.0, 0.0]);
        assert!((p[0] - 1.0).abs() < 1e-12 && p[1].abs() < 1e-12);
        let q = matrix::apply_point(&m, [2.0, 0.0, 0.0]);
        assert!((q[0] - 1.0).abs() < 1e-12 && (q[1] - 1.0).abs() < 1e-12);
    }

    #[test]
    fn planar_defaults_follow_the_normal() {
        let f = Frame::WORLD;
        assert_eq!(planar_slides(&Direction::Z, &f, f.z), (f.x, f.y));
        assert_eq!(planar_slides(&Direction::Y, &f, f.y), (f.z, f.x));
        assert_eq!(planar_slides(&Direction::X, &f, f.x), (f.z, f.y));
    }
}
