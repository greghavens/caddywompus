//! Machine model: the post kinematics classes (`Range`, `Axis`, `MachineConfiguration`),
//! machine definition files (`.mch` JSON, legacy `.machine` XML), overtravel detection and the
//! kinematic solver.

pub mod attach;
pub mod axis;
pub mod builder;
pub mod config;
pub mod mch;
pub mod overtravel;
pub mod range;
pub mod solver;
pub mod xml;

pub use axis::{Axis, Preference, ResetMode};
pub use config::MachineConfiguration;
pub use mch::MachineDefinition;
pub use range::{Actuator, Range};

/// A script exception raised by the post kinematics classes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ScriptError {
    /// A member other than `expandTo`/`expandToRange` was used on a non-range.
    RangeNotInitialized,
    /// The axis is not valid.
    InvalidAxis,
    /// The member needs a rotational axis.
    RotationalRequired,
    /// The value cannot be brought into the axis range.
    RotationNotPossible,
    /// `addAxis` with an invalid axis (with its status description).
    AxisInvalid(String),
    /// More axes than the configuration holds.
    TooManyAxes,
    /// A linear coordinate already taken.
    AxisAlreadyAdded,
    /// A linear coordinate outside 0-2.
    InvalidCoordinate,
    /// The configuration cannot solve orientations.
    ConfigurationNotSupported,
    /// The direction cannot be reached.
    DirectionNotSupported,
    /// The aggregate W search would need more than 1002 steps.
    TooManyAggregateSteps,
}

impl std::fmt::Display for ScriptError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = match self {
            ScriptError::RangeNotInitialized => "the range has not been initialized",
            ScriptError::InvalidAxis => "the axis is not valid",
            ScriptError::RotationalRequired => "the axis must be rotational",
            ScriptError::RotationNotPossible => {
                "the rotation is not possible within the axis range"
            }
            ScriptError::AxisInvalid(why) => return write!(f, "the axis is not valid: {why}"),
            ScriptError::TooManyAxes => "the configuration has too many axes",
            ScriptError::AxisAlreadyAdded => "an axis for this coordinate was already added",
            ScriptError::InvalidCoordinate => "the axis coordinate is not valid",
            ScriptError::ConfigurationNotSupported => "the machine configuration is not supported",
            ScriptError::DirectionNotSupported => "the tool direction is not supported",
            ScriptError::TooManyAggregateSteps => "the aggregate axis needs too many steps",
        };
        f.write_str(s)
    }
}

impl std::error::Error for ScriptError {}
