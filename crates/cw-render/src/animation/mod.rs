//! Animation: storyboards of timed actions applied to the assembly's components and the
//! camera, independent of the parametric design timeline.
//!
//! [`AnimationManager`] is the design's animation data and the storyboard collection;
//! [`Storyboard`] holds the actions and evaluates them; [`action`] has the time rules,
//! [`interpolate`] the in-between transforms, [`explode`] the manual explode and [`video`]
//! the video-publishing plan.

pub mod action;
pub mod explode;
pub mod interpolate;
pub mod manager;
pub mod storyboard;
pub mod video;

pub use action::{Action, ActionId, ActionPayload, ActorKey, CameraPose, MIN_ACTION_LENGTH};
pub use explode::AnimationExplodeInput;
pub use manager::{
    AnimationManager, AppearanceOverride, AppearanceRef, AppearanceScope, PlaybackHost,
    STORYBOARD_NAME_PREFIX,
};
pub use storyboard::{Storyboard, play_interval};
pub use video::{AnimationVideoInput, VIDEO_FPS, VideoPublishPlan, frame_times};
