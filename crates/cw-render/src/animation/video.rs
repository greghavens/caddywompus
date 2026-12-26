//! Video publishing: `AnimationVideoInput` and the plan `AnimationManager.publishVideo`
//! hands to the frame renderer.
//!
//! The model validates the request and computes what to render: the output path, the frame
//! size, the storyboards and the sample times (24 frames per second, from 0 up to each
//! storyboard's end rounded up to a whole second). Capturing viewport images and encoding
//! them is the application's job.
//!
//! Destinations are local. Where the original would upload to a cloud data folder, the data
//! folder here is a local folder the user owns (`docs/GOALS.md`); it must exist and be a
//! directory, replacing the cloud folder's resolution checks.

use std::path::{Path, PathBuf};

use super::manager::AnimationManager;
use crate::enums::VideoSizeType;
use crate::error::{ApiError, ApiResult};
use crate::host::ViewHost;

/// Frames per second of published videos.
pub const VIDEO_FPS: f64 = 24.0;

/// Transient settings of a video publish.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AnimationVideoInput {
    publish_all: bool,
    width: usize,
    height: usize,
    file_name: String,
    data_folder: Option<PathBuf>,
    local_folder: String,
}

impl Default for AnimationVideoInput {
    fn default() -> Self {
        Self {
            publish_all: false,
            width: 1024,
            height: 768,
            file_name: String::new(),
            data_folder: None,
            local_folder: String::new(),
        }
    }
}

impl AnimationVideoInput {
    /// `AnimationManager.createVideoInput()`: 1024 × 768, active storyboard only, no file
    /// name, no destination.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `isPublishAllStoryboards`.
    #[must_use]
    pub const fn is_publish_all_storyboards(&self) -> bool {
        self.publish_all
    }

    /// `isPublishAllStoryboards` (set).
    pub fn set_publish_all_storyboards(&mut self, v: bool) {
        self.publish_all = v;
    }

    /// `width` (px).
    #[must_use]
    pub const fn width(&self) -> usize {
        self.width
    }

    /// `height` (px).
    #[must_use]
    pub const fn height(&self) -> usize {
        self.height
    }

    /// `fileName`: the file name without extension.
    #[must_use]
    pub fn file_name(&self) -> &str {
        &self.file_name
    }

    /// `fileName` (set).
    pub fn set_file_name(&mut self, v: &str) {
        v.clone_into(&mut self.file_name);
    }

    /// `localFolder`.
    #[must_use]
    pub fn local_folder(&self) -> &str {
        &self.local_folder
    }

    /// `localFolder` (set).
    pub fn set_local_folder(&mut self, v: &str) {
        v.clone_into(&mut self.local_folder);
    }

    /// `dataFolder`: the local stand-in for the cloud destination.
    #[must_use]
    pub fn data_folder(&self) -> Option<&Path> {
        self.data_folder.as_deref()
    }

    /// `dataFolder` (set).
    pub fn set_data_folder(&mut self, v: Option<PathBuf>) {
        self.data_folder = v;
    }

    /// `setVideoResolution(type, width, height)` with a raw type integer. Presets ignore
    /// `width`/`height`; a custom size needs both non-zero (no upper limit); the current
    /// window size comes from the user interface. Nothing is stored on failure.
    ///
    /// # Errors
    /// Code 3 for a zero custom size, an unknown type, or no active viewport; code 2 when
    /// there is no user interface for the current-window size.
    pub fn set_video_resolution(
        &mut self,
        size_type: i32,
        width: usize,
        height: usize,
        ui: Option<&dyn ViewHost>,
    ) -> ApiResult<bool> {
        let Some(kind) = VideoSizeType::from_value(size_type) else {
            return Err(ApiError::bad_call("invalid video size type"));
        };
        let (w, h) = match kind {
            VideoSizeType::Custom => {
                if width == 0 || height == 0 {
                    return Err(ApiError::bad_call("the custom video size must not be zero"));
                }
                (width, height)
            }
            VideoSizeType::CurrentWindow => {
                let Some(ui) = ui else {
                    return Err(ApiError::internal("the user interface is not available"));
                };
                let Some((w, h)) = ui.viewport_size() else {
                    return Err(ApiError::bad_call("there is no active view"));
                };
                (
                    usize::try_from(w).unwrap_or(0),
                    usize::try_from(h).unwrap_or(0),
                )
            }
            preset => preset.preset_size().unwrap_or((self.width, self.height)),
        };
        self.width = w;
        self.height = h;
        Ok(true)
    }
}

/// What to render and where to write it.
#[derive(Clone, Debug, PartialEq)]
pub struct VideoPublishPlan {
    /// Output file path (folder joined with the file name).
    pub path: PathBuf,
    /// Frame width handed to the encoder as a signed 32-bit integer (wraps above 2³¹ − 1).
    pub width: i32,
    /// Frame height, same narrowing.
    pub height: i32,
    /// Frames per second.
    pub fps: f64,
    /// Per storyboard: its id and the sample times of its frames.
    pub storyboards: Vec<(String, Vec<f64>)>,
}

/// Sample times of one storyboard: `t = 0, 1/24, 2/24, …` accumulated by repeated addition
/// while `t ≤ ceil(end)`.
#[must_use]
pub fn frame_times(storyboard_end: f64) -> Vec<f64> {
    let stop = storyboard_end.ceil();
    let step = 1.0 / VIDEO_FPS;
    let mut out = Vec::new();
    let mut t = 0.0;
    while t <= stop {
        out.push(t);
        t += step;
    }
    out
}

impl AnimationManager {
    /// `publishVideo(videoInput)`: validates the request in the original's order and
    /// returns the render plan. With a user interface whose Animation workspace is not the
    /// active workspace nothing is published and the call returns `Ok(None)` (false).
    ///
    /// # Errors
    /// Code 3 for a missing input, an empty file name, a data folder that is not an
    /// existing directory, no destination at all, or no user interface.
    pub fn publish_video(
        &self,
        input: Option<&AnimationVideoInput>,
    ) -> ApiResult<Option<VideoPublishPlan>> {
        let Some(input) = input else {
            return Err(ApiError::bad_call("the video input is missing"));
        };
        if input.file_name.is_empty() {
            return Err(ApiError::bad_call("the video file name is empty"));
        }
        if let Some(folder) = &input.data_folder
            && !folder.is_dir()
        {
            return Err(ApiError::bad_call("the destination folder does not exist"));
        }
        if input.data_folder.is_none() && input.local_folder.is_empty() {
            return Err(ApiError::bad_call("no destination folder was given"));
        }
        if !self.has_ui() {
            return Err(ApiError::bad_call(
                "the video publishing utility is not available",
            ));
        }
        if !self.animation_workspace_active() {
            return Ok(None);
        }
        let folder = if input.local_folder.is_empty() {
            input.data_folder.clone().unwrap_or_default()
        } else {
            PathBuf::from(&input.local_folder)
        };
        let storyboards = if input.publish_all {
            self.storyboards()
                .iter()
                .map(|s| (s.id().to_owned(), frame_times(s.end())))
                .collect()
        } else {
            let s = self.active_storyboard();
            vec![(s.id().to_owned(), frame_times(s.end()))]
        };
        Ok(Some(VideoPublishPlan {
            path: folder.join(&input.file_name),
            width: input.width as i32,
            height: input.height as i32,
            fps: VIDEO_FPS,
            storyboards,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::animation::manager::tests::{TestUi, UiLog};
    use crate::host::FixedView;
    use std::cell::RefCell;
    use std::rc::Rc;

    #[test]
    fn resolution_presets_and_custom() {
        let mut v = AnimationVideoInput::new();
        assert_eq!((v.width(), v.height()), (1024, 768));
        v.set_video_resolution(6, 1, 1, None).unwrap();
        assert_eq!((v.width(), v.height()), (800, 600));
        assert!(v.set_video_resolution(1, 0, 10, None).is_err());
        assert_eq!((v.width(), v.height()), (800, 600));
        v.set_video_resolution(1, 5000, 3000, None).unwrap();
        assert_eq!((v.width(), v.height()), (5000, 3000));
        assert!(v.set_video_resolution(11, 0, 0, None).is_err());
        assert_eq!(
            v.set_video_resolution(0, 0, 0, None)
                .unwrap_err()
                .code_value(),
            2
        );
        let view = FixedView {
            width: 640,
            height: 360,
        };
        v.set_video_resolution(0, 0, 0, Some(&view)).unwrap();
        assert_eq!((v.width(), v.height()), (640, 360));
    }

    #[test]
    fn frames_cover_the_rounded_end() {
        let f = frame_times(0.5);
        assert_eq!(f.first(), Some(&0.0));
        // ceil(0.5) = 1: the accumulated sum lands just below 1 after 24 steps.
        assert_eq!(f.len(), 25);
        assert!(f.iter().all(|t| *t <= 1.0));
        assert_eq!(frame_times(0.0), vec![0.0]);
    }

    #[test]
    fn publish_validation_order() {
        let mut m = AnimationManager::new();
        assert!(m.publish_video(None).is_err());
        let mut v = AnimationVideoInput::new();
        assert!(m.publish_video(Some(&v)).is_err());
        v.set_file_name("clip");
        assert!(m.publish_video(Some(&v)).is_err());
        v.set_data_folder(Some(PathBuf::from("/nonexistent-folder-for-test")));
        assert!(m.publish_video(Some(&v)).is_err());
        v.set_data_folder(None);
        v.set_local_folder("out");
        assert_eq!(m.publish_video(Some(&v)).unwrap_err().code_value(), 3);
        let log = Rc::new(RefCell::new(UiLog::default()));
        m.set_playback_host(Some(Box::new(TestUi(log.clone()))));
        // Outside the Animation workspace nothing is published.
        assert_eq!(m.publish_video(Some(&v)).unwrap(), None);
        log.borrow_mut().active = true;
        let plan = m.publish_video(Some(&v)).unwrap().unwrap();
        assert_eq!(plan.path, PathBuf::from("out").join("clip"));
        assert_eq!(plan.storyboards.len(), 1);
        assert_eq!((plan.width, plan.height), (1024, 768));
        v.set_video_resolution(1, (1usize << 31) + 5, 10, None)
            .unwrap();
        assert!(m.publish_video(Some(&v)).unwrap().unwrap().width < 0);
    }
}
