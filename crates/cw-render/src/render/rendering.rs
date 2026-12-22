//! Local background rendering: the `Rendering` settings object, the render request it
//! queues, the `RenderFuture` that reports on it, and the output rules of the render
//! process (format, preview and thumbnail sizes, pixel conversion).
//!
//! `RenderManager.rendering` builds a new settings object on every call: settings made on
//! one object are not seen by the next. A render whose file name is empty renders locally
//! to the design's default output path (where the original uploads to the cloud,
//! `docs/GOALS.md`), always as PNG.

use std::path::{Path, PathBuf};
use std::time::Duration;

use super::scene::SceneSettings;
use crate::animation::CameraPose;
use crate::enums::{LocalRenderState, RenderAspectRatio, RenderResolution};
use crate::error::{ApiError, ApiResult};
use crate::host::ViewHost;

/// Smallest and largest render width or height (px).
pub const MIN_RENDER_SIDE: i32 = 108;
/// Largest render width or height (px).
pub const MAX_RENDER_SIDE: i32 = 4000;
/// Default render quality.
pub const DEFAULT_RENDER_QUALITY: i32 = 75;
/// Grace period during which a missing job reads as "processing".
pub const JOB_GRACE: Duration = Duration::from_secs(5);
/// Longer side of the optional preview image.
pub const PREVIEW_SIDE: i32 = 800;
/// Side of the optional square thumbnail.
pub const THUMBNAIL_SIDE: i32 = 160;

/// The ratio `width / height` of a named aspect ratio; the current viewport's ratio for
/// `CurrentViewport`; `None` for `Custom`.
///
/// # Errors
/// Code 3 for the viewport ratio without a user interface or viewport; code 2 for a
/// viewport of height 0.
pub fn aspect_value(
    aspect: RenderAspectRatio,
    ui: Option<&dyn ViewHost>,
) -> ApiResult<Option<f64>> {
    Ok(Some(match aspect {
        RenderAspectRatio::Square1to1 => 1.0,
        RenderAspectRatio::Presentation4to3 => 4.0 / 3.0,
        RenderAspectRatio::Widescreen16to9 => 16.0 / 9.0,
        RenderAspectRatio::Landscape5to4 => 1.25,
        RenderAspectRatio::Portrait4to5 => 0.8,
        RenderAspectRatio::CurrentViewport => {
            let (w, h) = ui
                .and_then(ViewHost::viewport_size)
                .ok_or_else(|| ApiError::bad_call("the viewport is not available"))?;
            if h == 0 {
                return Err(ApiError::internal("the viewport has no height"));
            }
            f64::from(w) / f64::from(h)
        }
        RenderAspectRatio::Custom => return Ok(None),
    }))
}

fn side_in_range(v: i64) -> bool {
    (i64::from(MIN_RENDER_SIDE)..=i64::from(MAX_RENDER_SIDE)).contains(&v)
}

fn ceil_i64(v: f64) -> i64 {
    let c = v.ceil();
    if c.is_nan() { i64::MIN } else { c as i64 }
}

/// The settings of one local render.
#[derive(Clone, Debug, PartialEq)]
pub struct Rendering {
    aspect: RenderAspectRatio,
    width: i32,
    height: i32,
    resolution: RenderResolution,
    quality: i32,
    transparent: bool,
}

impl Rendering {
    /// `RenderManager.rendering`: a fresh object with the custom resolution id, quality 75,
    /// an opaque background, the viewport's size and the scene's aspect ratio.
    ///
    /// # Errors
    /// Code 3 without a user interface or viewport.
    pub fn new(scene: &SceneSettings, ui: Option<&dyn ViewHost>) -> ApiResult<Self> {
        let (width, height) = ui
            .and_then(ViewHost::viewport_size)
            .ok_or_else(|| ApiError::bad_call("the viewport is not available"))?;
        Ok(Self {
            aspect: scene.aspect_ratio(),
            width,
            height,
            resolution: RenderResolution::Custom,
            quality: DEFAULT_RENDER_QUALITY,
            transparent: false,
        })
    }

    /// `aspectRatio`.
    #[must_use]
    pub const fn aspect_ratio(&self) -> RenderAspectRatio {
        self.aspect
    }

    /// `aspectRatio` (set) with a raw integer: a named ratio recomputes the height as
    /// `ceil(width / r)` without the size bounds and without resetting the preset id; custom
    /// stores only the ratio.
    ///
    /// # Errors
    /// Code 3 for a value outside 0..6 or the viewport ratio without a viewport; code 2 for
    /// a viewport of height 0. Nothing changes on failure.
    pub fn set_aspect_ratio(&mut self, v: i32, ui: Option<&dyn ViewHost>) -> ApiResult<bool> {
        let a = RenderAspectRatio::from_value(v)
            .ok_or_else(|| ApiError::bad_call("invalid aspect ratio"))?;
        if let Some(r) = aspect_value(a, ui)? {
            self.height = ceil_i64(f64::from(self.width) / r) as i32;
        }
        self.aspect = a;
        Ok(true)
    }

    /// `renderQuality`.
    #[must_use]
    pub const fn render_quality(&self) -> i32 {
        self.quality
    }

    /// `renderQuality` (set): 25..=100.
    ///
    /// # Errors
    /// Code 3 outside the range.
    pub fn set_render_quality(&mut self, v: i32) -> ApiResult<bool> {
        if !(25..=100).contains(&v) {
            return Err(ApiError::bad_call(
                "the render quality must be between 25 and 100",
            ));
        }
        self.quality = v;
        Ok(true)
    }

    /// `isBackgroundTransparent`.
    #[must_use]
    pub const fn is_background_transparent(&self) -> bool {
        self.transparent
    }

    /// `isBackgroundTransparent` (set).
    pub fn set_background_transparent(&mut self, v: bool) -> bool {
        self.transparent = v;
        true
    }

    /// `resolution`.
    #[must_use]
    pub const fn resolution(&self) -> RenderResolution {
        self.resolution
    }

    /// `resolution` (set) with a raw integer: a preset stores its size and forces its aspect
    /// ratio; `CustomRenderResolution` changes only the id.
    ///
    /// # Errors
    /// Code 3 for a value outside 0..17.
    pub fn set_resolution(&mut self, v: i32) -> ApiResult<bool> {
        let r = RenderResolution::from_value(v)
            .ok_or_else(|| ApiError::bad_call("invalid render resolution"))?;
        if let (Some((w, h)), Some(a)) = (r.preset_size(), r.forced_aspect_ratio()) {
            self.width = w;
            self.height = h;
            self.aspect = a;
        }
        self.resolution = r;
        Ok(true)
    }

    /// `resolutionWidth`.
    #[must_use]
    pub const fn resolution_width(&self) -> i32 {
        self.width
    }

    /// `resolutionHeight`.
    #[must_use]
    pub const fn resolution_height(&self) -> i32 {
        self.height
    }

    /// `resolutionWidth` (set): 108..=4000; with a non-custom aspect ratio the height
    /// becomes `ceil(width / r)`, which must also be in range. The preset id becomes custom.
    ///
    /// # Errors
    /// Code 3 for a value or derived value out of range (nothing changes), or the viewport
    /// ratio without a viewport.
    pub fn set_resolution_width(&mut self, w: i32, ui: Option<&dyn ViewHost>) -> ApiResult<bool> {
        if !side_in_range(i64::from(w)) {
            return Err(ApiError::bad_call("the width must be between 108 and 4000"));
        }
        let h = match aspect_value(self.aspect, ui)? {
            Some(r) => {
                let h = ceil_i64(f64::from(w) / r);
                if !side_in_range(h) {
                    return Err(ApiError::bad_call(format!(
                        "the derived height {h} is outside 108..4000"
                    )));
                }
                h as i32
            }
            None => self.height,
        };
        self.width = w;
        self.height = h;
        self.resolution = RenderResolution::Custom;
        Ok(true)
    }

    /// `resolutionHeight` (set): as the width, with `width = ceil(height × r)`.
    ///
    /// # Errors
    /// As [`Self::set_resolution_width`].
    pub fn set_resolution_height(&mut self, h: i32, ui: Option<&dyn ViewHost>) -> ApiResult<bool> {
        if !side_in_range(i64::from(h)) {
            return Err(ApiError::bad_call(
                "the height must be between 108 and 4000",
            ));
        }
        let w = match aspect_value(self.aspect, ui)? {
            Some(r) => {
                let w = ceil_i64(f64::from(h) * r);
                if !side_in_range(w) {
                    return Err(ApiError::bad_call(format!(
                        "the derived width {w} is outside 108..4000"
                    )));
                }
                w as i32
            }
            None => self.width,
        };
        self.width = w;
        self.height = h;
        self.resolution = RenderResolution::Custom;
        Ok(true)
    }

    /// `startLocalRender(filename, camera)`: validates the file name and builds the request.
    /// An empty file name renders to `default_output` as PNG. `camera = None` means the
    /// active viewport camera.
    ///
    /// # Errors
    /// Code 3 for a path ending without a file name, an invalid name, a missing or
    /// read-only folder, or an extension other than png/jpg/jpeg/tiff (any case).
    pub fn start_local_render(
        &self,
        filename: &str,
        camera: Option<CameraPose>,
        default_output: &Path,
    ) -> ApiResult<LocalRenderRequest> {
        let (path, format) = if filename.is_empty() {
            (default_output.with_extension("png"), ImageFormat::Png)
        } else {
            (PathBuf::from(filename), validate_render_path(filename)?)
        };
        Ok(LocalRenderRequest {
            path,
            format,
            width: self.width,
            height: self.height,
            quality: self.quality,
            transparent: self.transparent,
            camera,
        })
    }
}

/// Output formats of the render process.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImageFormat {
    /// PNG (written at the encoder's best compression).
    Png,
    /// JPEG (default quality 75).
    Jpeg,
    /// TIFF.
    Tiff,
}

/// The checks `startLocalRender` applies to a non-empty file name.
///
/// # Errors
/// Code 3 as described on [`Rendering::start_local_render`].
pub fn validate_render_path(filename: &str) -> ApiResult<ImageFormat> {
    if filename.ends_with(['/', '\\']) {
        return Err(ApiError::bad_call("the path has no file name"));
    }
    let path = Path::new(filename);
    let Some(name) = path.file_name().and_then(|n| n.to_str()) else {
        return Err(ApiError::bad_call("the path has no file name"));
    };
    if name.is_empty() || name.contains('\0') {
        return Err(ApiError::bad_call("the file name is not valid"));
    }
    let folder = match path.parent() {
        Some(p) if !p.as_os_str().is_empty() => p.to_path_buf(),
        _ => PathBuf::from("."),
    };
    let meta = std::fs::metadata(&folder)
        .map_err(|_| ApiError::bad_call("the output folder does not exist"))?;
    if !meta.is_dir() {
        return Err(ApiError::bad_call("the output folder does not exist"));
    }
    if meta.permissions().readonly() {
        return Err(ApiError::bad_call("the output folder is not writable"));
    }
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_lowercase)
        .unwrap_or_default();
    match ext.as_str() {
        "png" => Ok(ImageFormat::Png),
        "jpg" | "jpeg" => Ok(ImageFormat::Jpeg),
        "tiff" => Ok(ImageFormat::Tiff),
        _ => Err(ApiError::bad_call(
            "the file extension must be .png, .jpg, .jpeg or .tiff",
        )),
    }
}

/// A queued local render: what the render process needs.
#[derive(Clone, Debug, PartialEq)]
pub struct LocalRenderRequest {
    /// Output path.
    pub path: PathBuf,
    /// Output format.
    pub format: ImageFormat,
    /// Width (px).
    pub width: i32,
    /// Height (px).
    pub height: i32,
    /// Quality (25..100).
    pub quality: i32,
    /// Transparent background.
    pub transparent: bool,
    /// Camera, `None` for the active viewport camera.
    pub camera: Option<CameraPose>,
}

/// The status record the render host keeps per job.
#[derive(Clone, Debug, PartialEq)]
pub struct JobStatus {
    /// `Queued`, `InProgress`, `Complete`, `Canceled`, `Error` or anything else.
    pub status: String,
    /// The progress number, when present.
    pub progress: Option<f64>,
}

/// A handle on a queued render.
#[derive(Clone, Debug, PartialEq)]
pub struct RenderFuture {
    job: u64,
    created: Duration,
    width: i32,
    height: i32,
    filename: String,
}

impl RenderFuture {
    /// A future for a job, created at time `created` on the caller's monotonic clock.
    #[must_use]
    pub fn new(job: u64, request: &LocalRenderRequest, created: Duration) -> Self {
        Self {
            job,
            created,
            width: request.width,
            height: request.height,
            filename: request.path.to_string_lossy().into_owned(),
        }
    }

    /// The job id.
    #[must_use]
    pub const fn job(&self) -> u64 {
        self.job
    }

    /// `imageWidth`.
    #[must_use]
    pub const fn image_width(&self) -> i32 {
        self.width
    }

    /// `imageHeight`.
    #[must_use]
    pub const fn image_height(&self) -> i32 {
        self.height
    }

    /// `filename`: the output path.
    #[must_use]
    pub fn filename(&self) -> &str {
        &self.filename
    }

    fn within_grace(&self, now: Duration) -> bool {
        now.saturating_sub(self.created) < JOB_GRACE
    }

    /// `progress`: 1.0 when complete; the progress number while in progress (0.0 when
    /// missing, 0.5 when above 1.0); any other status reads as a missing job — 0.0 within
    /// five seconds of the future's creation, an error after.
    ///
    /// # Errors
    /// Code 3 for a missing, cancelled, failed or unknown job after the grace period.
    pub fn progress(&self, status: Option<&JobStatus>, now: Duration) -> ApiResult<f64> {
        match status.map(|s| s.status.as_str()) {
            Some("Complete") => Ok(1.0),
            Some("InProgress") => {
                let p = status.and_then(|s| s.progress).unwrap_or(0.0);
                Ok(if p > 1.0 { 0.5 } else { p })
            }
            _ if self.within_grace(now) => Ok(0.0),
            _ => Err(ApiError::bad_call("the render job was not found")),
        }
    }

    /// `renderState`: queued, in progress, complete map to their states; cancelled and
    /// error to failed; anything else reads as processing within five seconds of the
    /// future's creation, an error after.
    ///
    /// # Errors
    /// Code 3 for a missing or unknown job after the grace period.
    pub fn render_state(
        &self,
        status: Option<&JobStatus>,
        now: Duration,
    ) -> ApiResult<LocalRenderState> {
        match status.map(|s| s.status.as_str()) {
            Some("Queued") => Ok(LocalRenderState::Queued),
            Some("InProgress") => Ok(LocalRenderState::Processing),
            Some("Complete") => Ok(LocalRenderState::Finished),
            Some("Canceled" | "Error") => Ok(LocalRenderState::Failed),
            _ if self.within_grace(now) => Ok(LocalRenderState::Processing),
            _ => Err(ApiError::bad_call("the render job was not found")),
        }
    }
}

/// The output format the render process derives from a file name: the extension is
/// lower-cased, an embedded `_alpha` marker is removed and turns alpha on, unknown
/// extensions fall back to PNG. Returns the format and the alpha flag.
#[must_use]
pub fn process_output_format(path: &Path) -> (ImageFormat, bool) {
    let ext = path
        .extension()
        .and_then(|e| e.to_str())
        .map(str::to_lowercase)
        .unwrap_or_default();
    let alpha = ext.contains("_alpha");
    let ext = ext.replace("_alpha", "");
    let format = match ext.as_str() {
        "jpg" | "jpeg" => ImageFormat::Jpeg,
        "tif" | "tiff" => ImageFormat::Tiff,
        _ => ImageFormat::Png,
    };
    (format, alpha)
}

/// Size of the optional preview: scaled so the longer side is 800 px when it exceeds 800
/// (`(int)(side · 800 / longer + 0.5)` per axis), else unchanged.
#[must_use]
pub fn preview_size(width: i32, height: i32) -> (i32, i32) {
    let longer = width.max(height);
    if longer <= PREVIEW_SIDE {
        return (width, height);
    }
    let s =
        |side: i32| (f64::from(side) * f64::from(PREVIEW_SIDE) / f64::from(longer) + 0.5) as i32;
    (s(width), s(height))
}

/// The centred source rectangle `(x, y, w, h)` cut out before resampling to a target size:
/// the largest one with the target's aspect ratio.
#[must_use]
pub fn centered_crop(src_w: i32, src_h: i32, dst_w: i32, dst_h: i32) -> (i32, i32, i32, i32) {
    let scale = (f64::from(src_w) / f64::from(dst_w)).min(f64::from(src_h) / f64::from(dst_h));
    let cw = ((f64::from(dst_w) * scale + 0.5) as i32).clamp(0, src_w);
    let ch = ((f64::from(dst_h) * scale + 0.5) as i32).clamp(0, src_h);
    let x = ((src_w - cw) / 2).clamp(0, src_w);
    let y = ((src_h - ch) / 2).clamp(0, src_h);
    (x, y, cw, ch)
}

/// One framebuffer channel to 8 bits: `(uint8)(int)(v · 255 + 0.5)` with no clamping, so
/// out-of-range values wrap.
#[must_use]
pub fn channel_to_u8(v: f32) -> u8 {
    let i = (f64::from(v) * 255.0 + 0.5) as i32;
    i as u8
}

/// Converts an RGBA float framebuffer (row 0 first) to 8-bit BGR or BGRA scanlines in the
/// order the image encoder stores them: framebuffer row 0 becomes the bottom row.
#[must_use]
pub fn framebuffer_to_scanlines(rgba: &[f32], width: usize, height: usize, alpha: bool) -> Vec<u8> {
    let channels = if alpha { 4 } else { 3 };
    let mut out = vec![0u8; width * height * channels];
    for row in 0..height {
        let dst_row = height - 1 - row;
        for col in 0..width {
            let s = (row * width + col) * 4;
            let d = (dst_row * width + col) * channels;
            if s + 3 >= rgba.len() {
                continue;
            }
            out[d] = channel_to_u8(rgba[s + 2]);
            out[d + 1] = channel_to_u8(rgba[s + 1]);
            out[d + 2] = channel_to_u8(rgba[s]);
            if alpha {
                out[d + 3] = channel_to_u8(rgba[s + 3]);
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::host::FixedView;
    use cw_math::Vector3;

    fn rendering() -> Rendering {
        let scene = SceneSettings::constructed(Vector3::Z);
        let view = FixedView {
            width: 1200,
            height: 600,
        };
        Rendering::new(&scene, Some(&view)).unwrap()
    }

    #[test]
    fn construction_defaults() {
        let scene = SceneSettings::constructed(Vector3::Z);
        assert_eq!(Rendering::new(&scene, None).unwrap_err().code_value(), 3);
        let r = rendering();
        assert_eq!(r.resolution(), RenderResolution::Custom);
        assert_eq!(r.render_quality(), 75);
        assert!(!r.is_background_transparent());
        assert_eq!((r.resolution_width(), r.resolution_height()), (1200, 600));
        assert_eq!(r.aspect_ratio(), RenderAspectRatio::CurrentViewport);
    }

    #[test]
    fn aspect_changes_height_without_bounds() {
        let mut r = rendering();
        r.set_aspect_ratio(3, None).unwrap();
        assert_eq!(r.resolution_height(), 675);
        r.set_resolution(0).unwrap();
        r.set_aspect_ratio(5, None).unwrap();
        // 800 / 0.8 = 1000; the preset id is not reset.
        assert_eq!(r.resolution_height(), 1000);
        assert_eq!(r.resolution(), RenderResolution::Web800x600);
        assert_eq!(r.set_aspect_ratio(0, None).unwrap_err().code_value(), 3);
        assert_eq!(r.aspect_ratio(), RenderAspectRatio::Portrait4to5);
        let flat = FixedView {
            width: 10,
            height: 0,
        };
        assert_eq!(
            r.set_aspect_ratio(0, Some(&flat)).unwrap_err().code_value(),
            2
        );
        assert!(r.set_aspect_ratio(7, None).is_err());
        r.set_aspect_ratio(6, None).unwrap();
        assert_eq!(r.resolution_height(), 1000);
    }

    #[test]
    fn presets_force_aspect() {
        let mut r = rendering();
        r.set_resolution(5).unwrap();
        assert_eq!((r.resolution_width(), r.resolution_height()), (960, 640));
        assert_eq!(r.aspect_ratio(), RenderAspectRatio::Custom);
        r.set_resolution(16).unwrap();
        assert_eq!(r.aspect_ratio(), RenderAspectRatio::Widescreen16to9);
        r.set_resolution(17).unwrap();
        assert_eq!((r.resolution_width(), r.resolution_height()), (1920, 1080));
        assert!(r.set_resolution(18).is_err());
        assert!(r.set_resolution(-1).is_err());
    }

    #[test]
    fn dimension_setters_couple_and_check_bounds() {
        let mut r = rendering();
        r.set_resolution(1).unwrap();
        r.set_resolution_width(1000, None).unwrap();
        assert_eq!(r.resolution_height(), 750);
        assert_eq!(r.resolution(), RenderResolution::Custom);
        // 4000 / (4/3) is fine, height 3001 would need width 4002.
        assert!(r.set_resolution_height(3001, None).is_err());
        assert_eq!((r.resolution_width(), r.resolution_height()), (1000, 750));
        assert!(r.set_resolution_width(107, None).is_err());
        r.set_aspect_ratio(6, None).unwrap();
        r.set_resolution_height(4000, None).unwrap();
        assert_eq!((r.resolution_width(), r.resolution_height()), (1000, 4000));
        r.set_aspect_ratio(0, None).unwrap_err();
        assert!(r.set_render_quality(24).is_err());
        r.set_render_quality(100).unwrap();
    }

    #[test]
    fn render_path_rules() {
        let dir = std::env::temp_dir().join(format!("cw-render-out-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let ok = |n: &str| validate_render_path(dir.join(n).to_str().unwrap());
        assert_eq!(ok("a.PNG").unwrap(), ImageFormat::Png);
        assert_eq!(ok("a.Jpeg").unwrap(), ImageFormat::Jpeg);
        assert_eq!(ok("a.tiff").unwrap(), ImageFormat::Tiff);
        assert!(ok("a.tif").is_err());
        assert!(ok("a").is_err());
        assert!(validate_render_path(&format!("{}/", dir.display())).is_err());
        assert!(validate_render_path(dir.join("missing/a.png").to_str().unwrap()).is_err());
        let r = rendering();
        let req = r.start_local_render("", None, &dir.join("design")).unwrap();
        assert_eq!(req.path, dir.join("design.png"));
        assert_eq!(req.format, ImageFormat::Png);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    #[test]
    fn future_status_mapping_and_grace() {
        let r = rendering();
        let req = r.start_local_render("", None, Path::new("x")).unwrap();
        let f = RenderFuture::new(7, &req, Duration::from_secs(100));
        let early = Duration::from_secs(104);
        let late = Duration::from_secs(105);
        assert_eq!(f.progress(None, early), Ok(0.0));
        assert!(f.progress(None, late).is_err());
        assert_eq!(
            f.render_state(None, early),
            Ok(LocalRenderState::Processing)
        );
        assert!(f.render_state(None, late).is_err());
        let st = |s: &str, p| JobStatus {
            status: s.into(),
            progress: p,
        };
        assert_eq!(
            f.progress(Some(&st("InProgress", Some(1.5))), late),
            Ok(0.5)
        );
        assert_eq!(f.progress(Some(&st("InProgress", None)), late), Ok(0.0));
        assert_eq!(f.progress(Some(&st("Complete", Some(0.2))), late), Ok(1.0));
        assert!(f.progress(Some(&st("Canceled", None)), late).is_err());
        assert_eq!(
            f.render_state(Some(&st("Error", None)), late),
            Ok(LocalRenderState::Failed)
        );
        assert_eq!(
            f.render_state(Some(&st("Queued", None)), late),
            Ok(LocalRenderState::Queued)
        );
        assert_eq!(f.image_width(), 1200);
    }

    #[test]
    fn process_output_rules() {
        assert_eq!(
            process_output_format(Path::new("a.JPG")),
            (ImageFormat::Jpeg, false)
        );
        assert_eq!(
            process_output_format(Path::new("a.png_alpha")),
            (ImageFormat::Png, true)
        );
        assert_eq!(
            process_output_format(Path::new("a.tif")),
            (ImageFormat::Tiff, false)
        );
        assert_eq!(
            process_output_format(Path::new("a.bmp")),
            (ImageFormat::Png, false)
        );
        assert_eq!(preview_size(1920, 1080), (800, 450));
        assert_eq!(preview_size(640, 480), (640, 480));
        assert_eq!(preview_size(1000, 3), (800, 2));
        assert_eq!(centered_crop(1920, 1080, 160, 160), (420, 0, 1080, 1080));
        assert_eq!(centered_crop(160, 160, 160, 160), (0, 0, 160, 160));
        assert_eq!(channel_to_u8(1.0), 255);
        assert_eq!(channel_to_u8(0.5), 128);
        // No clamping: 1.5 wraps.
        assert_eq!(channel_to_u8(1.5), ((1.5f64 * 255.0 + 0.5) as i32) as u8);
        let fb = [1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.5];
        let lines = framebuffer_to_scanlines(&fb, 1, 2, true);
        // Row 0 (red) is the bottom scanline, stored BGRA.
        assert_eq!(&lines[4..8], &[0, 0, 255, 255]);
        assert_eq!(&lines[0..4], &[255, 0, 0, 128]);
    }
}
