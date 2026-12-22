//! In-canvas rendering (`RenderManager.inCanvasRendering`) and its completion event.
//!
//! The resolution limit and the quality of the in-canvas ray tracer are process-wide
//! settings shared by every open document, so they live in [`RapidRenderSettings`], one
//! instance per process. The render itself runs in the application's graphics layer,
//! which reports elapsed time, iterations and completion back through this model.

use std::sync::Mutex;

use crate::error::{ApiError, ApiResult};

/// The process-wide in-canvas renderer settings.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RapidRenderSettings {
    /// Whether the renderer is active: progress reports may complete a render only while it
    /// is. A new process starts active.
    pub active: bool,
    /// Advanced mode (the default); fast mode never completes.
    pub advanced: bool,
    /// Resolution limit as a fraction of the full resolution (0.2..1).
    pub resolution_fraction: f32,
    /// Requested quality (0..1).
    pub quality: f32,
}

/// The settings of a new process.
pub const RAPID_RENDER_DEFAULTS: RapidRenderSettings = RapidRenderSettings {
    active: true,
    advanced: true,
    resolution_fraction: 1.0,
    quality: 0.75,
};

static SETTINGS: Mutex<RapidRenderSettings> = Mutex::new(RAPID_RENDER_DEFAULTS);

/// The current process-wide settings.
#[must_use]
pub fn rapid_render_settings() -> RapidRenderSettings {
    *SETTINGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn update_settings(f: impl FnOnce(&mut RapidRenderSettings)) {
    let mut s = SETTINGS
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    f(&mut s);
}

/// Id of a registered render event handler.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct HandlerId(u64);

/// Arguments of the render-complete event: the viewport that rendered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RenderEventArgs {
    /// The viewport id (owned by the graphics layer).
    pub viewport: u64,
}

type Handler = Box<dyn FnMut(&RenderEventArgs)>;

/// `RenderEvent`: handlers are notified in registration order.
#[derive(Default)]
pub struct RenderEvent {
    handlers: Vec<(HandlerId, Handler)>,
    next: u64,
}

impl std::fmt::Debug for RenderEvent {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RenderEvent")
            .field("handlers", &self.handlers.len())
            .finish()
    }
}

impl RenderEvent {
    /// `add(handler)`.
    pub fn add(&mut self, handler: impl FnMut(&RenderEventArgs) + 'static) -> HandlerId {
        self.next += 1;
        let id = HandlerId(self.next);
        self.handlers.push((id, Box::new(handler)));
        id
    }

    /// `remove(handler)`: false when it was not registered.
    pub fn remove(&mut self, id: HandlerId) -> bool {
        let before = self.handlers.len();
        self.handlers.retain(|(h, _)| *h != id);
        before != self.handlers.len()
    }

    /// Notifies every handler.
    pub fn fire(&mut self, args: &RenderEventArgs) {
        for (_, h) in &mut self.handlers {
            h(args);
        }
    }
}

/// The in-canvas render session of a design's active viewport.
#[derive(Debug, Default)]
pub struct InCanvasRendering {
    lock_view: bool,
    started: bool,
    elapsed: i32,
    iterations: i32,
    convergence: i32,
    viewport: u64,
    image_size: (i32, i32),
    /// `renderComplete`.
    pub render_complete: RenderEvent,
}

impl InCanvasRendering {
    /// A stopped session.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `lockView`.
    #[must_use]
    pub const fn lock_view(&self) -> bool {
        self.lock_view
    }

    /// `lockView` (set).
    pub fn set_lock_view(&mut self, v: bool) -> bool {
        self.lock_view = v;
        true
    }

    /// `limitResolution` (percent), from the process-wide setting.
    #[must_use]
    pub fn limit_resolution(&self) -> f64 {
        f64::from(rapid_render_settings().resolution_fraction) * 100.0
    }

    /// `limitResolution` (set): 20..=100 percent, stored as a fraction process-wide.
    ///
    /// # Errors
    /// Code 3 outside the range.
    pub fn set_limit_resolution(&mut self, percent: f64) -> ApiResult<bool> {
        if !(20.0..=100.0).contains(&percent) {
            return Err(ApiError::bad_call(
                "the resolution limit must be between 20 and 100 percent",
            ));
        }
        update_settings(|s| s.resolution_fraction = (percent / 100.0) as f32);
        Ok(true)
    }

    /// `isAdvanced`, from the process-wide setting: false = fast (never completes), true =
    /// advanced (completes at the requested quality and fires `renderComplete`).
    #[must_use]
    pub fn is_advanced(&self) -> bool {
        rapid_render_settings().advanced
    }

    /// `isAdvanced` (set), process-wide.
    pub fn set_advanced(&mut self, v: bool) -> bool {
        update_settings(|s| s.advanced = v);
        true
    }

    /// `start(renderQuality)`: 0..=1. The quality is written process-wide (32-bit) and the
    /// renderer is made active; the elapsed time and iteration count keep their last
    /// reported values until the renderer reports again.
    ///
    /// # Errors
    /// Code 3 outside the range.
    pub fn start(
        &mut self,
        quality: f64,
        viewport: u64,
        image_size: (i32, i32),
    ) -> ApiResult<bool> {
        if !(0.0..=1.0).contains(&quality) {
            return Err(ApiError::bad_call(
                "the render quality must be between 0 and 1",
            ));
        }
        update_settings(|s| {
            s.quality = quality as f32;
            s.active = true;
        });
        self.started = true;
        self.viewport = viewport;
        self.image_size = image_size;
        Ok(true)
    }

    /// `stop()`: the renderer becomes inactive process-wide.
    pub fn stop(&mut self) -> bool {
        update_settings(|s| s.active = false);
        self.started = false;
        true
    }

    /// Whether this session was started and not stopped since.
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.started
    }

    /// `elapsedTime` (s), as last reported.
    #[must_use]
    pub const fn elapsed_time(&self) -> i32 {
        self.elapsed
    }

    /// `iterations`, as last reported.
    #[must_use]
    pub const fn iterations(&self) -> i32 {
        self.iterations
    }

    /// The image size `saveImage` writes (the session's current image size).
    #[must_use]
    pub const fn image_size(&self) -> (i32, i32) {
        self.image_size
    }

    /// Progress report from the renderer: the convergence index (percent), the elapsed
    /// time (s) and the iteration count. They are always recorded (iterations truncated).
    /// While the renderer is active in advanced mode and the requested quality is at most
    /// the convergence index / 100 (the 32-bit values compared in f64), the renderer becomes inactive and
    /// `renderComplete` fires once.
    pub fn report_progress(&mut self, convergence: i32, elapsed: i32, iterations: f32) {
        self.convergence = convergence;
        self.elapsed = elapsed;
        self.iterations = iterations as i32;
        let s = rapid_render_settings();
        if s.active && s.advanced && f64::from(s.quality) <= f64::from(convergence as f32) / 100.0 {
            update_settings(|s| s.active = false);
            let args = RenderEventArgs {
                viewport: self.viewport,
            };
            self.render_complete.fire(&args);
        }
    }
}

/// Serialises tests that touch the process-wide settings and resets them to the defaults
/// of a new process.
#[cfg(test)]
pub(crate) fn settings_test_guard() -> std::sync::MutexGuard<'static, ()> {
    static LOCK: Mutex<()> = Mutex::new(());
    let guard = LOCK
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    update_settings(|s| *s = RAPID_RENDER_DEFAULTS);
    guard
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::Cell;
    use std::rc::Rc;

    #[test]
    fn ranges_and_process_wide_settings() {
        let _g = settings_test_guard();
        let mut a = InCanvasRendering::new();
        let b = InCanvasRendering::new();
        // A new process: advanced, full resolution, quality 0.75.
        assert!(b.is_advanced());
        assert_eq!(b.limit_resolution(), 100.0);
        assert_eq!(rapid_render_settings().quality, 0.75);
        assert!(a.set_limit_resolution(19.99).is_err());
        assert!(a.set_limit_resolution(100.01).is_err());
        assert!(a.set_limit_resolution(f64::NAN).is_err());
        a.set_limit_resolution(33.0).unwrap();
        // Shared by every session, stored as a 32-bit fraction.
        assert_eq!(b.limit_resolution(), f64::from(0.33f32) * 100.0);
        a.set_advanced(false);
        assert!(!b.is_advanced());
        assert!(a.start(1.5, 1, (100, 100)).is_err());
        a.start(0.3, 1, (100, 100)).unwrap();
        assert_eq!(rapid_render_settings().quality, 0.3f32);
    }

    #[test]
    fn completion_fires_once_in_advanced_mode() {
        let _g = settings_test_guard();
        let mut r = InCanvasRendering::new();
        let count = Rc::new(Cell::new(0));
        let c = count.clone();
        let h = r.render_complete.add(move |args| {
            assert_eq!(args.viewport, 9);
            c.set(c.get() + 1);
        });
        r.set_advanced(false);
        r.start(0.5, 9, (640, 480)).unwrap();
        r.report_progress(100, 3, 10.0);
        assert_eq!(count.get(), 0, "fast mode never completes");
        r.set_advanced(true);
        r.report_progress(49, 4, 15.0);
        assert_eq!(count.get(), 0, "below the requested quality");
        r.report_progress(50, 5, 20.9);
        r.report_progress(60, 6, 21.0);
        assert_eq!(count.get(), 1);
        // Reports are recorded even after completion; iterations are truncated.
        assert_eq!((r.elapsed_time(), r.iterations()), (6, 21));
        assert!(r.render_complete.remove(h));
        assert!(!r.render_complete.remove(h));
    }
}
