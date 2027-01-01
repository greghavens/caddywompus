//! In-canvas rendering and Capture Image.
//!
//! While in-canvas rendering is on, a worker traces the visible bodies as the viewport shows
//! them and the canvas shows its picture, better with every pass. A change of the view, the
//! model or the scene starts it over. In Advanced mode it rests at the chosen quality, which
//! can be raised to go on; in Fast mode it goes on until it is stopped. It belongs to the
//! active viewport of the document it was started in, and ends when that leaves the Render
//! workspace.

use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;

use cw_render::render::in_canvas::{InCanvasRendering, rapid_render_settings};
use cw_render::render::rendering::ImageFormat;
use cw_render::render::trace::render::{self, Image, Options};
use cw_render::render::trace::scene::Scene;
use eframe::egui;

use crate::camera::Camera;
use crate::documents::RENDER_WORKSPACE;
use crate::shell::Shell;

/// The commands handled here.
const IDS: [&str; 4] = [
    "InCanvasRenderCommand",
    "InCanvasRenderStopCommand",
    "InCanvasRenderSettingsCommand",
    "SaveAsImageCommand",
];

/// How long the view and the model must rest before a trace of them starts.
const REST: std::time::Duration = std::time::Duration::from_millis(250);

/// The file types Capture Image writes: the name shown, the extension and the format.
const FILES: [(&str, &str, ImageFormat); 3] = [
    ("SaveImageAsPNG", "png", ImageFormat::Png),
    ("SaveImageAsJPG", "jpg", ImageFormat::Jpeg),
    ("SaveImageAsTIFF", "tif", ImageFormat::Tiff),
];

/// What the worker has to show.
#[derive(Default)]
struct Shared {
    /// The newest picture, until the canvas takes it.
    picture: Option<Image>,
    progress: Option<Passes>,
    /// Why nothing can be traced.
    failure: Option<String>,
}

/// Where a trace stands.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Passes {
    iterations: u32,
    /// The quality reached, a share.
    reached: f32,
    /// Time spent tracing, without pauses.
    seconds: u64,
}

/// What the window tells the worker while it traces.
struct Wishes {
    cancel: AtomicBool,
    paused: AtomicBool,
    /// The quality to rest at, as the bits of a share; above 1 for none.
    quality: AtomicU32,
}

impl Wishes {
    fn quality(&self) -> f32 {
        f32::from_bits(self.quality.load(Ordering::Relaxed))
    }

    fn cancelled(&self) -> bool {
        self.cancel.load(Ordering::Relaxed)
    }

    /// Whether a trace that has reached a quality rests now.
    fn rests(&self, reached: Option<f32>) -> bool {
        self.paused.load(Ordering::Relaxed) || reached.is_some_and(|r| r >= self.quality())
    }
}

/// The share of the best quality a noise ratio (dB) stands for.
fn quality_of(pnr: f32) -> f32 {
    ((pnr - render::pnr_from_percent(0.0))
        / (render::pnr_from_percent(100.0) - render::pnr_from_percent(0.0)))
    .clamp(0.0, 1.0)
}

/// A trace under way.
struct Worker {
    shared: Arc<Mutex<Shared>>,
    wishes: Arc<Wishes>,
    thread: JoinHandle<()>,
}

impl Worker {
    /// Traces the scene `make` gives at `size`, resting at `quality` (a share; above 1 never),
    /// once the `earlier` ones, told to stop, have ended: two never run at a time.
    fn start(
        earlier: Vec<JoinHandle<()>>,
        make: impl FnOnce() -> Result<Scene, String> + Send + 'static,
        size: (u32, u32),
        quality: f32,
        wake: impl Fn() + Send + 'static,
    ) -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let wishes = Arc::new(Wishes {
            cancel: AtomicBool::new(false),
            paused: AtomicBool::new(false),
            quality: AtomicU32::new(quality.to_bits()),
        });
        let (theirs, told) = (Arc::clone(&shared), Arc::clone(&wishes));
        let thread = std::thread::spawn(move || {
            for e in earlier {
                let _ = e.join();
            }
            if told.cancelled() {
                return;
            }
            let lock = || theirs.lock().unwrap_or_else(PoisonError::into_inner);
            let scene = match make() {
                Ok(scene) => scene,
                Err(e) => {
                    lock().failure = Some(e);
                    wake();
                    return;
                }
            };
            let options = Options {
                width: size.0 as usize,
                height: size.1 as usize,
                target_pnr: render::pnr_from_percent(100.0),
                noise_reduction: 1.0,
                max_runtime: None,
                seed: 1,
                endless: true,
            };
            let mut paused = std::time::Duration::ZERO;
            // It rests or goes on; only being told to ends it.
            render::render_watched(&scene, &options, &told.cancel, &mut |p, picture| {
                let reached = (p.pnr > 0.0).then(|| quality_of(p.pnr));
                let passes = Passes {
                    iterations: p.iterations,
                    reached: reached.unwrap_or(0.0),
                    seconds: p.elapsed.saturating_sub(paused).as_secs(),
                };
                let mut rests = told.rests(reached);
                let wanted = {
                    let mut s = lock();
                    s.progress = Some(passes);
                    s.picture.is_none() || rests
                };
                if wanted {
                    // A picture to rest at is a finished one.
                    let made = picture(if rests { 1.0 } else { 0.0 });
                    if let Some(made) = made {
                        lock().picture = Some(made);
                    }
                }
                wake();
                let since = std::time::Instant::now();
                while rests && !told.cancelled() {
                    std::thread::sleep(std::time::Duration::from_millis(20));
                    rests = told.rests(reached);
                }
                paused += since.elapsed();
                !told.cancelled()
            });
        });
        Self {
            shared,
            wishes,
            thread,
        }
    }
}

/// An image that is being written.
struct Saving {
    number: u64,
    /// What the status says meanwhile.
    says: String,
    /// What came of it.
    told: std::sync::mpsc::Receiver<Result<String, String>>,
}

/// The in-canvas rendering of the window.
#[derive(Default)]
pub(crate) struct InCanvas {
    session: InCanvasRendering,
    /// What the running or finished picture shows; changes start it over.
    key: String,
    /// When that changed last, until the trace of it starts.
    changed: Option<std::time::Instant>,
    meshes: Option<std::rc::Rc<crate::bodies::BodyMeshes>>,
    worker: Option<Worker>,
    /// Traces told to stop that may not have ended yet.
    retired: Vec<JoinHandle<()>>,
    /// The document it was started in.
    document: Option<crate::documents::DocId>,
    picture: Option<(Image, egui::TextureHandle)>,
    progress: Option<Passes>,
    /// The camera held while the view is locked.
    held: Option<Camera>,
    settings_open: bool,
    capture: Option<CaptureDialog>,
    /// The images being written, one after the other: what the status says of each until it
    /// is told what came of it.
    saving: Vec<Saving>,
    /// The number of the last image asked for.
    asked: u64,
    /// What went wrong with images, shown until it is closed.
    unsaved: Vec<String>,
    /// The thread that writes the last of them.
    writer: Option<JoinHandle<()>>,
}

impl InCanvas {
    /// Tells the trace to stop; the next one starts when it has.
    fn retire(&mut self) {
        if let Some(w) = self.worker.take() {
            w.wishes.cancel.store(true, Ordering::Relaxed);
            self.retired.push(w.thread);
        }
        self.retired.retain(|t| !t.is_finished());
        self.progress = None;
        self.picture = None;
    }
}

impl Drop for InCanvas {
    fn drop(&mut self) {
        self.retire();
    }
}

/// The sizes Capture Image offers besides the viewport's and a typed one.
const SIZES: [(&str, u32, u32); 9] = [
    ("256 x 256 (1:1)", 256, 256),
    ("512 x 512 (1:1)", 512, 512),
    ("1024 x 1024 (1:1)", 1024, 1024),
    ("640 x 480 (4:3)", 640, 480),
    ("800 x 600 (4:3)", 800, 600),
    ("1024 x 768 (4:3)", 1024, 768),
    ("1280 x 1024 (4:3)", 1280, 1024),
    ("1280 x 720 (16:9)", 1280, 720),
    ("1920 x 1080 (16:9)", 1920, 1080),
];

/// How the size of a captured image is chosen.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ImageSize {
    /// The viewport's.
    Viewport,
    /// One of [`SIZES`].
    Preset(usize),
    /// A typed one.
    Custom,
}

impl ImageSize {
    const fn name(self) -> &'static str {
        match self {
            Self::Viewport => "Current Document Window Size",
            Self::Preset(i) => SIZES[i].0,
            Self::Custom => "Custom",
        }
    }
}

/// The Capture Image dialog.
#[derive(Clone, Debug, PartialEq)]
struct CaptureDialog {
    size: ImageSize,
    /// The typed size.
    width: String,
    height: String,
    /// Whether the typed sides keep the viewport's proportions.
    locked: bool,
    transparent: bool,
    smooth: bool,
}

impl CaptureDialog {
    /// Keeps the other side in the viewport's proportions after one was typed.
    fn follow(&mut self, width_typed: bool, viewport: (u32, u32)) {
        if !self.locked {
            return;
        }
        let share = f64::from(viewport.0) / f64::from(viewport.1.max(1));
        let (from, to, by) = if width_typed {
            (&self.width, &mut self.height, 1.0 / share)
        } else {
            (&self.height, &mut self.width, share)
        };
        if let Ok(v) = from.trim().parse::<u32>() {
            *to = (f64::from(v) * by).round().max(1.0).to_string();
        }
    }

    /// The size that is written unless it is a typed one: the `traced` picture's own, or what
    /// the choice comes to. The typed one is kept for when it is chosen again.
    fn shown(&self, traced: Option<(u32, u32)>, viewport: (u32, u32)) -> Option<(String, String)> {
        let given = traced.or_else(|| match self.size {
            ImageSize::Custom => None,
            _ => self.pixels(viewport).ok(),
        });
        given.map(|(w, h)| (w.to_string(), h.to_string()))
    }

    /// The image's size in pixels.
    fn pixels(&self, viewport: (u32, u32)) -> Result<(u32, u32), String> {
        let side = |t: &str| {
            (t.trim().parse::<u32>().ok())
                .filter(|v| (1..=4096).contains(v))
                .ok_or_else(|| "The image size must be 1 to 4096 pixels".to_owned())
        };
        match self.size {
            ImageSize::Viewport => Ok((viewport.0.clamp(1, 4096), viewport.1.clamp(1, 4096))),
            ImageSize::Preset(i) => Ok((SIZES[i].1, SIZES[i].2)),
            ImageSize::Custom => Ok((side(&self.width)?, side(&self.height)?)),
        }
    }
}

/// A picture asked of the canvas: where to write it and how.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CaptureRequest {
    path: std::path::PathBuf,
    size: (u32, u32),
    transparent: bool,
    smooth: bool,
}

/// The format a file name asks for: only these three endings are known.
fn format_of(path: &Path) -> Option<ImageFormat> {
    let ext = path.extension()?.to_str()?.to_ascii_lowercase();
    FILES.iter().find(|f| f.1 == ext).map(|f| f.2)
}

/// The file an image goes to: a name without one of the known endings gets that of a PNG
/// file added.
fn image_path(path: &Path) -> std::path::PathBuf {
    if format_of(path).is_some() {
        return path.to_owned();
    }
    let mut name = path.as_os_str().to_owned();
    name.push(".png");
    name.into()
}

fn write_image(path: &Path, image: &Image, alpha: bool) -> Result<(), String> {
    let format = format_of(path).ok_or("The file must be a PNG, JPG or TIFF file")?;
    if image.rgba.is_empty() {
        return Err("The image is empty".to_owned());
    }
    // A JPG file has no transparency.
    let alpha = alpha && !matches!(format, ImageFormat::Jpeg);
    let dib = cw_render::render::queue::image_dib(image, alpha);
    let bytes = cw_render::render::encode::encode_straight(&dib, format);
    std::fs::write(path, bytes).map_err(|e| e.to_string())
}

/// Rows of RGBA bytes from the top as an image.
fn from_bytes((width, height): (u32, u32), rgba: &[u8]) -> Image {
    Image {
        width: width as usize,
        height: height as usize,
        rgba: rgba
            .as_chunks::<4>()
            .0
            .iter()
            .map(|p| p.map(|v| f32::from(v) / 255.0))
            .collect(),
    }
}

/// The image's pixels for the screen.
fn screen(image: &Image) -> egui::ColorImage {
    let pixels = image
        .rgba
        .iter()
        .map(|p| {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let c = p.map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8);
            egui::Color32::from_rgb(c[0], c[1], c[2])
        })
        .collect();
    egui::ColorImage::new([image.width, image.height], pixels)
}

impl Shell {
    /// Runs an in-canvas rendering or capture command; false for any other.
    pub(crate) fn run_in_canvas_command(&mut self, id: &str) -> bool {
        if !IDS.contains(&id) {
            return false;
        }
        match id {
            "InCanvasRenderCommand" if !self.in_canvas.session.is_running() => {
                let quality = f64::from(rapid_render_settings().quality);
                self.start_in_canvas(quality);
            }
            "InCanvasRenderCommand" | "InCanvasRenderStopCommand" => self.stop_in_canvas(),
            "InCanvasRenderSettingsCommand" => self.in_canvas.settings_open = true,
            _ => {
                let (w, h) = self.capture_size();
                self.in_canvas.capture = Some(CaptureDialog {
                    size: ImageSize::Viewport,
                    width: w.to_string(),
                    height: h.to_string(),
                    locked: true,
                    transparent: false,
                    smooth: true,
                });
            }
        }
        true
    }

    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    fn capture_size(&self) -> (u32, u32) {
        let side = |v: f64| v.round().max(1.0) as u32;
        match &self.in_canvas.picture {
            Some((p, _)) if self.in_canvas.session.is_running() => {
                (p.width as u32, p.height as u32)
            }
            _ => (side(self.rect.width), side(self.rect.height)),
        }
    }

    fn start_in_canvas(&mut self, quality: f64) {
        if !(self.app.documents.active()).is_some_and(|d| d.workspace == RENDER_WORKSPACE) {
            self.status = "In-canvas Render works in the Render workspace".to_owned();
            return;
        }
        if let Err(e) = self.in_canvas.session.start(quality, 0, (0, 0)) {
            self.status = e.to_string();
            return;
        }
        self.in_canvas.document = self.app.documents.active_id();
        self.in_canvas.key.clear();
        self.in_canvas.held = None;
    }

    fn stop_in_canvas(&mut self) {
        let c = &mut self.in_canvas;
        c.session.stop();
        c.retire();
        c.document = None;
        c.meshes = None;
        c.changed = None;
        c.held = None;
    }

    /// Whether the canvas shows a traced picture now, or is about to.
    fn in_canvas_shown(&self) -> bool {
        self.in_canvas.session.is_running()
    }

    /// Ends the rendering when its document is no longer the active one or has left the
    /// Render workspace.
    fn end_stray_rendering(&mut self) {
        let here = self.app.documents.active().is_some_and(|d| {
            Some(d.id()) == self.in_canvas.document && d.workspace == RENDER_WORKSPACE
        });
        if self.in_canvas_shown() && !here {
            self.stop_in_canvas();
        }
    }

    /// The camera kept while the view is locked and a picture is traced, for the active
    /// viewport; put back after every navigation.
    pub(crate) fn hold_view(&mut self) {
        if !self.in_canvas_shown() || !self.in_canvas.session.lock_view() {
            self.in_canvas.held = None;
            return;
        }
        if !self.pane_active
            || Some(self.app.documents.active_id()) != Some(self.in_canvas.document)
        {
            return;
        }
        if let Some(doc) = self.app.documents.active_mut() {
            doc.camera = *self.in_canvas.held.get_or_insert(doc.camera);
        }
    }

    /// Lets go of a locked view as another viewport becomes the active one: that one is
    /// locked as it is.
    pub(crate) fn release_view(&mut self) {
        self.in_canvas.held = None;
    }

    /// Shows the traced picture over `canvas` when in-canvas rendering is on; starts it over
    /// when what it shows has changed. Returns whether a picture is shown.
    pub(crate) fn in_canvas_picture(
        &mut self,
        painter: &egui::Painter,
        canvas: egui::Rect,
        meshes: &std::rc::Rc<crate::bodies::BodyMeshes>,
    ) -> bool {
        self.end_stray_rendering();
        if !self.in_canvas_shown() || !self.pane_active {
            return false;
        }
        let ctx = painter.ctx().clone();
        let settings = rapid_render_settings();
        let fine = f64::from(ctx.pixels_per_point()) * f64::from(settings.resolution_fraction);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let side = |v: f32| (f64::from(v) * fine).round().clamp(8.0, 8192.0) as u32;
        let size = (side(canvas.width()), side(canvas.height()));
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        let viewport = (
            canvas.width().max(1.0) as u32,
            canvas.height().max(1.0) as u32,
        );
        let Some(doc) = self.app.documents.active() else {
            return false;
        };
        let design = doc.design();
        let key = format!(
            "{:?}{size:?}{}{:?}{:?}{:?}{:?}",
            doc.camera,
            settings.advanced,
            doc.render.scene,
            doc.render.lights,
            design.solid_body_appearances(),
            design.component_material(design.root_component_key()).ok(),
        );
        let same = key == self.in_canvas.key
            && (self.in_canvas.meshes.as_ref()).is_some_and(|m| std::rc::Rc::ptr_eq(m, meshes));
        if !same {
            // Until things rest the canvas shows the bodies as usual.
            self.in_canvas.retire();
            self.in_canvas.key = key;
            self.in_canvas.meshes = Some(std::rc::Rc::clone(meshes));
            self.in_canvas.changed = Some(std::time::Instant::now());
        }
        if let Some(changed) = self.in_canvas.changed {
            let rested = changed.elapsed();
            if rested < REST {
                ctx.request_repaint_after(REST - rested);
                return false;
            }
            self.in_canvas.changed = None;
            let isolated = self.isolated.get(&doc.id());
            let shown = |body: Option<cw_design::types::BodyKey>, path: &[u64]| {
                isolated.is_none_or(|items| {
                    items.iter().any(|node| match node {
                        crate::browser::NodeKind::Body(k) => body == Some(*k),
                        crate::browser::NodeKind::Occurrence(p) => path.starts_with(p.indices()),
                        _ => false,
                    })
                })
            };
            match doc.traced_scene(viewport, size, &shown) {
                Ok(make) => {
                    let wake = ctx.clone();
                    let quality = if settings.advanced {
                        settings.quality
                    } else {
                        2.0
                    };
                    let earlier = std::mem::take(&mut self.in_canvas.retired);
                    self.in_canvas.worker =
                        Some(Worker::start(earlier, make, size, quality, move || {
                            wake.request_repaint();
                        }));
                }
                Err(e) => {
                    self.status = e.to_string();
                    self.stop_in_canvas();
                    return false;
                }
            }
        }
        let taken = self.in_canvas.worker.as_ref().map(|w| {
            let mut s = w.shared.lock().unwrap_or_else(PoisonError::into_inner);
            (s.picture.take(), s.progress, s.failure.take())
        });
        if let Some((picture, progress, failure)) = taken {
            if let Some(e) = failure {
                self.status = e;
                self.stop_in_canvas();
                return false;
            }
            if let Some(p) = progress {
                #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                self.in_canvas.session.report_progress(
                    (p.reached * 100.0) as i32,
                    p.seconds as i32,
                    p.iterations as f32,
                );
            }
            self.in_canvas.progress = progress;
            if let Some(image) = picture {
                let options = egui::TextureOptions::LINEAR;
                let texture = ctx.load_texture("in-canvas", screen(&image), options);
                self.in_canvas.picture = Some((image, texture));
            }
        }
        let Some((_, texture)) = &self.in_canvas.picture else {
            return false;
        };
        let whole = egui::Rect::from_min_max(egui::pos2(0.0, 0.0), egui::pos2(1.0, 1.0));
        painter.image(texture.id(), canvas, whole, egui::Color32::WHITE);
        true
    }

    /// The state of the trace, the settings dialog and the capture dialog.
    pub(crate) fn in_canvas_windows(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        self.end_stray_rendering();
        if self.in_canvas_shown() {
            self.in_canvas_state(ctx, canvas);
        }
        let (status, unsaved) = (&mut self.status, &mut self.in_canvas.unsaved);
        // The status speaks of the last one asked for.
        let last = self.in_canvas.asked;
        self.in_canvas
            .saving
            .retain(|Saving { number, says, told }| {
                match told.try_recv() {
                    Ok(outcome) => {
                        let said = match outcome {
                            Ok(saved) => saved,
                            Err(e) => {
                                unsaved.push(e.clone());
                                e
                            }
                        };
                        // Another command's message stays.
                        if *number == last && (status.is_empty() || status == says) {
                            *status = said;
                        }
                        // The message is drawn with the next frame.
                        ctx.request_repaint();
                        false
                    }
                    Err(e) => e == std::sync::mpsc::TryRecvError::Empty,
                }
            });
        self.unsaved_images(ctx, canvas);
        if self.in_canvas.settings_open {
            self.in_canvas_settings(ctx, canvas);
        }
        self.capture_window(ctx, canvas);
    }

    /// The images that could not be written and why, until the message is closed.
    fn unsaved_images(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        if self.in_canvas.unsaved.is_empty() {
            return;
        }
        let mut close = false;
        let title = crate::labels::label("lclzSaveAsImageCommandText");
        egui::Window::new(title)
            .id(egui::Id::unique("unsaved-images"))
            .collapsible(false)
            .resizable(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(canvas.center())
            .show(ctx, |ui| {
                for e in &self.in_canvas.unsaved {
                    ui.label(e);
                }
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    close = ui.button("Close").clicked();
                });
            });
        if close {
            self.in_canvas.unsaved.clear();
        }
    }

    /// The bar at the foot of the canvas: how far the trace is, pause and resume, the quality
    /// to rest at, and stop.
    fn in_canvas_state(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let text = self.in_canvas_text();
        let paused = (self.in_canvas.worker.as_ref())
            .is_some_and(|w| w.wishes.paused.load(Ordering::Relaxed));
        let advanced = self.in_canvas.session.is_advanced();
        let mut quality = rapid_render_settings().quality * 100.0;
        let (mut stop, mut toggle, mut chosen) = (false, false, false);
        egui::Window::new("in-canvas-state")
            .title_bar(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.left() + 8.0, canvas.bottom() - 40.0))
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    toggle = ui.button(if paused { "Resume" } else { "Pause" }).clicked();
                    ui.label(text);
                    if advanced {
                        let slider = egui::Slider::new(&mut quality, 0.0..=100.0).suffix(" %");
                        chosen = ui.add(slider).changed();
                    }
                    stop = ui.button("Stop").clicked();
                });
            });
        if chosen {
            self.set_in_canvas_quality(quality / 100.0);
        }
        if toggle && let Some(w) = &self.in_canvas.worker {
            w.wishes.paused.store(!paused, Ordering::Relaxed);
        }
        if stop {
            self.stop_in_canvas();
        }
    }

    /// Sets the quality to rest at, also of a trace under way: it goes on when it has not
    /// reached it yet, and rests when it has.
    fn set_in_canvas_quality(&mut self, quality: f32) {
        let s = &mut self.in_canvas.session;
        let running = s.is_running();
        let _ = s.start(f64::from(quality), 0, (0, 0));
        if !running {
            s.stop();
        }
        if s.is_advanced()
            && let Some(w) = &self.in_canvas.worker
        {
            w.wishes.quality.store(quality.to_bits(), Ordering::Relaxed);
        }
    }

    fn in_canvas_text(&self) -> String {
        let advanced = self.in_canvas.session.is_advanced();
        let mode = if advanced { "Advanced" } else { "Fast" };
        let Some(p) = &self.in_canvas.progress else {
            return format!("In-canvas Render: {mode}");
        };
        let reached = if advanced {
            format!(", {:.0} % reached", p.reached * 100.0)
        } else {
            String::new()
        };
        format!(
            "In-canvas Render: {mode}{reached}, {} s, {} iterations",
            p.seconds, p.iterations
        )
    }

    fn in_canvas_settings(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let now = rapid_render_settings();
        let (mut quality, mut advanced) = (now.quality * 100.0, now.advanced);
        let mut limit = f64::from(now.resolution_fraction) * 100.0;
        let mut lock = self.in_canvas.session.lock_view();
        let mut close = false;
        let title = crate::labels::label("InCanvasRenderSettingsCommand").to_uppercase();
        egui::Window::new(egui::RichText::new(title).size(11.0))
            .id(egui::Id::unique("in-canvas-settings"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("in-canvas-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Mode");
                        ui.horizontal(|ui| {
                            ui.radio_value(&mut advanced, false, "Fast");
                            ui.radio_value(&mut advanced, true, "Advanced");
                        });
                        ui.end_row();
                        ui.label("Render Quality");
                        ui.add_enabled(
                            advanced,
                            egui::Slider::new(&mut quality, 0.0..=100.0).suffix(" %"),
                        );
                        ui.end_row();
                        ui.label("Limit Resolution");
                        ui.add(egui::Slider::new(&mut limit, 20.0..=100.0).suffix(" %"));
                        ui.end_row();
                        ui.label("Lock View");
                        ui.checkbox(&mut lock, "");
                        ui.end_row();
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    close = ui.button("Close").clicked();
                });
            });
        let s = &mut self.in_canvas.session;
        s.set_advanced(advanced);
        s.set_lock_view(lock);
        let _ = s.set_limit_resolution(limit);
        if (quality - now.quality * 100.0).abs() > 1e-3 {
            self.set_in_canvas_quality(quality / 100.0);
        }
        if close || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.in_canvas.settings_open = false;
        }
    }

    fn capture_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut d) = self.in_canvas.capture.clone() else {
            return;
        };
        // A traced picture is written as it is.
        let traced = (self.in_canvas.picture.as_ref())
            .filter(|_| self.in_canvas_shown())
            .map(|(image, _)| (image.width as u32, image.height as u32));
        let viewport = self.capture_size();
        let (mut ok, mut cancel) = (false, false);
        let title = crate::labels::label("lclzSaveAsImageCommandText").to_uppercase();
        egui::Window::new(egui::RichText::new(title).size(11.0))
            .id(egui::Id::unique("capture-image"))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324.0, canvas.top() + 4.0))
            .default_width(320.0)
            .show(ctx, |ui| {
                egui::Grid::new("capture-fields")
                    .num_columns(2)
                    .spacing([12.0, 6.0])
                    .show(ui, |ui| {
                        ui.label("Image Resolution");
                        ui.add_enabled_ui(traced.is_none(), |ui| {
                            egui::ComboBox::from_id_salt("capture-size")
                                .selected_text(d.size.name())
                                .show_ui(ui, |ui| {
                                    let presets = (0..SIZES.len()).map(ImageSize::Preset);
                                    let all = [ImageSize::Viewport, ImageSize::Custom]
                                        .into_iter()
                                        .chain(presets);
                                    for size in all {
                                        ui.selectable_value(&mut d.size, size, size.name());
                                    }
                                });
                        });
                        ui.end_row();
                        let typed = traced.is_none() && d.size == ImageSize::Custom;
                        let mut shown = d.shown(traced, viewport);
                        for width in [true, false] {
                            ui.label(if width { "Width" } else { "Height" });
                            let text = match &mut shown {
                                Some(given) if width => &mut given.0,
                                Some(given) => &mut given.1,
                                None if width => &mut d.width,
                                None => &mut d.height,
                            };
                            let edit = egui::TextEdit::singleline(text);
                            if ui.add_enabled(typed, edit).changed() {
                                d.follow(width, viewport);
                            }
                            ui.end_row();
                        }
                        ui.label("Lock Aspect Ratio");
                        let lock = egui::Checkbox::without_text(&mut d.locked);
                        if ui.add_enabled(typed, lock).changed() {
                            d.follow(true, viewport);
                        }
                        ui.end_row();
                        ui.label("Transparent Background");
                        ui.add_enabled(
                            traced.is_none(),
                            egui::Checkbox::without_text(&mut d.transparent),
                        );
                        ui.end_row();
                        ui.label("Enable Anti-aliasing");
                        ui.add_enabled(
                            traced.is_none(),
                            egui::Checkbox::without_text(&mut d.smooth),
                        );
                        ui.end_row();
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel = ui.button("Cancel").clicked();
                    ok = ui.button("OK").clicked();
                });
            });
        self.in_canvas.capture = Some(d.clone());
        if cancel || ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.in_canvas.capture = None;
            return;
        }
        if !ok {
            return;
        }
        let name = (self.app.documents.active()).map_or_else(String::new, |d| d.name().to_owned());
        let mut dialog = rfd::FileDialog::new()
            .set_title(crate::labels::label("lclzSaveAsImageCommandText"))
            .set_file_name(format!("{name}.png"));
        for (label, ext, _) in FILES {
            dialog = dialog.add_filter(crate::labels::label(label), &[ext]);
        }
        let Some(path) = dialog.save_file() else {
            return;
        };
        match self.capture_image(&d, &path) {
            Ok(()) => self.in_canvas.capture = None,
            Err(e) => self.status = e,
        }
    }

    /// Writes the traced picture, or asks the canvas for one as the dialog says.
    fn capture_image(&mut self, d: &CaptureDialog, path: &Path) -> Result<(), String> {
        let path = image_path(path);
        if self.in_canvas_shown()
            && let Some((image, _)) = &self.in_canvas.picture
        {
            let image = image.clone();
            self.save_image(path, move |path| write_image(path, &image, false));
            return Ok(());
        }
        self.capture_request = Some(CaptureRequest {
            size: d.pixels(self.capture_size())?,
            path,
            transparent: d.transparent,
            smooth: d.smooth,
        });
        Ok(())
    }

    /// Writes an image to `path` away from the window, which says so when it is done. One
    /// begins when the one before is written, so the last asked for is the one that stays.
    fn save_image(
        &mut self,
        path: std::path::PathBuf,
        write: impl FnOnce(&Path) -> Result<(), String> + Send + 'static,
    ) {
        let (tell, told) = std::sync::mpsc::channel();
        let before = self.in_canvas.writer.take();
        let wake = self.ctx.clone();
        let name = (path.file_name()).map_or_else(String::new, |n| n.to_string_lossy().into());
        self.status = format!("Saving {name}");
        self.in_canvas.writer = Some(std::thread::spawn(move || {
            if let Some(before) = before {
                let _ = before.join();
            }
            let _ = tell.send(match write(&path) {
                Ok(()) => Ok(format!("{name} was saved")),
                Err(e) => Err(format!("{name}: {e}")),
            });
            if let Some(ctx) = wake {
                ctx.request_repaint();
            }
        }));
        self.in_canvas.asked += 1;
        let waiting = Saving {
            number: self.in_canvas.asked,
            says: self.status.clone(),
            told,
        };
        self.in_canvas.saving.push(waiting);
    }

    /// Draws and writes the picture asked for, as `capture` shows the canvas.
    pub(crate) fn write_capture(
        &mut self,
        request: CaptureRequest,
        capture: &crate::mcp_view::Capture,
    ) {
        let (w, h) = request.size;
        let Some(ready) = capture.prepare(w, h, request.smooth, request.transparent) else {
            self.status = "The image size must be 1 to 4096 pixels".to_owned();
            return;
        };
        self.save_image(request.path, move |path| {
            let image = from_bytes(request.size, &ready.draw());
            write_image(path, &image, request.transparent)
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_design::geometry::{BodyOperation, PrimitiveShape, SketchPlane};

    /// Held by a test that traces: whether the mode is the advanced one is a setting of the
    /// whole application.
    fn tracing() -> std::sync::MutexGuard<'static, ()> {
        static ONE: Mutex<()> = Mutex::new(());
        ONE.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// A window on a box in the Render workspace.
    fn window() -> Shell {
        let mut design = cw_design::Design::new_parametric();
        design
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["4 cm", "4 cm", "2 cm"],
                BodyOperation::NewBody.api_value(),
            )
            .unwrap();
        let mut shell = Shell::new(Application::start(None));
        let id = shell.app.documents.add(design);
        shell.app.documents.set_workspace(id, RENDER_WORKSPACE);
        shell
    }

    /// Draws a frame of a small window.
    fn frame(ctx: &egui::Context, shell: &mut Shell) {
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(700.0, 420.0),
            )),
            ..Default::default()
        };
        ctx.run_ui(input, |ui| shell.draw(ui))
            .textures_delta
            .clear();
    }

    /// Draws frames until `done`, for a minute at most.
    fn until(ctx: &egui::Context, shell: &mut Shell, done: impl Fn(&Shell) -> bool) {
        let start = std::time::Instant::now();
        while !done(shell) {
            assert!(
                start.elapsed().as_secs() < 60,
                "no picture: {}",
                shell.status
            );
            frame(ctx, shell);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    #[test]
    fn a_picture_is_traced_restarted_with_the_view_and_stopped() {
        let _turn = tracing();
        let ctx = egui::Context::default();
        let mut shell = window();
        frame(&ctx, &mut shell);
        shell.in_canvas.session.set_limit_resolution(20.0).unwrap();
        assert!(shell.run_in_canvas_command("InCanvasRenderCommand"));
        until(&ctx, &mut shell, |s| s.in_canvas.picture.is_some());
        let shown = shell.in_canvas.picture.as_ref().unwrap().0.clone();
        // The box stands out from what is around it.
        let middle = shown.rgba[shown.height / 2 * shown.width + shown.width / 2];
        assert!(shown.rgba[0] != middle, "{middle:?}");
        let key = shell.in_canvas.key.clone();
        frame(&ctx, &mut shell);
        assert_eq!(shell.in_canvas.key, key);

        // Another view starts it over; a locked one stays.
        let turn = |s: &mut Shell| {
            let doc = s.app.documents.active_mut().unwrap();
            doc.camera.eye.x += 3.0;
        };
        turn(&mut shell);
        frame(&ctx, &mut shell);
        assert_ne!(shell.in_canvas.key, key);
        // Meanwhile the bodies are drawn as usual.
        assert!(shell.in_canvas.picture.is_none());
        shell.in_canvas.session.set_lock_view(true);
        frame(&ctx, &mut shell);
        let camera = shell.app.documents.active().unwrap().camera;
        let key = shell.in_canvas.key.clone();
        turn(&mut shell);
        frame(&ctx, &mut shell);
        assert_eq!(shell.app.documents.active().unwrap().camera, camera);
        assert_eq!(shell.in_canvas.key, key);

        // The picture on show is what Capture Image writes.
        let dir = tempfile::tempdir().unwrap();
        until(&ctx, &mut shell, |s| s.in_canvas.picture.is_some());
        let (image, _) = shell.in_canvas.picture.as_ref().unwrap();
        let size = [image.width, image.height];
        for file in ["a.png", "a.jpg", "a.tif"] {
            let path = dir.path().join(file);
            let dialog = CaptureDialog {
                size: ImageSize::Custom,
                locked: false,
                width: "10".to_owned(),
                height: "10".to_owned(),
                transparent: true,
                smooth: true,
            };
            shell.capture_image(&dialog, &path).unwrap();
            until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
            assert_eq!(shell.status, format!("{file} was saved"));
            let bytes = std::fs::read(&path).unwrap();
            assert!(bytes.len() > 100, "{file}");
            if file == "a.png" {
                let side = |i: usize| {
                    u32::from_be_bytes([bytes[i], bytes[i + 1], bytes[i + 2], bytes[i + 3]])
                };
                assert_eq!([side(16) as usize, side(20) as usize], size);
            }
        }

        assert!(shell.run_in_canvas_command("InCanvasRenderCommand"));
        assert!(!shell.in_canvas.session.is_running());
        assert!(shell.in_canvas.picture.is_none() && shell.in_canvas.worker.is_none());
    }

    #[test]
    fn capture_image_writes_the_canvas_at_the_size_asked_for() {
        let ctx = egui::Context::default();
        let mut shell = window();
        frame(&ctx, &mut shell);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("view.png");
        let mut dialog = CaptureDialog {
            size: ImageSize::Custom,
            locked: false,
            width: "120".to_owned(),
            height: "80".to_owned(),
            transparent: true,
            smooth: true,
        };
        shell.capture_image(&dialog, &path).unwrap();
        frame(&ctx, &mut shell);
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!((bytes[19], bytes[23]), (120, 80));
        // With transparency the file has four channels.
        assert_eq!(bytes[25], 6);
        // An ending that is not an image's gets one added.
        assert_eq!(
            image_path(Path::new("a/view.bmp")),
            Path::new("a/view.bmp.png")
        );
        assert_eq!(image_path(Path::new("a/view.TIF")), Path::new("a/view.TIF"));
        dialog.width = "0".to_owned();
        assert!(shell.capture_image(&dialog, &path).is_err());
        for id in IDS {
            assert!(shell.run_in_canvas_command(id), "{id}");
            frame(&ctx, &mut shell);
        }
        shell.stop_in_canvas();
        assert!(!shell.run_in_canvas_command("Extrude"));
    }

    #[test]
    fn capture_sizes_follow_the_viewport_a_preset_or_what_is_typed() {
        let mut d = CaptureDialog {
            size: ImageSize::Viewport,
            width: "800".to_owned(),
            height: "400".to_owned(),
            locked: true,
            transparent: false,
            smooth: true,
        };
        assert_eq!(d.pixels((800, 400)), Ok((800, 400)));
        d.size = ImageSize::Preset(8);
        assert_eq!(d.pixels((800, 400)), Ok((1920, 1080)));
        let text = |w: &str, h: &str| Some((w.to_owned(), h.to_owned()));
        assert_eq!(d.shown(None, (800, 400)), text("1920", "1080"));
        // a traced picture is written as large as it is, and the typed size is kept
        assert_eq!(
            d.shown(Some((4800, 1800)), (4800, 1800)),
            text("4800", "1800")
        );
        assert_eq!((d.width.as_str(), d.height.as_str()), ("800", "400"));
        d.size = ImageSize::Custom;
        d.width = "1000".to_owned();
        d.follow(true, (800, 400));
        assert_eq!(d.pixels((800, 400)), Ok((1000, 500)));
        d.height = "300".to_owned();
        d.follow(false, (800, 400));
        assert_eq!(d.pixels((800, 400)), Ok((600, 300)));
        d.locked = false;
        d.height = "1".to_owned();
        d.follow(false, (800, 400));
        assert_eq!(d.pixels((800, 400)), Ok((600, 1)));
        d.width = "5000".to_owned();
        assert!(d.pixels((800, 400)).is_err());
    }

    #[test]
    fn a_trace_rests_at_its_quality_pauses_and_ends_with_its_workspace() {
        let _turn = tracing();
        let ctx = egui::Context::default();
        let mut shell = window();
        frame(&ctx, &mut shell);
        shell.in_canvas.session.set_limit_resolution(20.0).unwrap();
        shell.start_in_canvas(0.05);
        let reached = |s: &Shell| s.in_canvas.progress.map_or(0.0, |p| p.reached);
        until(&ctx, &mut shell, |s| reached(s) >= 0.05);
        let passes = |s: &Shell| s.in_canvas.progress.unwrap().iterations;
        let at = passes(&shell);
        for _ in 0..20 {
            frame(&ctx, &mut shell);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        assert_eq!(passes(&shell), at, "it rests");
        // A higher quality goes on from there.
        let key = shell.in_canvas.key.clone();
        shell.set_in_canvas_quality(1.0);
        until(&ctx, &mut shell, |s| passes(s) > at);
        assert_eq!(shell.in_canvas.key, key);
        // Paused it stays where it is.
        let w = shell.in_canvas.worker.as_ref().unwrap();
        w.wishes.paused.store(true, Ordering::Relaxed);
        std::thread::sleep(std::time::Duration::from_millis(200));
        frame(&ctx, &mut shell);
        let at = passes(&shell);
        std::thread::sleep(std::time::Duration::from_millis(100));
        frame(&ctx, &mut shell);
        assert_eq!(passes(&shell), at);
        // Leaving the workspace ends it, and coming back does not start it.
        let id = shell.app.documents.active_id().unwrap();
        let documents = &mut shell.app.documents;
        documents.set_workspace(id, crate::documents::DEFAULT_WORKSPACE);
        frame(&ctx, &mut shell);
        assert!(!shell.in_canvas.session.is_running() && shell.in_canvas.worker.is_none());
        shell.app.documents.set_workspace(id, RENDER_WORKSPACE);
        frame(&ctx, &mut shell);
        assert!(!shell.in_canvas.session.is_running());
        // So does another document.
        shell.start_in_canvas(0.05);
        frame(&ctx, &mut shell);
        assert!(shell.in_canvas.session.is_running());
        shell.app.documents.add(cw_design::Design::new_parametric());
        frame(&ctx, &mut shell);
        assert!(!shell.in_canvas.session.is_running());
    }

    #[test]
    fn an_isolated_body_is_traced_alone() {
        let mut shell = window();
        let doc = shell.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_primitive(
                PrimitiveShape::Box,
                SketchPlane::XY,
                &["9 cm", "1 cm", "1 cm"],
                BodyOperation::NewBody.api_value(),
            )
            .unwrap();
        let key = *doc.design().solid_body_keys().get(&0).unwrap();
        assert_eq!(doc.render_bodies(&|_, _| true).unwrap().len(), 2);
        let alone = doc.render_bodies(&|b, _| b == Some(key)).unwrap();
        assert_eq!(alone.len(), 1);
        assert!(alone[0].0.bounding_box().max.x < 4.1);
    }

    #[test]
    fn a_view_without_noise_is_traced_on_in_fast_mode() {
        let _turn = tracing();
        let ctx = egui::Context::default();
        let mut shell = Shell::new(Application::start(None));
        let id = shell.app.documents.add(cw_design::Design::new_parametric());
        shell.app.documents.set_workspace(id, RENDER_WORKSPACE);
        frame(&ctx, &mut shell);
        shell.in_canvas.session.set_limit_resolution(20.0).unwrap();
        shell.in_canvas.session.set_advanced(false);
        shell.start_in_canvas(0.75);
        let passes = |s: &Shell| s.in_canvas.progress.map_or(0, |p| p.iterations);
        until(&ctx, &mut shell, |s| passes(s) > 30);
        shell.stop_in_canvas();
        shell.in_canvas.session.set_advanced(true);
    }

    #[test]
    fn images_saved_to_one_file_are_written_in_turn() {
        let ctx = egui::Context::default();
        let mut shell = window();
        frame(&ctx, &mut shell);
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("turn.txt");
        for (text, wait) in [("first", 80), ("second", 0)] {
            shell.save_image(path.clone(), move |p| {
                std::thread::sleep(std::time::Duration::from_millis(wait));
                std::fs::write(p, text).map_err(|e| e.to_string())
            });
        }
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), "second");
        assert_eq!(shell.status, "turn.txt was saved");
        // a failure stays in sight, whatever comes after it, until it is closed
        shell.save_image(dir.path().join("a.png"), |_| Err("no room".to_owned()));
        shell.save_image(dir.path().join("b.png"), |_| Ok(()));
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(shell.status, "b.png was saved");
        shell.save_image(dir.path().join("a.png"), |_| Err("no room".to_owned()));
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(shell.status, "a.png: no room");
        shell.save_image(dir.path().join("a.png"), |_| Err("no room".to_owned()));
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        // two of one name in two folders
        shell.save_image(dir.path().join("a").join("same.png"), |_| Ok(()));
        shell.save_image(dir.path().join("b").join("same.png"), |_| {
            std::thread::sleep(std::time::Duration::from_millis(80));
            Err("no room".to_owned())
        });
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(shell.status, "same.png: no room");
        // also when the line was cleared meanwhile
        shell.save_image(dir.path().join("a.png"), |_| Ok(()));
        shell.save_image(dir.path().join("b.png"), |_| {
            std::thread::sleep(std::time::Duration::from_millis(80));
            Err("no room".to_owned())
        });
        shell.status.clear();
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(shell.status, "b.png: no room");
        // also when the older one is heard of last
        shell.save_image(dir.path().join("a.png"), |_| Ok(()));
        shell.save_image(dir.path().join("b.png"), |_| Err("no room".to_owned()));
        let older = shell.in_canvas.saving.remove(0);
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        shell.status.clear();
        shell.in_canvas.saving.push(older);
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(shell.status, "");
        shell.save_image(dir.path().join("a.png"), |_| Err("no room".to_owned()));
        shell.status = "Click the point".to_owned();
        until(&ctx, &mut shell, |s| s.in_canvas.saving.is_empty());
        assert_eq!(shell.status, "Click the point");
        shell.in_canvas.unsaved.truncate(1);
        shell.status.clear();
        frame(&ctx, &mut shell);
        assert_eq!(shell.in_canvas.unsaved, ["a.png: no room"]);
    }
}
