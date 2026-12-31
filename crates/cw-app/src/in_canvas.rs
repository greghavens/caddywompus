//! In-canvas rendering and Capture Image.
//!
//! While in-canvas rendering is on, a worker traces the visible bodies as the viewport shows
//! them and the canvas shows its picture, better with every pass. A change of the view, the
//! model or the scene starts it over. In Advanced mode it ends at the chosen quality; in Fast
//! mode it goes on until it is stopped.

use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;

use cw_render::render::in_canvas::{InCanvasRendering, rapid_render_settings};
use cw_render::render::rendering::ImageFormat;
use cw_render::render::trace::render::{self, Image, Options, Progress};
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
    ("SaveImageAsTIFF", "tiff", ImageFormat::Tiff),
];

/// What the worker has to show.
#[derive(Default)]
struct Shared {
    /// The newest picture, until the canvas takes it.
    picture: Option<Image>,
    progress: Option<Progress>,
    done: bool,
    /// Why nothing can be traced.
    failure: Option<String>,
}

/// A trace under way.
struct Worker {
    shared: Arc<Mutex<Shared>>,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

impl Worker {
    /// Traces the scene `make` gives at `size` up to `quality` (a share), or on and on when
    /// there is none.
    fn start(
        make: impl FnOnce() -> Result<Scene, String> + Send + 'static,
        size: (u32, u32),
        quality: Option<f32>,
        wake: impl Fn() + Send + 'static,
    ) -> Self {
        let shared = Arc::new(Mutex::new(Shared::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (theirs, halt) = (Arc::clone(&shared), Arc::clone(&stop));
        let thread = std::thread::spawn(move || {
            let options = Options {
                width: size.0 as usize,
                height: size.1 as usize,
                target_pnr: render::pnr_from_percent(f64::from(quality.unwrap_or(1.0)) * 100.0),
                noise_reduction: 1.0,
                max_runtime: None,
                seed: 1,
            };
            let lock = || theirs.lock().unwrap_or_else(PoisonError::into_inner);
            let scene = match make() {
                Ok(scene) => scene,
                Err(e) => {
                    lock().failure = Some(e);
                    wake();
                    return;
                }
            };
            if halt.load(Ordering::Relaxed) {
                return;
            }
            let image = render::render_watched(&scene, &options, &mut |p, picture| {
                let wanted = {
                    let mut s = lock();
                    s.progress = Some(*p);
                    s.picture.is_none()
                };
                if wanted {
                    let made = picture();
                    lock().picture = Some(made);
                }
                wake();
                !halt.load(Ordering::Relaxed)
            });
            if !halt.load(Ordering::Relaxed) {
                let mut s = lock();
                s.picture = Some(image);
                s.done = true;
            }
            wake();
        });
        Self {
            shared,
            stop,
            thread: Some(thread),
        }
    }
}

impl Drop for Worker {
    /// Tells the trace to stop; it ends by itself after its present pass.
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        drop(self.thread.take());
    }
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
    picture: Option<(Image, egui::TextureHandle)>,
    progress: Option<Progress>,
    /// The camera held while the view is locked.
    held: Option<Camera>,
    settings_open: bool,
    capture: Option<CaptureDialog>,
}

/// The Capture Image dialog.
#[derive(Clone, Debug, PartialEq)]
struct CaptureDialog {
    /// The viewport's size, or a typed one.
    width: String,
    height: String,
    transparent: bool,
    smooth: bool,
}

/// A picture asked of the canvas: where to write it and how.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct CaptureRequest {
    path: std::path::PathBuf,
    size: (u32, u32),
    transparent: bool,
    pub(crate) smooth: bool,
}

impl CaptureRequest {
    pub(crate) const fn size(&self) -> (u32, u32) {
        self.size
    }

    pub(crate) const fn transparent(&self) -> bool {
        self.transparent
    }

    /// Writes rows of RGBA from the top as the file its name says.
    pub(crate) fn write(&self, rgba: &[u8]) -> Result<(), String> {
        write_image(&self.path, self.size, rgba, self.transparent)
    }
}

/// The format a file name asks for.
fn format_of(path: &Path) -> Option<ImageFormat> {
    let ext = path.extension()?.to_str()?.to_ascii_lowercase();
    let ext = match ext.as_str() {
        "jpeg" => "jpg",
        "tif" => "tiff",
        other => other,
    };
    FILES.iter().find(|f| f.1 == ext).map(|f| f.2)
}

fn write_image(path: &Path, size: (u32, u32), rgba: &[u8], alpha: bool) -> Result<(), String> {
    let format = format_of(path).ok_or("The file must be a PNG, JPG or TIFF file")?;
    // A JPG file has no transparency.
    let alpha = alpha && !matches!(format, ImageFormat::Jpeg);
    let (w, h) = (size.0 as usize, size.1 as usize);
    if w == 0 || h == 0 || rgba.len() != w * h * 4 {
        return Err("The image is empty".to_owned());
    }
    let image = Image {
        width: w,
        height: h,
        rgba: rgba
            .as_chunks::<4>()
            .0
            .iter()
            .map(|p| [0, 1, 2, 3].map(|k| f32::from(p[k]) / 255.0))
            .collect(),
    };
    let dib = cw_render::render::queue::image_dib(&image, alpha);
    std::fs::write(path, cw_render::render::encode::encode(&dib, format)).map_err(|e| e.to_string())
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
                    width: w.to_string(),
                    height: h.to_string(),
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
        if let Err(e) = self.in_canvas.session.start(quality, 0, (0, 0)) {
            self.status = e.to_string();
            return;
        }
        self.in_canvas.key.clear();
        self.in_canvas.held = None;
    }

    fn stop_in_canvas(&mut self) {
        let settings = self.in_canvas.settings_open;
        self.in_canvas.session.stop();
        self.in_canvas.worker = None;
        self.in_canvas.picture = None;
        self.in_canvas.progress = None;
        self.in_canvas.meshes = None;
        self.in_canvas.held = None;
        self.in_canvas.settings_open = settings;
    }

    /// Whether the canvas shows a traced picture now.
    fn in_canvas_shown(&self) -> bool {
        self.in_canvas.session.is_running()
            && self
                .app
                .documents
                .active()
                .is_some_and(|d| d.workspace == RENDER_WORKSPACE)
    }

    /// Keeps the camera in place while the view is locked and a picture is traced.
    pub(crate) fn hold_view(&mut self) {
        if !self.in_canvas_shown() || !self.in_canvas.session.lock_view() {
            self.in_canvas.held = None;
            return;
        }
        if let Some(doc) = self.app.documents.active_mut() {
            doc.camera = *self.in_canvas.held.get_or_insert(doc.camera);
        }
    }

    /// Shows the traced picture over `canvas` when in-canvas rendering is on; starts it over
    /// when what it shows has changed. Returns whether a picture is shown.
    pub(crate) fn in_canvas_picture(
        &mut self,
        painter: &egui::Painter,
        canvas: egui::Rect,
        meshes: &std::rc::Rc<crate::bodies::BodyMeshes>,
    ) -> bool {
        if !self.in_canvas_shown() {
            // Another workspace: the trace rests, and starts over on return.
            self.in_canvas.worker = None;
            self.in_canvas.key.clear();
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
            "{:?}{:?}{size:?}{}{}{:?}{:?}{:?}{:?}",
            self.app.documents.active_id(),
            doc.camera,
            settings.quality,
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
            self.in_canvas.worker = None;
            self.in_canvas.progress = None;
            self.in_canvas.picture = None;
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
            match doc.traced_scene(viewport, size) {
                Ok(make) => {
                    let wake = ctx.clone();
                    let quality = settings.advanced.then_some(settings.quality);
                    self.in_canvas.worker = Some(Worker::start(make, size, quality, move || {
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
            (s.picture.take(), s.progress, s.done, s.failure.take())
        });
        if let Some((picture, progress, done, failure)) = taken {
            if let Some(e) = failure {
                self.status = e;
                self.stop_in_canvas();
                return false;
            }
            if let Some(p) = progress {
                #[allow(clippy::cast_possible_truncation, clippy::cast_precision_loss)]
                self.in_canvas.session.report_progress(
                    if done {
                        100
                    } else {
                        (p.fraction * 99.0) as i32
                    },
                    p.elapsed.as_secs() as i32,
                    p.iterations as f32,
                );
            }
            self.in_canvas.progress = progress;
            if let Some(image) = picture {
                let texture =
                    ctx.load_texture("in-canvas", screen(&image), egui::TextureOptions::LINEAR);
                self.in_canvas.picture = Some((image, texture));
            }
            if done {
                self.in_canvas.worker = None;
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
        if self.in_canvas_shown() {
            let text = self.in_canvas_text();
            let mut stop = false;
            egui::Window::new("in-canvas-state")
                .title_bar(false)
                .resizable(false)
                .fixed_pos(egui::pos2(canvas.left() + 8.0, canvas.bottom() - 40.0))
                .show(ctx, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(text);
                        stop = ui.button("Stop").clicked();
                    });
                });
            if stop {
                self.stop_in_canvas();
            }
        }
        if self.in_canvas.settings_open {
            self.in_canvas_settings(ctx, canvas);
        }
        self.capture_window(ctx, canvas);
    }

    fn in_canvas_text(&self) -> String {
        let mode = if self.in_canvas.session.is_advanced() {
            "Advanced"
        } else {
            "Fast"
        };
        let Some(p) = &self.in_canvas.progress else {
            return format!("In-canvas Render: {mode}");
        };
        let state = if self.in_canvas.worker.is_none() {
            "complete".to_owned()
        } else {
            format!("{:.0} %", f64::from(p.fraction) * 100.0)
        };
        format!(
            "In-canvas Render: {mode}, {state}, {} s, {} iterations",
            p.elapsed.as_secs(),
            p.iterations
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
            let running = s.is_running();
            let _ = s.start(f64::from(quality) / 100.0, 0, (0, 0));
            if !running {
                s.stop();
            }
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
        let traced = self.in_canvas_shown() && self.in_canvas.picture.is_some();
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
                        for (name, text) in [("Width", &mut d.width), ("Height", &mut d.height)] {
                            ui.label(name);
                            ui.add_enabled(!traced, egui::TextEdit::singleline(text));
                            ui.end_row();
                        }
                        ui.label("Transparent Background");
                        ui.add_enabled(!traced, egui::Checkbox::without_text(&mut d.transparent));
                        ui.end_row();
                        ui.label("Enable Anti-aliasing");
                        ui.add_enabled(!traced, egui::Checkbox::without_text(&mut d.smooth));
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
        let Some(mut path) = dialog.save_file() else {
            return;
        };
        if path.extension().is_none() {
            path.set_extension("png");
        }
        match self.capture_image(&d, &path) {
            Ok(()) => self.in_canvas.capture = None,
            Err(e) => self.status = e,
        }
    }

    /// Writes the traced picture, or asks the canvas for one as the dialog says.
    fn capture_image(&mut self, d: &CaptureDialog, path: &Path) -> Result<(), String> {
        if format_of(path).is_none() {
            return Err("The file must be a PNG, JPG or TIFF file".to_owned());
        }
        if self.in_canvas_shown()
            && let Some((image, _)) = &self.in_canvas.picture
        {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let bytes: Vec<u8> = image
                .rgba
                .iter()
                .flatten()
                .map(|v| (v.clamp(0.0, 1.0) * 255.0).round() as u8)
                .collect();
            #[allow(clippy::cast_possible_truncation)]
            let size = (image.width as u32, image.height as u32);
            return write_image(path, size, &bytes, false);
        }
        let side = |t: &str| {
            (t.trim().parse::<u32>().ok())
                .filter(|v| (1..=4096).contains(v))
                .ok_or_else(|| "The image size must be 1 to 4096 pixels".to_owned())
        };
        self.capture_request = Some(CaptureRequest {
            path: path.to_owned(),
            size: (side(&d.width)?, side(&d.height)?),
            transparent: d.transparent,
            smooth: d.smooth,
        });
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_design::geometry::{BodyOperation, PrimitiveShape, SketchPlane};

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
        for file in ["a.png", "a.jpg", "a.tiff"] {
            let path = dir.path().join(file);
            let dialog = CaptureDialog {
                width: "10".to_owned(),
                height: "10".to_owned(),
                transparent: true,
                smooth: true,
            };
            shell.capture_image(&dialog, &path).unwrap();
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
            width: "120".to_owned(),
            height: "80".to_owned(),
            transparent: true,
            smooth: true,
        };
        shell.capture_image(&dialog, &path).unwrap();
        frame(&ctx, &mut shell);
        let bytes = std::fs::read(&path).unwrap();
        assert_eq!(&bytes[..8], b"\x89PNG\r\n\x1a\n");
        assert_eq!((bytes[19], bytes[23]), (120, 80));
        // With transparency the file has four channels.
        assert_eq!(bytes[25], 6);
        assert!(
            shell
                .capture_image(&dialog, &dir.path().join("view.bmp"))
                .is_err()
        );
        dialog.width = "0".to_owned();
        assert!(shell.capture_image(&dialog, &path).is_err());
        for id in IDS {
            assert!(shell.run_in_canvas_command(id), "{id}");
            frame(&ctx, &mut shell);
        }
        shell.stop_in_canvas();
        assert!(!shell.run_in_canvas_command("Extrude"));
    }
}
