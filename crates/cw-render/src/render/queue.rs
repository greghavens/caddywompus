//! The local render queue: jobs render one at a time on a worker thread, in the order they
//! were queued, each reporting its status as the render host does (`Queued`,
//! `InProgress` with a progress number, `Complete`, `Canceled` or `Error`), and write
//! their image to the requested file.
//!
//! A job's target noise ratio comes from its quality with full noise reduction, as the
//! job file asks for it ([`super::trace::render::pnr_from_local_quality`],
//! [`super::trace::render::pnr_with_noise_reduction`]).

use std::collections::HashMap;
use std::sync::mpsc::{Receiver, Sender, channel};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::JoinHandle;

use super::encode::{Dib, encode};
use super::rendering::{JobStatus, LocalRenderRequest};
use super::trace::render::{self, Image, Options};
use super::trace::scene::Scene;

/// The noise reduction a local render asks for (the job's `NoiseReductionPercent` of 100).
pub const NOISE_REDUCTION: f32 = 1.0;

struct Job {
    id: u64,
    scene: Scene,
    request: LocalRenderRequest,
}

#[derive(Default)]
struct State {
    statuses: HashMap<u64, JobStatus>,
    cancelled: Vec<u64>,
}

fn status(s: &str, progress: Option<f64>) -> JobStatus {
    JobStatus {
        status: s.to_owned(),
        progress,
    }
}

/// The queue and its worker.
pub struct RenderQueue {
    state: Arc<Mutex<State>>,
    sender: Option<Sender<Job>>,
    worker: Option<JoinHandle<()>>,
    next: u64,
}

impl std::fmt::Debug for RenderQueue {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RenderQueue")
            .field("next", &self.next)
            .finish_non_exhaustive()
    }
}

impl Default for RenderQueue {
    fn default() -> Self {
        Self::new()
    }
}

/// The 8-bit image of a finished render, alpha kept when `alpha` is set.
#[must_use]
pub fn image_dib(img: &Image, alpha: bool) -> Dib {
    // The encoder takes the framebuffer bottom row first.
    let flat: Vec<f32> = img
        .rgba
        .chunks(img.width.max(1))
        .rev()
        .flatten()
        .flatten()
        .copied()
        .collect();
    let w = u32::try_from(img.width).unwrap_or(u32::MAX);
    let h = u32::try_from(img.height).unwrap_or(u32::MAX);
    Dib::from_framebuffer(&flat, w, h, alpha)
}

fn run(state: &Mutex<State>, job: Job) {
    let lock = || state.lock().unwrap_or_else(PoisonError::into_inner);
    let cancelled = |id: u64| lock().cancelled.contains(&id);
    if cancelled(job.id) {
        lock().statuses.insert(job.id, status("Canceled", None));
        return;
    }
    lock()
        .statuses
        .insert(job.id, status("InProgress", Some(0.0)));
    let r = &job.request;
    let opts = Options {
        width: usize::try_from(r.width).unwrap_or(0),
        height: usize::try_from(r.height).unwrap_or(0),
        target_pnr: render::pnr_with_noise_reduction(
            render::pnr_from_local_quality(f64::from(r.quality)),
            NOISE_REDUCTION,
        ),
        noise_reduction: NOISE_REDUCTION,
        max_runtime: None,
        seed: 1,
    };
    let id = job.id;
    let img = render::render(&job.scene, &opts, &mut |p| {
        let mut s = lock();
        if s.cancelled.contains(&id) {
            return false;
        }
        s.statuses
            .insert(id, status("InProgress", Some(f64::from(p.fraction))));
        true
    });
    if cancelled(id) {
        lock().statuses.insert(id, status("Canceled", None));
        return;
    }
    let bytes = encode(&image_dib(&img, r.transparent), r.format);
    let done = if std::fs::write(&r.path, bytes).is_ok() {
        status("Complete", Some(1.0))
    } else {
        status("Error", None)
    };
    lock().statuses.insert(id, done);
}

impl RenderQueue {
    /// An empty queue with its worker started.
    #[must_use]
    pub fn new() -> Self {
        let state = Arc::new(Mutex::new(State::default()));
        let (sender, receiver): (Sender<Job>, Receiver<Job>) = channel();
        let worker_state = Arc::clone(&state);
        let worker = std::thread::spawn(move || {
            for job in receiver {
                run(&worker_state, job);
            }
        });
        Self {
            state,
            sender: Some(sender),
            worker: Some(worker),
            next: 1,
        }
    }

    fn lock(&self) -> std::sync::MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// Queues `scene` to render as `request` asks; returns the job's id.
    pub fn submit(&mut self, scene: Scene, request: LocalRenderRequest) -> u64 {
        let id = self.next;
        self.next += 1;
        self.lock().statuses.insert(id, status("Queued", None));
        let sent = self
            .sender
            .as_ref()
            .is_some_and(|s| s.send(Job { id, scene, request }).is_ok());
        if !sent {
            self.lock().statuses.insert(id, status("Error", None));
        }
        id
    }

    /// The status of job `id`, `None` for a job the queue does not know.
    #[must_use]
    pub fn status(&self, id: u64) -> Option<JobStatus> {
        self.lock().statuses.get(&id).cloned()
    }

    /// Cancels job `id`: a queued job never starts, a running one stops at its next
    /// progress report. Returns whether the job was queued or running.
    pub fn cancel(&self, id: u64) -> bool {
        let mut s = self.lock();
        let live = matches!(
            s.statuses.get(&id).map(|j| j.status.as_str()),
            Some("Queued" | "InProgress")
        );
        if live {
            s.cancelled.push(id);
        }
        live
    }

    /// Waits for every queued job to finish and stops the worker.
    pub fn finish(&mut self) {
        self.sender = None;
        if let Some(w) = self.worker.take() {
            let _ = w.join();
        }
    }
}

impl Drop for RenderQueue {
    /// Cancels the jobs still queued or running, then stops the worker.
    fn drop(&mut self) {
        {
            let mut s = self.lock();
            let live: Vec<u64> = s
                .statuses
                .iter()
                .filter(|(_, j)| matches!(j.status.as_str(), "Queued" | "InProgress"))
                .map(|(id, _)| *id)
                .collect();
            s.cancelled.extend(live);
        }
        self.finish();
    }
}

#[cfg(test)]
mod tests {
    use std::path::PathBuf;
    use std::sync::Arc;

    use super::super::rendering::ImageFormat;
    use super::super::trace::env::LatLong;
    use super::super::trace::scene::{Background, Camera, Environment, Projection};
    use super::super::trace::tonemap::ToneMap;
    use super::super::trace::vec::V3;
    use super::*;

    fn empty_scene() -> Scene {
        let map = Arc::new(LatLong::constant(V3::ONE));
        Scene::new(
            Vec::new(),
            Vec::new(),
            Camera::look_at(
                V3::new(0.0, -5.0, 0.0),
                V3::ZERO,
                V3::new(0.0, 0.0, 1.0),
                Projection::Perspective { fov_y: 0.5 },
            ),
            Environment::new(map, Environment::rotation(0.0), 1.0),
            Background::Color(V3::new(0.5, 0.25, 1.0)),
            Vec::new(),
            ToneMap {
                ev: 0.0,
                color_preserving: false,
            },
        )
    }

    fn request(path: PathBuf) -> LocalRenderRequest {
        LocalRenderRequest {
            path,
            format: ImageFormat::Png,
            width: 8,
            height: 6,
            quality: 25,
            transparent: false,
            camera: None,
        }
    }

    fn out_dir(name: &str) -> PathBuf {
        let d = std::env::temp_dir().join(format!("cw-render-queue-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&d).unwrap();
        d
    }

    #[test]
    fn a_job_renders_in_order_and_writes_its_image() {
        let dir = out_dir("write");
        let mut q = RenderQueue::new();
        let a = q.submit(empty_scene(), request(dir.join("a.png")));
        let b = q.submit(empty_scene(), request(dir.join("b.png")));
        assert!(a < b);
        q.finish();
        for id in [a, b] {
            assert_eq!(q.status(id).unwrap(), status("Complete", Some(1.0)));
        }
        let img = image::open(dir.join("a.png")).unwrap().to_rgb8();
        assert_eq!(img.dimensions(), (8, 6));
        // The file holds the render's own pixels, top row first.
        let r = request(PathBuf::new());
        let direct = render::render(
            &empty_scene(),
            &Options {
                width: 8,
                height: 6,
                target_pnr: render::pnr_with_noise_reduction(
                    render::pnr_from_local_quality(f64::from(r.quality)),
                    NOISE_REDUCTION,
                ),
                noise_reduction: NOISE_REDUCTION,
                max_runtime: None,
                seed: 1,
            },
            &mut |_| true,
        );
        let dib = image_dib(&direct, false);
        // The image's stored bottom row is the render's last row, blue first.
        let bottom = dib.pixel(0, 0);
        assert_eq!(img.get_pixel(0, 5).0, [bottom[2], bottom[1], bottom[0]]);
        assert_eq!(q.status(99), None);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn a_cancelled_job_never_writes() {
        let dir = out_dir("cancel");
        let mut q = RenderQueue::new();
        // A long first job keeps the second queued while it is cancelled.
        let mut long = request(dir.join("long.png"));
        long.width = 256;
        long.height = 256;
        long.quality = 100;
        let first = q.submit(empty_scene(), long);
        let second = q.submit(empty_scene(), request(dir.join("second.png")));
        assert!(q.cancel(second));
        assert!(q.cancel(first));
        q.finish();
        assert_eq!(q.status(second).unwrap().status, "Canceled");
        assert_eq!(q.status(first).unwrap().status, "Canceled");
        assert!(!dir.join("second.png").exists());
        assert!(!q.cancel(second));
        std::fs::remove_dir_all(dir).unwrap();
    }
}
