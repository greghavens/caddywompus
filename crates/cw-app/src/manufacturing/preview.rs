//! Playback snapshots belong to the command, never to the saved design.
use super::*;
use crate::{
    camera::Camera,
    viewport::{self, ViewRect},
};
use cw_cam::stock::{CutOptions, playback::Playback};
use cw_math::Point3;
use egui::{Color32, Painter, Pos2};

pub(crate) struct Preview {
    doc: DocId,
    revision: u64,
    generation: u64,
    pub(super) frames: Playback,
    running: bool,
    pub(super) pause_on_contact: bool,
    moves_per_second: f32,
    fraction: f32,
    name: String,
    pub(super) triangles: Vec<[[f64; 3]; 3]>,
    pub(super) removed: f64,
    contacts: usize,
}
impl Preview {
    pub(super) fn open(doc: &mut OpenDocument) -> Result<Self, String> {
        let current = doc.id();
        let revision = doc.design().state_revision();
        let (cam, model) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
        let chosen = container(cam).ok_or("select a milling setup")?;
        let setup = cam
            .parent_setup(chosen)
            .map_err(|e| e.message)?
            .unwrap_or(chosen);
        let name = cam.object(setup).map_err(|e| e.message)?.name.clone();
        let stock = cam
            .simulation_stock(setup, model, 64)
            .map_err(|e| e.message)?;
        let frames = cam
            .stock_playback(setup, stock, CutOptions::default())
            .map_err(|e| e.message)?;
        if frames.command_count() == 0 {
            return Err("generate a milling operation first".into());
        }
        let triangles = frames.current().to_mesh();
        Ok(Self {
            doc: current,
            revision,
            generation: cam.generation_counter,
            frames,
            running: false,
            pause_on_contact: true,
            moves_per_second: 20.,
            fraction: 0.,
            name,
            triangles,
            removed: 0.,
            contacts: 0,
        })
    }
    pub(super) fn seek(&mut self, position: usize) -> Result<(), String> {
        let old = self.frames.steps().len();
        let at = self
            .frames
            .seek(position, self.pause_on_contact)
            .map_err(|e| e.message)?;
        if old == at {
            return Ok(());
        }
        let steps = self.frames.steps();
        if at < old {
            self.removed = 0.;
            self.contacts = 0;
        }
        for step in &steps[if at < old { 0 } else { old }..] {
            self.removed += step.removed;
            self.contacts += step.contacts.len();
        }
        if at == self.frames.command_count()
            || at != position
            || (self.pause_on_contact && steps.last().is_some_and(|s| !s.contacts.is_empty()))
        {
            self.running = false;
        }
        self.triangles = self.frames.current().to_mesh();
        Ok(())
    }
    fn current_tip(&self) -> [f64; 3] {
        let Some(last) = self.frames.steps().last() else {
            return self.frames.passes()[0].path.start;
        };
        self.frames
            .passes()
            .iter()
            .find(|p| p.id == last.operation)
            .expect("live operation")
            .path
            .moves[last.index]
            .target
    }

    #[allow(clippy::cast_possible_truncation)]
    pub(crate) fn paint(
        &self,
        doc: &OpenDocument,
        painter: &Painter,
        camera: &Camera,
        rect: ViewRect,
        origin: Pos2,
    ) -> bool {
        if self.doc != doc.id() || doc.design().state_revision() != self.revision {
            return false;
        }
        let back = camera.basis().2;
        let project = |p: Point3| {
            viewport::project(camera, rect, p)
                .map(|xy| egui::pos2(origin.x + xy[0] as f32, origin.y + xy[1] as f32))
        };
        let mut faces = Vec::with_capacity(self.triangles.len() / 2);
        for tri in &self.triangles {
            let [a, b, c] = tri.map(Point3::from);
            let normal = a.vector_to(b).cross(a.vector_to(c)).normalized();
            let shade = normal.dot(back);
            if shade <= 0. {
                continue;
            }
            if let [Some(x), Some(y), Some(z)] = [a, b, c].map(project) {
                let depths = [a, b, c].map(|p| camera.target.vector_to(p).dot(back));
                faces.push((depths.into_iter().sum::<f64>(), [x, y, z], shade));
            }
        }
        faces.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut mesh = egui::Mesh::default();
        for (_, corners, shade) in faces {
            let Ok(base) = u32::try_from(mesh.vertices.len()) else {
                break;
            };
            let tint = Color32::from_rgb(122, 175, 202).gamma_multiply(0.4 + 0.6 * shade as f32);
            for p in corners {
                mesh.colored_vertex(p, tint);
            }
            mesh.add_triangle(base, base + 1, base + 2);
        }
        painter.add(egui::Shape::mesh(mesh));
        if let Some(p) = project(Point3::from(self.current_tip())) {
            painter.circle_filled(p, 4., Color32::YELLOW);
            painter.circle_stroke(p, 5., egui::Stroke::new(1., Color32::BLACK));
        }
        true
    }

    fn controls(&mut self, ctx: &egui::Context) -> Result<bool, String> {
        let mut open = true;
        let total = self.frames.command_count();
        let current = self.frames.steps().len();
        let mut target = current;
        egui::Window::new(crate::shell::display_label(SIMULATE))
            .open(&mut open)
            .resizable(false)
            .show(ctx, |ui| {
                ui.label(&self.name);
                if ui
                    .add(egui::Slider::new(&mut target, 0..=total).text("Move"))
                    .changed()
                {
                    self.running = false;
                }
                ui.horizontal(|ui| {
                    if ui.button("Start").clicked() {
                        self.running = false;
                        target = 0;
                    }
                    if ui
                        .button(if self.running { "Pause" } else { "Play" })
                        .clicked()
                    {
                        if target == total {
                            target = 0;
                        }
                        self.running = !self.running;
                        self.fraction = 0.;
                    }
                    if ui.button("Step").clicked() {
                        target = (current + 1).min(total);
                        self.running = false;
                    }
                    if ui.button("End").clicked() {
                        target = total;
                        self.running = false;
                    }
                });
                ui.add(egui::Slider::new(&mut self.moves_per_second, 1.0..=120.).text("Moves/s"));
                ui.checkbox(&mut self.pause_on_contact, "Pause on contact");
                ui.label(format!(
                    "{:.1} mm³ removed · {} contacts",
                    self.removed * 1000.,
                    self.contacts
                ));
                if let Some(step) = self.frames.steps().last() {
                    ui.label(format!(
                        "Operation {} · move {}",
                        step.operation,
                        step.index + 1
                    ));
                    for issue in &step.contacts {
                        ui.colored_label(Color32::LIGHT_RED, format!("{:?}", issue.kind));
                    }
                }
            });
        if self.running {
            self.fraction += ctx.input(|i| i.stable_dt.min(0.1)) * self.moves_per_second;
            while self.fraction >= 1. {
                target = target.saturating_add(1).min(total);
                self.fraction -= 1.;
            }
            ctx.request_repaint();
        }
        if target != current {
            self.seek(target)?;
            ctx.request_repaint();
        }
        Ok(open)
    }
}

impl Shell {
    pub(super) fn play_stock(&mut self, ctx: &egui::Context) {
        let Some(mut preview) = self.stock_preview.take() else {
            return;
        };
        let Some(doc) =
            self.app.documents.active_mut().filter(|d| {
                d.id() == preview.doc && d.design().state_revision() == preview.revision
            })
        else {
            return;
        };
        let Ok((cam, _)) = doc.manufacturing() else {
            return;
        };
        if cam.generation_counter != preview.generation
            || preview
                .frames
                .passes()
                .iter()
                .any(|p| !cam.is_toolpath_valid(p.id) || cam.is_effectively_suppressed(p.id))
        {
            return;
        }
        match preview.controls(ctx) {
            Ok(true) => self.stock_preview = Some(preview),
            Ok(false) => {}
            Err(reason) => self.status = reason,
        }
    }
}
