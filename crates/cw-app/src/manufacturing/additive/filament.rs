//! Desktop filament paths use the layer stack in the active setup.
use super::*;
use cw_cam::additive::fff::{PartLayer, Settings};

pub(in crate::manufacturing) struct Simulation {
    profile: Settings,
    sequential: bool,
    paths: Vec<PartLayer>,
    source: Option<(ObjectId, u64)>,
    index: usize,
    distance: f64,
    fraction: f32,
    playing: bool,
    error: String,
}

impl Default for Simulation {
    fn default() -> Self {
        Self {
            profile: Settings {
                spiral_vase_enabled: false,
                num_bottom_shells: 2,
                extrusion_width: 0.04,
                sparse_infill_density: 20,
                angle: 0.,
            },
            sequential: false,
            paths: Vec::new(),
            source: None,
            index: 0,
            distance: 0.,
            fraction: 0.,
            playing: false,
            error: String::new(),
        }
    }
}
impl Simulation {
    pub fn calculate(&mut self, cam: &CamDocument, root: ObjectId) -> Result<String, String> {
        self.paths.clear();
        let build = current(cam, root)?;
        self.paths = build
            .filament_paths(&[self.profile], self.sequential)
            .map_err(|e| format!("filament paths: {e:?}"))?;
        if self.paths.iter().all(|r| r.paths.toolpaths.is_empty()) {
            return Err("no printable layers".into());
        }
        self.distance = self
            .paths
            .iter()
            .flat_map(|row| &row.paths.toolpaths)
            .flat_map(|t| t.points().windows(2))
            .map(|pair| {
                let [a, b] = [pair[0], pair[1]];
                ((b.x - a.x).hypot(b.y - a.y)).hypot(b.z - a.z) * 10.
            })
            .sum();
        self.source = Some((root, cam.generation_counter));
        self.index = 0;
        self.fraction = 0.;
        self.playing = false;
        Ok(self.report())
    }
    fn report(&self) -> String {
        format!(
            "{} part layers · {:.2} mm extrusion path",
            self.paths.len(),
            self.distance
        )
    }
    pub fn show(&mut self, ui: &mut egui::Ui, cam: &CamDocument, root: ObjectId) {
        let previous = (self.profile, self.sequential);
        ui.horizontal(|ui| {
            ui.label("Line width");
            let mut width = self.profile.extrusion_width * 10.;
            if ui
                .add(
                    egui::DragValue::new(&mut width)
                        .range(0.01..=10.)
                        .speed(0.01)
                        .suffix(" mm"),
                )
                .changed()
            {
                self.profile.extrusion_width = width / 10.;
            }
        });
        ui.add(
            egui::Slider::new(&mut self.profile.sparse_infill_density, 0..=100).text("Infill %"),
        );
        ui.add(
            egui::Slider::new(&mut self.profile.num_bottom_shells, 0..=100).text("Bottom layers"),
        );
        ui.checkbox(&mut self.profile.spiral_vase_enabled, "Spiral wall");
        ui.checkbox(&mut self.sequential, "Finish each part before the next");
        if self.source != Some((root, cam.generation_counter))
            || previous != (self.profile, self.sequential)
        {
            self.paths.clear();
            self.error.clear();
            self.playing = false;
            self.source = Some((root, cam.generation_counter));
        }
        if ui.button("Calculate paths").clicked() {
            self.error = self.calculate(cam, root).err().unwrap_or_default();
        }
        if !self.error.is_empty() {
            ui.label(&self.error);
            return;
        }
        if self.paths.is_empty() || current(cam, root).is_err() {
            return;
        }
        ui.label(self.report());
        let last = self.paths.len() - 1;
        ui.horizontal(|ui| {
            if ui
                .button(if self.playing { "Pause" } else { "Play" })
                .clicked()
            {
                if self.index == last {
                    self.index = 0;
                }
                self.playing = !self.playing;
            }
            if ui
                .add(egui::Slider::new(&mut self.index, 0..=last).text("Step"))
                .changed()
            {
                self.playing = false;
            }
        });
        if self.playing {
            self.fraction += ui.input(|i| i.stable_dt) * 8.;
            let steps = self.fraction.floor();
            self.fraction -= steps;
            self.index = (self.index + steps as usize).min(last);
            self.playing = self.index < last;
            ui.ctx().request_repaint();
        }
        let row = &self.paths[self.index];
        ui.label(format!("Part {} · layer {}", row.part + 1, row.layer));
        let mut bounds = egui::Rect::NOTHING;
        let points =
            |p: &cw_cam::adflow_toolpath::ToolpathPoint| egui::pos2(p.x as f32, -p.y as f32);
        for path in &row.paths.toolpaths {
            for p in path.points() {
                bounds.extend_with(points(p));
            }
        }
        if !bounds.is_positive() {
            ui.label("Empty layer");
            return;
        }
        let (response, painter) = ui.allocate_painter(egui::vec2(320., 235.), egui::Sense::hover());
        let scale = 0.95
            * (response.rect.width() / bounds.width())
                .min(response.rect.height() / bounds.height());
        for path in &row.paths.toolpaths {
            let line = path
                .points()
                .iter()
                .map(|p| response.rect.center() + (points(p) - bounds.center()) * scale)
                .collect();
            let stroke = egui::Stroke::new(
                (self.profile.extrusion_width as f32 * scale).max(0.7),
                ui.visuals().text_color(),
            );
            painter.add(egui::Shape::line(line, stroke));
        }
    }
}
