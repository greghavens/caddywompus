//! Additive setup, support and layer generation.
use super::*;
pub(super) mod filament;
pub(super) const SIMULATE_PRINT: &str = "IronAdditiveSimulation";
use cw_cam::{
    additive::{
        slice::{Build, BuildSettings},
        support::BarSupportSettings,
    },
    machine::MachineDefinition,
};
pub(super) const SLICE: &str = "IronAdditiveSliceStatistics";
pub(super) const SCENE: &str = "IronStrategy_additive_3mf_exportstrategy";
pub(super) const BUILD: &str = "IronStrategy_additive_exportstrategy";
pub(super) const STATISTICS: &str = "IronAdditiveShowPrintStatistics";

pub(super) fn machine(size: [f64; 3]) -> Result<MachineDefinition, String> {
    if size.iter().any(|v| !v.is_finite() || *v <= 0.) {
        return Err("enter a positive build volume".into());
    }
    MachineDefinition::from_json(serde_json::json!({
        "general":{"model":"Generic additive","capabilities":["additive"]},
        "platform":{"default":{"dimensions":{"size":size,"origin":[0,0,0]}}}
    }))
    .map_err(|e| format!("{e:?}"))
}
pub(super) fn is_setup(cam: &CamDocument, id: ObjectId) -> bool {
    cam.object(id).is_ok_and(|o| {
        o.kind == cw_cam::document::ObjectKind::Setup(OperationTypes::AdditiveOperation)
    })
}

pub(super) fn support(id: &str) -> Option<Strategy> {
    let key = id.strip_prefix(PREFIX)?;
    CATALOGUE
        .iter()
        .find(|s| {
            (key == s.internal || key == s.name)
                && matches!(
                    s.name,
                    "bar_support"
                        | "edge_bar_support"
                        | "solid_bar_support"
                        | "volume_support"
                        | "solid_volume_support"
                        | "edge_polyline_support"
                        | "cluster_contour_polyline_support"
                )
        })
        .copied()
}

pub(super) enum Action {
    Slices(BuildSettings),
    Support(Strategy, BarSupportSettings),
    Scene { supports: bool, slices: bool },
    File,
    Analysis { plane: i32 },
    Statistics,
    Simulate(filament::Simulation),
}

impl Action {
    pub fn start(cmd: &str) -> Option<Self> {
        Some(match cmd {
            GENERATE => Self::Slices(BuildSettings {
                height: 0.2,
                hatch: None,
            }),
            SCENE => Self::Scene {
                supports: true,
                slices: false,
            },
            BUILD => Self::File,
            SLICE => Self::Analysis { plane: 1 },
            STATISTICS => Self::Statistics,
            SIMULATE_PRINT => Self::Simulate(filament::Simulation::default()),
            _ => Self::Support(support(cmd)?, BarSupportSettings::default()),
        })
    }
    pub fn preview(&self) -> bool {
        matches!(
            self,
            Self::Simulate(_) | Self::Analysis { .. } | Self::Statistics
        )
    }
    pub fn creates(&self) -> bool {
        matches!(self, Self::Support(..) | Self::Slices(_))
    }
    pub fn run(
        &self,
        cam: &mut CamDocument,
        model: &InMemoryModel,
        root: ObjectId,
        name: &str,
    ) -> Result<String, String> {
        if !is_setup(cam, root) {
            return Err("select an additive setup".into());
        }
        let (key, build, support) = match self {
            Self::Slices(options) => {
                if !options.height.is_finite()
                    || options.height < 0.001
                    || options
                        .hatch
                        .is_some_and(|(p, a)| !p.is_finite() || p <= 0. || !a.is_finite())
                {
                    return Err("invalid layer height or hatch".into());
                }
                ("additive_buildstyle", Some(*options), None)
            }
            Self::Support(strategy, options) => {
                if !options.critical_angle.is_finite()
                    || !(0.0..=std::f64::consts::FRAC_PI_2).contains(&options.critical_angle)
                    || [
                        options.anchor_distance,
                        options.part_width,
                        options.platform_width,
                    ]
                    .iter()
                    .any(|n| !n.is_finite() || *n <= 0.)
                {
                    return Err("invalid support spacing, width or angle".into());
                }
                (strategy.name, None, Some(*options))
            }
            Self::Simulate(_) => return Err("calculate the filament paths in the preview".into()),
            Self::Statistics | Self::Analysis { .. } => return Ok(summary(current(cam, root)?)),
            Self::File | Self::Scene { .. } => {
                let choose = |name: &str| rfd::FileDialog::new().set_file_name(name).save_file();
                return self.export(cam, model, root, choose, &mut crate::saving::confirm);
            }
        };
        let previous = build_operation(cam, root);
        let reuse = previous.filter(|_| build.is_some() && name.trim().is_empty());
        let id = if let Some(id) = reuse {
            id
        } else {
            let mut request = cam.create_operation_input(key).map_err(|e| e.message)?;
            request.display_name = name.trim().to_owned();
            cam.add_operation(root, request, model)
                .map_err(|e| e.message)?
        };
        let saved = cam.build_settings(id);
        let generated = (|| {
            if let Some(settings) = build {
                cam.set_build_settings(id, settings)
                    .map_err(|e| e.message)?;
            }
            if let Some(settings) = support {
                if let Some(anchor) = previous {
                    cam.move_before(id, anchor).map_err(|e| e.message)?;
                }
                cam.set_support_settings(id, settings)
                    .map_err(|e| e.message)?;
            }
            cam.generate_toolpath(&[id], model).map_err(|e| e.message)?;
            let object = cam.object(id).map_err(|e| e.message)?;
            if !object.error.is_empty() {
                return Err(object.error.clone());
            }
            if let Some(stack) = cam.additive_build(id) {
                return Ok(summary(stack));
            }
            let triangles = cam
                .support_meshes(id)
                .ok_or("generation failed")?
                .iter()
                .map(|(_, m)| m.faces.len())
                .sum::<usize>();
            Ok(format!("{} · {triangles} triangles", object.name))
        })();
        if generated.is_err() {
            if let Some(old) = saved {
                cam.set_build_settings(id, old).map_err(|e| e.message)?;
            } else {
                cam.delete(id).map_err(|e| e.message)?;
            }
        }
        generated
    }

    pub fn show(&mut self, ui: &mut egui::Ui, cam: &CamDocument, root: ObjectId) {
        match self {
            Self::Slices(settings) => {
                ui.horizontal(|ui| {
                    ui.label("Layer height");
                    ui.add(
                        egui::DragValue::new(&mut settings.height)
                            .speed(0.01)
                            .range(0.001..=100.)
                            .suffix(" mm"),
                    );
                });
                let mut hatch = settings.hatch.is_some();
                if ui.checkbox(&mut hatch, "Hatch").changed() {
                    settings.hatch = hatch.then_some((0.4, 0.));
                }
                if let Some((pitch, angle)) = &mut settings.hatch {
                    length(ui, "Spacing", pitch, "mm");
                    let mut degrees = angle.to_degrees();
                    length(ui, "Angle", &mut degrees, "°");
                    *angle = degrees.to_radians();
                }
            }
            Self::Support(strategy, options) => {
                let mut angle = options.critical_angle.to_degrees();
                length(ui, "Overhang angle", &mut angle, "°");
                options.critical_angle = angle.to_radians();
                if matches!(
                    strategy.name,
                    "bar_support" | "edge_bar_support" | "solid_bar_support"
                ) {
                    for (label, v) in [
                        ("Spacing", &mut options.anchor_distance),
                        ("Tip diameter", &mut options.part_width),
                        ("Base diameter", &mut options.platform_width),
                    ] {
                        let mut mm = *v * 10.;
                        length(ui, label, &mut mm, "mm");
                        *v = mm / 10.;
                    }
                }
            }
            Self::Simulate(view) => view.show(ui, cam, root),
            Self::Scene { supports, slices } => {
                ui.checkbox(supports, "Supports");
                ui.checkbox(slices, "Slices");
            }
            Self::File | Self::Analysis { .. } | Self::Statistics => match current(cam, root) {
                Ok(stack) => {
                    ui.label(summary(stack));
                    if let Self::Analysis { plane } = self {
                        draw_slice(ui, stack, plane);
                    }
                }
                Err(e) => {
                    ui.label(e);
                }
            },
        }
    }
}

fn build_operation(cam: &CamDocument, root: ObjectId) -> Option<ObjectId> {
    cam.all_operations(Some(root))
        .into_iter()
        .rev()
        .filter(|&id| !cam.is_effectively_suppressed(id))
        .find(|&id| cam.build_settings(id).is_some())
}
pub(super) fn settings(cam: &CamDocument, root: ObjectId) -> Option<BuildSettings> {
    cam.build_settings(build_operation(cam, root)?)
}

fn current(cam: &CamDocument, root: ObjectId) -> Result<&Build, String> {
    build_operation(cam, root)
        .and_then(|id| cam.additive_build(id))
        .ok_or_else(|| "generate the additive setup first".to_owned())
}
fn limits(stack: &Build) -> Option<(i32, i32)> {
    let mut range = None;
    for (_, part) in &stack.0 {
        let last = part.first + i32::try_from(part.layers.len()).ok()? - 1;
        let (low, high) = range.unwrap_or((part.first, last));
        range = Some((low.min(part.first), high.max(last)));
    }
    range
}
fn summary(stack: &Build) -> String {
    let (a, b) = limits(stack).unwrap_or((1, 0));
    let area: f64 = stack
        .0
        .iter()
        .map(|(_, part)| {
            let total: f64 = part
                .layers
                .iter()
                .flat_map(|l| &l.contours)
                .map(|c| f64::from(c.signed_area()))
                .sum();
            total.abs() * f64::from(part.height)
        })
        .sum();
    format!("{} layers · {area:.2} mm³", b - a + 1)
}
fn draw_slice(ui: &mut egui::Ui, stack: &Build, plane: &mut i32) {
    let Some((a, b)) = limits(stack) else { return };
    *plane = (*plane).clamp(a, b);
    ui.add(egui::Slider::new(plane, a..=b).text("Layer"));
    let Some((_, reference)) = stack.0.first() else {
        return;
    };
    ui.label(format!(
        "Z {:.3} mm",
        f64::from(*plane) * f64::from(reference.height)
    ));
    let layers: Vec<_> = stack
        .0
        .iter()
        .filter_map(|(_, part)| part.layers.get(usize::try_from(*plane - part.first).ok()?))
        .collect();
    let mut min = egui::Pos2::new(f32::INFINITY, f32::INFINITY);
    let mut max = egui::Pos2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
    let mut area = 0.;
    let mut lines = 0;
    for layer in &layers {
        for c in &layer.contours {
            for &p in &c.points {
                min = min.min(p.into());
                max = max.max(p.into());
            }
            area += c.signed_area();
        }
        lines += layer.hatches.len();
    }
    if min.x > max.x {
        ui.label("Empty layer");
        return;
    }
    ui.label(format!("{:.2} mm² · {lines} hatch lines", area.abs()));
    let (rect, painter) = ui.allocate_painter(egui::vec2(320., 235.), egui::Sense::hover());
    let size = max - min;
    let factor =
        0.95 * (rect.rect.width() / size.x.max(0.001)).min(rect.rect.height() / size.y.max(0.001));
    let center = min + size * 0.5;
    let project =
        |[x, y]: [f32; 2]| rect.rect.center() + egui::vec2(x - center.x, center.y - y) * factor;
    for l in layers {
        for line in &l.hatches {
            painter.line_segment(
                line.map(project),
                egui::Stroke::new(0.6, egui::Color32::LIGHT_BLUE),
            );
        }
        for c in &l.contours {
            let mut points: Vec<_> = c.points.iter().copied().map(project).collect();
            if c.closed
                && let Some(&point) = points.first()
            {
                points.push(point);
            }
            painter.add(egui::Shape::line(
                points,
                egui::Stroke::new(1.4, ui.visuals().text_color()),
            ));
        }
    }
}

impl Action {
    pub fn export(
        &self,
        cam: &CamDocument,
        model: &InMemoryModel,
        root: ObjectId,
        choose: impl FnOnce(&str) -> Option<std::path::PathBuf>,
        ask: crate::saving::Ask<'_>,
    ) -> Result<String, String> {
        use cw_cam::{
            additive::tmf::ExportOptions, enums::CAM3MFSupportInclusionType as Inclusion,
        };
        let chosen = choose(if matches!(self, Self::File) {
            "build.cli"
        } else {
            "build.3mf"
        })
        .ok_or("save cancelled")?;
        let target = crate::saving::Target::from(chosen);
        let write = |path: &std::path::Path| match self {
            Self::Scene { supports, slices } => {
                let options = ExportOptions {
                    slices: *slices,
                    supports: if *supports {
                        Inclusion::IncludeAsSupportType
                    } else {
                        Inclusion::NotIncluded
                    },
                    ..Default::default()
                };
                options
                    .export(cam, root, model, path, None)
                    .map(drop)
                    .map_err(|e| e.message)
            }
            Self::File => {
                let file = std::fs::File::create(path).map_err(|e| e.to_string())?;
                current(cam, root)?
                    .write_cli(&file)
                    .map(drop)
                    .map_err(|e| e.to_string())
            }
            _ => Err("select a build export".to_owned()),
        };
        let ((), path) = target.write(ask, write)?;
        Ok(path.display().to_string())
    }
}
