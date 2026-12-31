//! Nest studies of the design's flat parts: create a study of every nestable component
//! and generate its nests.
use super::*;
use cw_cam::nesting::design_source;

/// Create Nest Study.
pub(super) const CREATE: &str = "MSFNestPrepareNestCmd";
/// Generate the nests of a study.
pub(super) const GENERATE: &str = "MSF.MAGNestCalculateCmd.Generate";

pub(super) enum Action {
    /// A new study of every nestable component, its nests generated on OK when asked.
    Create { generate: bool },
    /// Generate the chosen study.
    Generate { study: usize },
}

impl Action {
    pub fn start(id: &str, cam: &CamDocument) -> Option<Result<Self, String>> {
        Some(match id {
            CREATE => Ok(Self::Create { generate: true }),
            GENERATE => match cam.nesting.studies.len() {
                0 => Err("create a nest study first".into()),
                n => Ok(Self::Generate { study: n - 1 }),
            },
            _ => return None,
        })
    }

    pub fn show(&mut self, ui: &mut egui::Ui, cam: &CamDocument) {
        match self {
            Self::Create { generate } => {
                ui.checkbox(generate, "Generate nests");
            }
            Self::Generate { study } => {
                let name = cam
                    .nesting
                    .studies
                    .get(*study)
                    .map_or("", |s| s.label.as_str());
                egui::ComboBox::from_label("Nest study")
                    .selected_text(name)
                    .show_ui(ui, |ui| {
                        for (i, s) in cam.nesting.studies.iter().enumerate() {
                            ui.selectable_value(study, i, &s.label);
                        }
                    });
            }
        }
    }

    /// Runs the action on the document; the status line it reports.
    pub fn run(&self, doc: &mut OpenDocument) -> Result<String, String> {
        let z_up = doc.scene.up == cw_math::Vector3::Z;
        let (sources, materials) = design_source::nest_sources(doc.design(), z_up);
        let (cam, _) = doc.manufacturing().map_err(|e| e.message().to_owned())?;
        let nesting = &mut cam.nesting;
        let study = match self {
            Self::Create { generate } => {
                design_source::apply(nesting, sources, materials);
                let study = nesting.create_study().ok_or("nesting cannot be prepared")?;
                if !generate {
                    return Ok(format!(
                        "{} · components: {}",
                        nesting.studies[study].label,
                        nesting.studies[study].components.len()
                    ));
                }
                study
            }
            Self::Generate { study } => {
                if *study >= nesting.studies.len() {
                    return Err("select a nest study".into());
                }
                design_source::apply(nesting, sources, materials);
                *study
            }
        };
        let future = nesting.generate_study(study);
        if !future.error.is_empty() {
            return Err(future.error);
        }
        let s = &nesting.studies[study];
        Ok(format!("{} · sheets: {}", s.label, s.sheet_count()))
    }
}
