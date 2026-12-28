//! NC program definition and local file destinations.
use super::{CamDocument, ObjectId};
use cw_cam::params::{EditContext, ParameterValue};
use eframe::egui;
use std::path::{Path, PathBuf};

#[derive(Default)]
pub(super) struct Program {
    pub by_tool: bool,
    pub inches: bool,
}
impl Program {
    pub fn create(
        &self,
        cam: &mut CamDocument,
        target: ObjectId,
        name: &str,
    ) -> Result<String, String> {
        if cam.expand(&[target]).is_empty() {
            return Err("select operations to post".into());
        }
        let mut input = cam.create_nc_program_input();
        input.display_name = name.trim().to_owned();
        input.operations.push(target);
        for (field, value) in [
            (
                "nc_program_orderByTool",
                ParameterValue::Boolean(self.by_tool),
            ),
            (
                "nc_program_unit",
                ParameterValue::Choice(if self.inches { "Inches" } else { "Millimeters" }.into()),
            ),
        ] {
            input
                .parameters
                .set_value(field, value, EditContext::default())
                .map_err(|e| e.message)?;
        }
        let id = cam.add_nc_program(input).map_err(|e| e.message)?;
        Ok(cam.object(id).map_err(|e| e.message)?.name.clone())
    }

    pub fn show(&mut self, ui: &mut egui::Ui) {
        ui.checkbox(&mut self.by_tool, "Order by tool");
        ui.horizontal(|ui| {
            ui.label("Output units");
            ui.selectable_value(&mut self.inches, false, "mm");
            ui.selectable_value(&mut self.inches, true, "in");
        });
    }
}
#[derive(Default)]
pub(super) struct Post {
    pub engine: PathBuf,
    pub configuration: PathBuf,
}

impl Post {
    pub fn show(&mut self, ui: &mut egui::Ui) {
        for (label, file) in [
            ("Post engine", &mut self.engine),
            ("Post configuration", &mut self.configuration),
        ] {
            ui.horizontal(|ui| {
                if ui.button(label).clicked()
                    && let Some(path) = rfd::FileDialog::new().pick_file()
                {
                    *file = path;
                }
                ui.label(file.display().to_string());
            });
        }
    }
}

pub(super) fn export(
    cam: &CamDocument,
    target: ObjectId,
    post: Option<&Post>,
    save: impl FnOnce(&str) -> Option<PathBuf>,
) -> Result<String, String> {
    let Some(post) = post else {
        let sheet = cam.setup_sheet_html(target).map_err(|e| e.message)?;
        let path = save("setup.html").ok_or("save cancelled")?;
        save_sheet(&path, &sheet).map_err(|e| e.to_string())?;
        return Ok(path.display().to_string());
    };
    if !post.engine.is_file() || !post.configuration.is_file() {
        return Err("select the local post engine and configuration".into());
    }
    let params = &cam.object(target).map_err(|e| e.message)?.parameters;
    let name = params.text("nc_program_filename", &[]).unwrap_or_default();
    let ext = params
        .text("nc_program_nc_extension", &[])
        .unwrap_or_default();
    let filename = format!("{name}{ext}");
    let suggested = Path::new(&filename)
        .file_name()
        .and_then(|n| n.to_str())
        .unwrap_or("1001.nc");
    let path = save(suggested).ok_or("save cancelled")?;
    cam.post_nc_program(target, &post.engine, &post.configuration, &path)
        .map_err(|e| e.message)?;
    Ok(path.display().to_string())
}

fn save_sheet(path: &Path, html: &str) -> std::io::Result<()> {
    use std::io::Write;
    let dir = path.parent().ok_or(std::io::ErrorKind::InvalidInput)?;
    let mut staging = tempfile::NamedTempFile::new_in(dir)?;
    staging.write_all(html.as_bytes())?;
    staging.flush()?;
    staging.persist(path)?;
    Ok(())
}
