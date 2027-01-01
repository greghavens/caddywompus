//! A local job uses a snapshot of the open board, including unsaved edits.
use super::*;
use std::path::PathBuf;

fn failed(error: impl ToString) -> AppError {
    AppError::failed(error.to_string())
}
#[derive(Clone, Copy)]
enum Output {
    Odb,
    Cam,
}
impl Product {
    fn write_job(
        &self,
        kind: Output,
        job: Option<&Path>,
        output: &Path,
    ) -> AppResult<Vec<PathBuf>> {
        if self.file.board().is_none() {
            return Err(AppError::bad_call("select a board"));
        }
        let folder = tempfile::tempdir().map_err(failed)?;
        let name = self
            .path
            .as_deref()
            .and_then(Path::file_name)
            .unwrap_or("board.brd".as_ref());
        let board = folder.path().join(name);
        self.file.save(&board).map_err(failed)?;
        let mgr = self.file.export_manager();
        match kind {
            Output::Odb => mgr
                .execute_odb_export(&board, job, output)
                .map(|f| vec![f])
                .map_err(failed),
            Output::Cam => {
                let mut options = mgr
                    .create_cam_export_options(
                        job.ok_or_else(|| AppError::bad_call("select a local CAM job"))?,
                    )
                    .ok_or_else(|| AppError::bad_call("select a board"))?;
                options.board_path = board;
                options.output_folder = output.to_owned();
                options.schematic_path = self
                    .path
                    .as_ref()
                    .map(|p| p.with_extension("sch"))
                    .filter(|p| p.is_file());
                mgr.execute_cam_export(&options).map_err(failed)
            }
        }
    }
    fn run_job(&self, output: Output) -> AppResult<Option<String>> {
        let job = match output {
            Output::Odb => None,
            Output::Cam => {
                let Some(path) = rfd::FileDialog::new()
                    .add_filter("CAM job", &["cam", "json"])
                    .pick_file()
                else {
                    return Ok(None);
                };
                Some(path)
            }
        };
        let Some(target) = rfd::FileDialog::new().pick_folder() else {
            return Ok(None);
        };
        let (_, files) = crate::saving::fill(&target, &mut confirm, |folder| {
            self.write_job(output, job.as_deref(), folder)
        })
        .map_err(AppError::failed)?;
        Ok(Some(format!(
            "{} outputs · {}",
            files.len(),
            target.display()
        )))
    }
    pub(super) fn exports(&mut self, ui: &mut Ui) -> AppResult<()> {
        let mut action = None;
        let mut pdf = false;
        ui.horizontal(|ui| {
            if self.kind != DrawingKind::Library {
                pdf = ui.button("PDF").clicked();
            }
            if self.kind == DrawingKind::Board {
                if ui.button("CAM job").clicked() {
                    action = Some(Output::Cam);
                }
                if ui.button("ODB++").clicked() {
                    action = Some(Output::Odb);
                }
            }
        });
        if pdf
            && let Some(path) = rfd::FileDialog::new()
                .add_filter("PDF", &["pdf"])
                .set_file_name("circuit.pdf")
                .save_file()
        {
            let ((), dest) = Target::from(path)
                .renamed(|p| p.with_extension("pdf"))
                .write(&mut confirm, |p| self.pdf(p))
                .map_err(AppError::failed)?;
            self.ui.notice = format!("Exported {}", dest.display());
        }
        if let Some(action) = action
            && let Some(status) = self.run_job(action)?
        {
            self.ui.notice = status;
        }
        if !self.ui.notice.is_empty() {
            ui.label(&self.ui.notice);
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn fabrication_uses_the_routed_editor_geometry_including_unsaved_outlines() {
        let mut doc = Product::new(DrawingKind::Board);
        doc.switch_tool(super::super::tools::Tool::Rectangle);
        doc.put((0., 0.)).unwrap();
        doc.put((55., 35.)).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let input = dir.path().join("demo.brd");
        doc.save(&input, true).unwrap();
        let saved = std::fs::read(&input).unwrap();
        doc.switch_tool(super::super::tools::Tool::Drill);
        doc.put((15., 12.)).unwrap();
        let job = dir.path().join("job.cam");
        std::fs::write(
            &job,
            r#"{"outputs":[{"output_type":"odb++","output_name":"trial","export_unit":true}]}"#,
        )
        .unwrap();
        let outputs = doc.write_job(Output::Odb, Some(&job), dir.path()).unwrap();
        assert_eq!(outputs.len(), 1);
        assert!(outputs[0].join("steps/pcb/profile").is_file());
        assert!(outputs[0].join("steps/pcb/layers").is_dir());
        assert_eq!(std::fs::read(input).unwrap(), saved);
        assert!(doc.modified());
    }
}
