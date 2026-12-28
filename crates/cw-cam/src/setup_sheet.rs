//! Setup-sheet posts use the compact NC stream, without solid stock, fixtures or part files.

use crate::document::{CamDocument, ObjectId, ObjectKind};
use crate::enums::{OperationStates, SetupSheetFormats};
use crate::error::{CamError, CamResult};
use crate::nci::{ArcKind, NciContext, NciRecord as Record, NciTool, NciWriter, tool::ToolCore};
use crate::tool::Tool;
use crate::toolpath::{MoveKind, Toolpath};
use std::io;
use std::path::{Path, PathBuf};

fn sheet_tool(t: &Tool, rpm: f64) -> NciTool {
    let g = &t.geometry;
    let mut tool = NciTool::new(ToolCore {
        unit: 1,
        tool_type: t.tool_type.value() as u32,
        number: t.number as u32,
        cutter_diameter: g.cutter_diameter * 10.,
        tip_diameter: g.tip_diameter * 10.,
        corner_radius: g.corner_radius * 10.,
        taper_angle: g.taper_angle,
        flute_length: g.flute_length * 10.,
        shoulder_length: g.shoulder_length * 10.,
        shaft_diameter: g.shaft_diameter * 10.,
        body_length: g.body_length * 10.,
        thread_pitch: g.thread_pitch * 10.,
        rpm,
        clockwise: rpm >= 0.,
        diameter_offset: t.diameter_offset as u32,
        length_offset: t.length_offset as u32,
        flutes: g.number_of_flutes,
        ..Default::default()
    });
    tool.tool_id = t.number.to_string();
    tool.strings.description.clone_from(&t.description);
    tool.strings.comment.clone_from(&t.comment);
    tool.strings.vendor.clone_from(&t.vendor);
    tool.strings.product_id.clone_from(&t.product_id);
    tool
}

fn text(w: &mut NciWriter, name: &str, value: &str) -> io::Result<()> {
    w.write(&Record::ParamStr {
        name: name.into(),
        value: value.into(),
        wide: !value.is_ascii(),
    })
}

fn movements(w: &mut NciWriter, path: &Toolpath) -> io::Result<()> {
    let mm = |point: [f64; 3]| point.map(|x| (x * 10.) as f32);
    w.write(&Record::SpindleSpeed(path.spindle_speed as f32))?;
    w.write(&Record::Rapid {
        end: mm(path.start),
        flags: 0,
    })?;
    let mut prev = path.start;
    for m in &path.moves {
        let end = mm(m.target);
        let feed = m.feed as f32;
        let flags = m.movement;
        let record = match m.kind {
            MoveKind::Rapid => Record::Rapid { end, flags },
            MoveKind::Linear => Record::Linear { end, feed, flags },
            MoveKind::Arc { center, clockwise } => {
                let circle = prev[..2] == m.target[..2];
                let kind = match (clockwise, circle) {
                    (true, true) => ArcKind::CwCircle,
                    (true, false) => ArcKind::CwArc,
                    (false, true) => ArcKind::CcwCircle,
                    (false, false) => ArcKind::CcwArc,
                };
                Record::Arc {
                    kind,
                    end,
                    center: mm(center),
                    normal: [0., 0., 1.],
                    feed,
                    flags,
                }
            }
        };
        w.write(&record)?;
        prev = m.target;
    }
    Ok(())
}

/// A setup-sheet post run. Paths are local to the post host.
#[derive(Debug)]
pub struct SetupSheet<'a> {
    /// Selected system post.
    pub configuration: &'static str,
    /// File required next to the post.
    pub dependency: &'static str,
    /// Output file.
    pub output: PathBuf,
    /// Program name and comment.
    pub program: &'a str,
    /// Program comment.
    pub comment: &'a str,
    /// Compact NC input in millimeters.
    pub input: Vec<u8>,
}

/// The document host supplies the installed post engine and opens completed sheets.
pub trait SetupSheetHost {
    /// Return false when the post failed.
    fn post(&mut self, sheet: &SetupSheet<'_>) -> CamResult<bool>;
    /// Show a completed file in the document viewer.
    fn open(&mut self, path: &Path) -> CamResult<()>;
}

impl CamDocument {
    fn sheet_input(&self, ids: &[ObjectId]) -> CamResult<Vec<u8>> {
        let mut writer = NciWriter::new();
        let io_error = |e: io::Error| CamError::internal(e.to_string());
        for &id in ids {
            let op = self.object(id)?;
            let Some(path) = self.toolpath(id) else {
                continue;
            };
            let setup = self
                .parent_setup(id)?
                .ok_or_else(|| CamError::bad_call("operation has no setup"))?;
            let write = |w: &mut NciWriter| -> io::Result<()> {
                w.write(&Record::Context(NciContext {
                    unit: 1,
                    internal_id: id as u32,
                    group_id: setup as u32,
                    optional: op.is_optional,
                    ..Default::default()
                }))?;
                if let Some(t) = &op.tool {
                    w.write(&Record::Tool(Box::new(sheet_tool(t, path.spindle_speed))))?;
                }
                text(w, "operation-comment", &op.name)?;
                text(w, "operation-strategy", &op.strategy)?;
                text(w, "operation-notes", &op.notes)?;
                w.write(&Record::Section)?;
                movements(w, path)?;
                w.write(&Record::SectionEnd)
            };
            text(&mut writer, "job-description", &self.object(setup)?.name).map_err(io_error)?;
            write(&mut writer).map_err(io_error)?;
        }
        Ok(writer.into_bytes())
    }

    fn sheet_operations(&self, ids: &[ObjectId]) -> CamResult<Vec<ObjectId>> {
        let mut ops = Vec::new();
        let mut seen = std::collections::BTreeSet::new();
        for &id in ids {
            let operations = if self.object(id)?.kind == ObjectKind::NcProgram {
                self.nc_program_filtered_operations(id)?
            } else {
                self.expand(&[id])
            };
            for op in operations {
                if seen.insert(op)
                    && self.operation_state(op)? == OperationStates::IsValidOperationState
                    && self.toolpath(op).is_some()
                {
                    ops.push(op);
                }
            }
        }
        Ok(ops)
    }

    /// Resolve the complete active toolpath selection before writing a job.
    ///
    /// # Errors
    /// A missing path, a stale operation, or a selection with nothing to machine.
    pub fn output_operations(&self, id: ObjectId) -> CamResult<Vec<ObjectId>> {
        let object = self.object(id)?;
        let selected = self.expand(&[id]);
        for &op in &selected {
            if !self.is_effectively_suppressed(op)
                && (!self.is_toolpath_valid(op) || self.toolpath(op).is_none())
            {
                return Err(CamError::bad_call(format!(
                    "generate {}",
                    self.object(op)?.name
                )));
            }
        }
        let ops = self.sheet_operations(&[id])?;
        if ops.is_empty() {
            return Err(CamError::bad_call(format!(
                "{} contains no active paths",
                object.name
            )));
        }
        Ok(ops)
    }

    /// Write a self-contained printable sheet in the selected machining order.
    ///
    /// # Errors
    /// An ungenerated selection or missing setup.
    pub fn setup_sheet_html(&self, id: ObjectId) -> CamResult<String> {
        use std::fmt::Write;
        let ops = self.output_operations(id)?;
        let html = |s: &str| {
            s.replace('&', "&amp;")
                .replace('<', "&lt;")
                .replace('>', "&gt;")
        };
        let title = html(&self.object(id)?.name);
        let mut out =
            format!("<!doctype html><meta charset=utf-8><title>{title}</title><h1>{title}</h1>");
        let mut last = None;
        for op in ops {
            let setup = self
                .parent_setup(op)?
                .ok_or_else(|| CamError::bad_call("operation has no setup"))?;
            if last != Some(setup) {
                if last.is_some() {
                    out.push_str("</tbody></table>");
                }
                let root = self.object(setup)?;
                let program = root
                    .parameters
                    .text("job_programName", &[])
                    .unwrap_or_default();
                let comment = root
                    .parameters
                    .text("job_programComment", &[])
                    .unwrap_or_default();
                let _ = write!(
                    out,
                    "<h2>{} · {}</h2><p>{}</p>",
                    html(&root.name),
                    html(&program),
                    html(&comment)
                );
                out.push_str("<table><thead><tr><th>Operation</th><th>Tool</th><th>Diameter (mm)</th><th>Speed (rpm)</th><th>Feed distance (mm)</th><th>Rapid distance (mm)</th><th>Time (min)</th></tr></thead><tbody>");
                last = Some(setup);
            }
            let item = self.object(op)?;
            let (tool, diameter) = item.tool.as_ref().map_or_else(
                || (String::new(), String::new()),
                |t| {
                    (
                        format!("T{} {}", t.number, html(&t.description)),
                        format!("{:.3}", 10. * t.geometry.cutter_diameter),
                    )
                },
            );
            let report = self.machining_time(&[op], 1., 30000., 15.)?;
            let rpm = self.toolpath(op).expect("checked path").spindle_speed;
            let _ = write!(
                out,
                "<tr><td>{}<br>{}</td><td>{tool}</td><td>{diameter}</td><td>{rpm:.0}</td><td>{:.2}</td><td>{:.2}</td><td>{:.2}</td></tr>",
                html(&item.name),
                html(&item.notes),
                10. * report.feed_distance,
                10. * report.rapid_distance,
                report.machining_time / 60.
            );
        }
        let report = self.machining_time(&[id], 1., 30000., 15.)?;
        let _ = write!(
            out,
            "</tbody></table><p>{:.2} min · {} tool changes</p>",
            report.machining_time / 60.,
            report.tool_change_count
        );
        Ok(out)
    }

    /// Compact NC stream for the local post, in NC program order.
    ///
    /// # Errors
    /// Incomplete motion, missing tooling, or motion the compact writer cannot represent.
    pub fn nc_program_input_bytes(&self, id: ObjectId) -> CamResult<Vec<u8>> {
        if self.object(id)?.kind != ObjectKind::NcProgram {
            return Err(CamError::bad_call("select an NC program"));
        }
        let ops = self.output_operations(id)?;
        for &op in &ops {
            let item = self.object(op)?;
            let path = self.toolpath(op).expect("checked path");
            if self.instances_of(op) != 1 || path.moves.iter().any(|m| m.tool_axis != [0., 0., 1.])
            {
                return Err(CamError::bad_call(format!(
                    "{} requires transformed motion",
                    item.name
                )));
            }
            if item.tool.is_none() || path.moves.is_empty() {
                return Err(CamError::bad_call(format!(
                    "{} needs a tool and motion",
                    item.name
                )));
            }
        }
        self.sheet_input(&ops)
    }

    /// Post an NC program with an explicitly selected local engine and configuration.
    /// Install the completed file only after the engine produces a nonempty result.
    ///
    /// # Errors
    /// Invalid program, paths or settings, or a failed local post.
    pub fn post_nc_program(
        &self,
        id: ObjectId,
        engine: &Path,
        configuration: &Path,
        output: &Path,
    ) -> CamResult<()> {
        let input = self.nc_program_input_bytes(id)?;
        let parameters = &self.object(id)?.parameters;
        let program = parameters.text("nc_program_name", &[]).unwrap_or_default();
        let comment = parameters
            .text("nc_program_comment", &[])
            .unwrap_or_default();
        if program.trim().is_empty() {
            return Err(CamError::bad_call("missing program number"));
        }
        let unit = match parameters.text("nc_program_unit", &[]).as_deref() {
            Some("Inches") => "0",
            Some("Millimeters" | "DocumentUnit") => "1",
            _ => return Err(CamError::bad_call("invalid output unit")),
        };
        let mut settings = local_settings(configuration.to_path_buf(), &program, &comment, unit)
            .map_err(|e| CamError::unexpected(e.to_string()))?;
        staged_post(engine, &mut settings, output, &input)
            .map_err(|e| CamError::unexpected(e.to_string()))?
            .then_some(())
            .ok_or_else(|| CamError::bad_call("NC post failed or produced no output"))
    }

    /// Expand the selection in order, suppress duplicates and post its valid paths.
    ///
    /// # Errors
    /// Invalid inputs, inaccessible output directory, or a host error.
    pub fn generate_setup_sheet(
        &self,
        ids: &[ObjectId],
        format: SetupSheetFormats,
        folder: &Path,
        open_document: bool,
        host: &mut dyn SetupSheetHost,
    ) -> CamResult<bool> {
        if ids.is_empty() || !folder.is_dir() {
            return Err(CamError::bad_call(
                "missing CAM objects or invalid setup sheet directory",
            ));
        }
        let ops = self.sheet_operations(ids)?;
        let Some(&first) = ops.first() else {
            return Ok(false);
        };
        let (configuration, dependency, ext) = match format {
            SetupSheetFormats::HTMLFormat => ("setup-sheet.cps", "setup-sheet.css", "html"),
            SetupSheetFormats::ExcelFormat if cfg!(windows) => (
                "setup-sheet-excel-2007.cps",
                "setup-sheet-excel-2007-template.xlsx",
                "xlsx",
            ),
            SetupSheetFormats::ExcelFormat => return Ok(false),
        };
        let setup = self
            .parent_setup(first)?
            .ok_or_else(|| CamError::bad_call("operation has no setup"))?;
        let params = &self.object(setup)?.parameters;
        let program = params.text("job_programName", &[]).unwrap_or_default();
        let comment = params.text("job_programComment", &[]).unwrap_or_default();
        if program.is_empty()
            || program.contains(['/', '\\', '\0', ':'])
            || matches!(program.as_str(), "." | "..")
        {
            return Err(CamError::bad_call("invalid setup sheet filename"));
        }
        let sheet = SetupSheet {
            configuration,
            dependency,
            output: folder.join(format!("{program}.{ext}")),
            program: &program,
            comment: &comment,
            input: self.sheet_input(&ops)?,
        };
        if !host.post(&sheet)? {
            return Ok(false);
        }
        if open_document {
            host.open(&sheet.output)?;
        }
        Ok(true)
    }

    /// Run the setup-sheet post over every setup.
    ///
    /// # Errors
    /// As for [`Self::generate_setup_sheet`].
    pub fn generate_all_setup_sheets(
        &self,
        format: SetupSheetFormats,
        folder: &Path,
        open_document: bool,
        host: &mut dyn SetupSheetHost,
    ) -> CamResult<bool> {
        self.generate_setup_sheet(&self.setups(), format, folder, open_document, host)
    }
}

/// A local post installation and the host application's document viewer.
#[derive(Debug)]
pub struct LocalSetupSheetHost<F> {
    /// Post engine executable.
    pub engine: PathBuf,
    /// Directory containing the system posts and their dependencies.
    pub posts: PathBuf,
    /// Called only on request after a successful post.
    pub viewer: F,
}

struct Stage(PathBuf);
impl Stage {
    fn new(folder: &Path) -> io::Result<Self> {
        let dir = folder.join(format!(".{}", uuid::Uuid::new_v4()));
        std::fs::create_dir(&dir)?;
        Ok(Self(dir))
    }
}

impl Drop for Stage {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn local_settings(
    configuration: PathBuf,
    program: &str,
    comment: &str,
    unit: &str,
) -> io::Result<crate::post::PostRunSettings> {
    Ok(crate::post::PostRunSettings {
        configuration,
        builtin_properties: vec![
            ("programName".into(), serde_json::to_string(program)?),
            ("programComment".into(), serde_json::to_string(comment)?),
            ("unit".into(), unit.into()),
        ],
        sandbox: true,
        ..Default::default()
    })
}

fn staged_post(
    engine: &Path,
    settings: &mut crate::post::PostRunSettings,
    output: &Path,
    input: &[u8],
) -> io::Result<bool> {
    use std::fs;
    let folder = output.parent().ok_or(io::ErrorKind::InvalidInput)?;
    let stage = Stage::new(if folder.as_os_str().is_empty() {
        Path::new(".")
    } else {
        folder
    })?;
    settings.input = stage.0.join("path.cnc");
    fs::write(&settings.input, input)?;
    settings.log = stage.0.join("post.log");
    let destination = stage.0.join("result");
    fs::create_dir(&destination)?;
    settings.output = destination.join(output.file_name().ok_or(io::ErrorKind::InvalidInput)?);
    if crate::post::run_engine(engine, settings)?.exit_code != 0
        || !fs::symlink_metadata(&settings.output).is_ok_and(|m| m.is_file() && m.len() > 0)
    {
        return Ok(false);
    }
    fs::rename(&settings.output, output)?;
    Ok(true)
}

impl<F: FnMut(&Path) -> CamResult<()>> SetupSheetHost for LocalSetupSheetHost<F> {
    fn post(&mut self, sheet: &SetupSheet<'_>) -> CamResult<bool> {
        let configuration = self.posts.join(sheet.configuration);
        if !configuration.is_file() || !self.posts.join(sheet.dependency).is_file() {
            return Err(CamError::bad_call("missing setup sheet post or dependency"));
        }
        let mut settings = local_settings(configuration, sheet.program, sheet.comment, "1")
            .map_err(|e| CamError::unexpected(e.to_string()))?;
        staged_post(&self.engine, &mut settings, &sheet.output, &sheet.input)
            .map_err(|e| CamError::unexpected(e.to_string()))
    }
    fn open(&mut self, path: &Path) -> CamResult<()> {
        (self.viewer)(path)
    }
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use crate::{
        enums::{OperationTypes, SetupSheetFormats::HTMLFormat},
        model::InMemoryModel,
        tool::ToolType,
    };
    use cw_math::Point3;
    use std::{fs, os::unix::fs::PermissionsExt};

    #[test]
    fn post_selected_paths_and_keep_last_sheet_on_failure() {
        let tmp = Stage::new(&std::env::temp_dir()).unwrap();
        let folder = &tmp.0;
        let engine = folder.join("engine");
        fs::write(
            &engine,
            r#"#!/bin/sh
while [ "$#" -gt 3 ]; do shift; done
test -f "$1" && test -s "$2" && cp "$2" "$3"
"#,
        )
        .unwrap();
        fs::set_permissions(&engine, fs::Permissions::from_mode(0o700)).unwrap();
        let output = folder.join("1001.html");
        let opened = std::cell::Cell::new(0);
        let mut host = LocalSetupSheetHost {
            engine,
            posts: folder.clone(),
            viewer: |p: &Path| {
                assert_eq!(p, output);
                assert!(p.is_file());
                opened.set(opened.get() + 1);
                Ok(())
            },
        };
        let mut model = InMemoryModel::new();
        let body = model.add_box_body("body", Point3::new(0., 0., 0.), Point3::new(10., 6., 2.));
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.models = vec![body];
        let setup = doc.add_setup(input).unwrap();
        let mut input = doc.create_operation_input("face").unwrap();
        let mut tool = Tool::new("tool", ToolType::FlatEndMill);
        tool.geometry.cutter_diameter = 1.25;
        input.set_tool(tool);
        let op = doc.add_operation(setup, input, &model).unwrap();
        assert!(
            !doc.generate_all_setup_sheets(HTMLFormat, folder, true, &mut host)
                .unwrap()
        );
        doc.generate_toolpath(&[setup], &model).unwrap();
        fs::write(folder.join("setup-sheet.cps"), "").unwrap();
        assert!(
            doc.generate_all_setup_sheets(HTMLFormat, folder, true, &mut host)
                .is_err()
        );
        fs::write(folder.join("setup-sheet.css"), "").unwrap();
        assert!(
            doc.generate_setup_sheet(&[setup, op], HTMLFormat, folder, true, &mut host)
                .unwrap()
        );
        let bytes = fs::read(&output).unwrap();
        let records = crate::nci::read(&bytes).unwrap();
        assert_eq!(
            records
                .iter()
                .filter(|r| matches!(r, Record::Section))
                .count(),
            1
        );
        assert!(
            records
                .iter()
                .any(|r| matches!(r,Record::Tool(t) if t.core.cutter_diameter==12.5))
        );
        let original = doc.object(op).unwrap().name.clone();
        doc.set_name(op, "Face <outside> & top").unwrap();
        let mut program = doc.create_nc_program_input();
        program.operations = vec![setup, op];
        let program = doc.add_nc_program(program).unwrap();
        let html = doc.setup_sheet_html(program).unwrap();
        assert!(html.contains("Face &lt;outside&gt; &amp; top"));
        assert!(html.contains("12.500"));
        assert_eq!(html.matches("<tr><td>").count(), 1);
        let stream = doc.nc_program_input_bytes(program).unwrap();
        assert!(crate::nci::read(&stream).unwrap().iter().any(|r|matches!(r,Record::ParamStr{name,value,..} if name=="operation-comment" && value=="Face <outside> & top")));
        let nc = folder.join("path.cnc");
        let config = folder.join("setup-sheet.cps");
        doc.post_nc_program(program, &host.engine, &config, &nc)
            .unwrap();
        assert_eq!(fs::read(&nc).unwrap(), stream);
        assert!(
            doc.post_nc_program(program, Path::new("/bin/false"), &config, &nc)
                .is_err()
        );
        assert_eq!(fs::read(&nc).unwrap(), stream);
        fs::remove_file(&nc).unwrap();
        doc.set_name(op, &original).unwrap();
        let path = doc.toolpath(op).unwrap();
        assert!(
            records.iter().any(
                |r| matches!(r,Record::Rapid{end,..} if *end==path.start.map(|v|(v*10.) as f32))
            )
        );
        assert!(
            records
                .iter()
                .any(|r| matches!(r,Record::Linear{feed,..} if *feed>0.))
        );
        assert!(
            doc.generate_all_setup_sheets(HTMLFormat, folder, false, &mut host)
                .unwrap()
        );
        host.engine = "/bin/false".into();
        assert!(
            !doc.generate_all_setup_sheets(HTMLFormat, folder, true, &mut host)
                .unwrap()
        );
        assert_eq!(fs::read(output.as_path()).unwrap(), bytes);
        assert_eq!(opened.get(), 1);
        assert_eq!(fs::read_dir(folder).unwrap().count(), 4);
        doc.set_parameter_expression(setup, "job_programName", "'../unsafe'")
            .unwrap();
        assert!(
            doc.generate_all_setup_sheets(HTMLFormat, folder, true, &mut host)
                .is_err()
        );
        doc.clear_toolpath(&[op]).unwrap();
        assert!(doc.nc_program_input_bytes(program).is_err());
        assert!(doc.setup_sheet_html(program).is_err());
        doc.set_suppressed(op, true).unwrap();
        assert!(
            !doc.generate_all_setup_sheets(HTMLFormat, folder, true, &mut host)
                .unwrap()
        );
    }
}
