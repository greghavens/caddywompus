//! Local CAM jobs. Resolve every path before writing the first output.
mod assembly;
pub(crate) mod board_dxf;
mod drawing;
mod drill;
mod gerber;
pub mod odb;
mod thermal;
mod tokens;
use super::{
    DrawingKind, EagleFile,
    export::ExportManager,
    plot::{Point, flatten},
    xml::Element as E,
};
use crate::error::EcadError;
use serde_json::Value;
use std::{
    fs,
    path::{Component, Path, PathBuf},
};
type Result<T> = std::result::Result<T, EcadError>;
fn err(e: impl ToString) -> EcadError {
    EcadError::caller(e.to_string())
}
fn timestamp() -> String {
    chrono::Utc::now().format("%Y-%m-%dT%H:%M:%SZ").to_string()
}
/// A job file and its saved design inputs.
#[derive(Clone, Debug)]
pub struct CamExportOptions {
    cam_file: PathBuf,
    /// Saved board to reload for this job.
    pub board_path: PathBuf,
    /// Explicit schematic link. Otherwise look alongside the board.
    pub schematic_path: Option<PathBuf>,
    /// Destination directory.
    pub output_folder: PathBuf,
    /// Active assembly variant on the open design.
    pub variant: String,
}
impl CamExportOptions {
    /// Original job path, only ever opened for reading.
    pub fn cam_file(&self) -> &Path {
        &self.cam_file
    }
}
struct Format {
    inch: bool,
    integer: usize,
    decimal: usize,
}
impl Format {
    fn unit(&self) -> f64 {
        if self.inch { 25.4 } else { 1. }
    }
    fn point(&self, (mut x, mut y): Point, o: &Value) -> Point {
        let a = &o["advanced_options"];
        if a["rotate"] == true {
            (x, y) = (-y, x)
        }
        if a["mirror"] == true {
            x = -x
        }
        if a["upside_down"] == true {
            y = -y
        }
        (
            (x + a["offset_x"].as_f64().unwrap_or_default()) / self.unit(),
            (y + a["offset_y"].as_f64().unwrap_or_default()) / self.unit(),
        )
    }
    fn coord(&self, p: Point, o: &Value) -> String {
        let (x, y) = self.point(p, o);
        let scale = 10f64.powi(self.decimal as i32);
        format!(
            "X{}Y{}",
            (x * scale).round() as i64,
            (y * scale).round() as i64
        )
    }
}
fn relative(s: &str) -> Result<PathBuf> {
    let path = s.replace('\\', "/");
    if path.contains([':', '\0'])
        || path.split('/').any(|v| v == ".." || v == ".")
        || path.starts_with('/')
        || path.is_empty()
    {
        return Err(err("invalid CAM output path"));
    }
    Ok(PathBuf::from(path))
}
fn destination(root: &Path, path: &Path) -> Result<PathBuf> {
    let mut p = root.to_owned();
    for c in path.components() {
        if !matches!(c, Component::Normal(_)) {
            return Err(err("invalid CAM output path"));
        }
        p.push(c);
        match p.symlink_metadata() {
            Ok(m) if m.is_symlink() || (!m.is_dir() && !m.is_file()) => {
                return Err(err("unsafe CAM output"));
            }
            Err(e) if e.kind() != std::io::ErrorKind::NotFound => return Err(err(e)),
            _ => {}
        }
    }
    Ok(p)
}
impl ExportManager<'_> {
    /// Only boards support CAM jobs.
    pub fn create_cam_export_options(&self, path: impl Into<PathBuf>) -> Option<CamExportOptions> {
        let board = self.0.board()?;
        let variant = board
            .child("variantdefs")
            .and_then(|v| v.elements().find(|e| e.attr("current") == Some("yes")))
            .and_then(|e| e.attr("name"))
            .unwrap_or_default()
            .to_owned();
        Some(CamExportOptions {
            cam_file: path.into(),
            board_path: PathBuf::new(),
            output_folder: PathBuf::new(),
            schematic_path: None,
            variant,
        })
    }
    /// Reload the saved design and return absolute paths in job order.
    pub fn execute_cam_export(&self, opts: &CamExportOptions) -> Result<Vec<PathBuf>> {
        if self.0.kind() != Some(DrawingKind::Board)
            || opts.output_folder.as_os_str().is_empty()
            || opts.cam_file.as_os_str().is_empty()
        {
            return Err(err("missing CAM board, job or destination"));
        }
        let job: Value =
            serde_json::from_slice(&fs::read(&opts.cam_file).map_err(err)?).map_err(err)?;
        let file = EagleFile::load(&opts.board_path).map_err(err)?;
        let name = opts
            .board_path
            .file_stem()
            .and_then(|s| s.to_str())
            .ok_or_else(|| err("invalid board path"))?;
        let board = file.board().ok_or_else(|| err("expected board"))?;
        let plot = flatten(board, board, board);
        let mut files = Vec::new();
        let clock = tokens::Clock::now();
        let sch = opts
            .schematic_path
            .clone()
            .unwrap_or_else(|| opts.board_path.with_extension("sch"));
        for section in job["outputs"]
            .as_array()
            .ok_or_else(|| err("missing CAM outputs"))?
        {
            let kind = section["output_type"].as_str().unwrap_or_default();
            if matches!(kind, "image" | "odb++") {
                continue;
            }
            let prefix = section["filename_prefix"].as_str().unwrap_or_default();
            let spec = &section["format_specifier"];
            let fmt = Format {
                inch: job["units"] == "imperial",
                integer: spec["integer"].as_u64().unwrap_or(3) as usize,
                decimal: spec["decimal"].as_u64().unwrap_or(4) as usize,
            };
            if fmt.integer > 9 || fmt.decimal > 9 {
                return Err(err("invalid coordinate precision"));
            }
            if kind == "gerber" && section["generate_job_file"] == true {
                let path = if prefix.is_empty() {
                    "gerber_job.gbrjob".into()
                } else {
                    format!("{prefix}/gerber_job.gbrjob")
                };
                files.push((relative(&path)?, gerber::job(board, name, &plot)?));
            }
            for o in section["outputs"]
                .as_array()
                .ok_or_else(|| err("missing CAM section outputs"))?
            {
                let raw = o["filename_format"]
                    .as_str()
                    .ok_or_else(|| err("missing filename"))?;
                let mut tokens = tokens::Replacer::new();
                for key in [
                    "%DRILLPREFIX",
                    "%ASSEMBLYPREFIX",
                    "%DRAWINGPREFIX",
                    "%PREFIX",
                ] {
                    tokens.set(key, prefix)
                }
                tokens.set("%TEAMHUBNAME", "");
                tokens.set("%PROJECTNAME", "");
                tokens.set("%N", name);
                tokens.set("%E", "brd");
                tokens.set("%NAME", o["name"].as_str().unwrap_or_default());
                let raw = raw
                    .trim_start_matches("%TEAMHUBNAME/")
                    .trim_start_matches("%PROJECTNAME/");
                let path = tokens.expand_at(raw, &clock);
                match o["type"].as_str().unwrap_or_default() {
                    "autodrills" | "excellon" => {
                        for ((from, to), data) in drill::render(board, &fmt, o) {
                            tokens.set("%FROM", &from.to_string());
                            tokens.set("%TO", &to.to_string());
                            files.push((relative(&tokens.expand_at(raw, &clock))?, data))
                        }
                    }
                    "pick_and_place" | "bom" => {
                        let (ext, sep) = match o["output_format"].as_str() {
                            Some("csv") => ("csv", ','),
                            Some("txt") | None => ("txt", '\t'),
                            _ => return Err(err("unsupported assembly format")),
                        };
                        if o["type"] == "bom" {
                            if sch.is_file() {
                                let f = EagleFile::load(&sch).map_err(err)?;
                                let schematic =
                                    f.schematic().ok_or_else(|| err("expected schematic"))?;
                                files.push((
                                    relative(&format!("{path}.{ext}"))?,
                                    assembly::bom(schematic, &opts.variant, sep),
                                ))
                            }
                        } else {
                            for side in ["front", "back"] {
                                tokens.set("%BOARDSIDE", side);
                                let p =
                                    assembly::placement(board, side == "back", &opts.variant, sep);
                                if !p.is_empty() {
                                    files.push((
                                        relative(&format!(
                                            "{}.{ext}",
                                            tokens.expand_at(raw, &clock)
                                        ))?,
                                        p,
                                    ))
                                }
                            }
                        }
                    }
                    "DXF" | "dxf" => {
                        let path = if path.to_ascii_lowercase().ends_with(".dxf") {
                            path
                        } else {
                            format!("{path}.dxf")
                        };
                        files.push((relative(&path)?, drawing::render(&file.doc, name, &fmt, o)?))
                    }
                    "gerber_layer" => files.push((
                        relative(&path)?,
                        gerber::render(board, &plot, &fmt, o, section["version"] == "X2")?,
                    )),
                    _ => return Err(err("unsupported CAM output")),
                }
            }
        }
        let root = std::path::absolute(&opts.output_folder).map_err(err)?;
        let inputs = [&opts.cam_file, &opts.board_path, &sch]
            .into_iter()
            .filter_map(|p| p.canonicalize().ok())
            .collect::<Vec<_>>();
        let mut paths = Vec::new();
        for (path, _) in &files {
            let p = destination(&root, path)?;
            if paths
                .iter()
                .any(|existing: &PathBuf| existing.starts_with(&p) || p.starts_with(existing))
                || p.is_dir()
                || p.canonicalize().is_ok_and(|v| inputs.contains(&v))
            {
                return Err(err("conflicting CAM output path"));
            }
            paths.push(p);
        }
        for (p, (_, data)) in paths.iter().zip(files) {
            let dir = p.parent().ok_or_else(|| err("missing parent folder"))?;
            fs::create_dir_all(dir).map_err(err)?;
            use std::io::Write;
            let mut tmp = tempfile::NamedTempFile::new_in(dir).map_err(err)?;
            tmp.write_all(data.as_bytes()).map_err(err)?;
            tmp.persist(p).map_err(err)?;
        }
        Ok(paths)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    fn file(body: &str) -> EagleFile {
        EagleFile::parse(&format!(
            "<eagle><drawing><board>{body}</board></drawing></eagle>"
        ))
        .unwrap()
    }
    #[test]
    fn saved_drills_paths_and_preflight() {
        let dir = tempfile::tempdir().unwrap();
        let open = file("");
        let manager = open.export_manager();
        let mut opts = manager
            .create_cam_export_options(dir.path().join("test.cam"))
            .unwrap();
        opts.board_path = dir.path().join("saved.brd");
        fs::write(
            &opts.board_path,
            file(r#"<plain><hole x="2" y="3" drill="0.7"/></plain>"#).to_text("\n"),
        )
        .unwrap();
        opts.output_folder = dir.path().join("out");
        let job = |second: &str| {
            json!({"outputs":[{"output_type":"odb++"},{"output_type":"image"},{"output_type":"drill","filename_prefix":"tools","format_specifier":{"integer":3,"decimal":3},"outputs":[{"type":"autodrills","filename_format":"%DRILLPREFIX/%N_%FROM_%TO.xln"},{"type":"excellon","filename_format":second,"drills":{"NPTH":false}}]}]}).to_string()
        };
        for path in [
            "../outside",
            "sub/../../outside",
            r"..\outside",
            "C:/outside",
            "/outside",
            "tools/saved_1_16.xln",
        ] {
            fs::write(opts.cam_file(), job(path)).unwrap();
            assert_eq!(manager.execute_cam_export(&opts).unwrap_err().code(), 3);
            assert!(!opts.output_folder.exists())
        }
        fs::write(opts.cam_file(), job("empty.xln")).unwrap();
        let paths = manager.execute_cam_export(&opts).unwrap();
        assert_eq!(
            paths,
            [
                opts.output_folder.join("tools/saved_1_16.xln"),
                opts.output_folder.join("empty.xln")
            ]
        );
        assert!(
            fs::read_to_string(&paths[0])
                .unwrap()
                .contains("T1\nX2000Y3000\nM30")
        );
        assert!(!fs::read_to_string(&paths[1]).unwrap().contains("T1C"));
        assert_eq!(manager.execute_cam_export(&opts).unwrap(), paths);
    }
    #[test]
    fn asymmetric_contacts_and_variant() {
        let f = file(
            r#"<libraries><library name="L"><packages><package name="P"><pad x="0" y="0"/><pad x="0" y="2"/></package></packages></library></libraries><elements><element name="U" x="3" y="5" rot="MR90" library="L" package="P" value="a"><variant name="alt" value="b"/><variant name="test" populate="no"/></element></elements>"#,
        );
        let board = f.board().unwrap();
        assert_eq!(
            assembly::placement(board, true, "alt", '\t'),
            "U\t4.00\t5.00\t90.00\tb\tP\r\n"
        );
        assert!(assembly::placement(board, true, "test", '\t').is_empty());
        assert!(assembly::placement(board, false, "alt", '\t').is_empty())
    }
    #[test]
    fn gerber_profile() {
        let f = file(r#"<plain><wire x1="1" x2="3" y1="0" y2="1" layer="20" width="0"/></plain>"#);
        let b = f.board().unwrap();
        let fmt = Format {
            inch: false,
            integer: 3,
            decimal: 4,
        };
        let plot = flatten(b, b, b);
        let image = gerber::render(
            b,
            &plot,
            &fmt,
            &json!({"board_outline":true,"layers":[],"config":{"file_function":"Profile"}}),
            true,
        )
        .unwrap();
        assert!(image.contains("%TF.FileFunction,Profile,NP*%"));
        assert!(image.contains("%ADD10C,0.254000*%\nD10*\nX10000Y0D02*\nX30000Y10000D01*\nM02*"))
    }
}
