//! ODB++ output of a board: the product model directory (or archive) with the
//! layer matrix, the `pcb` step, its layers' features, the component layers,
//! the EDA data and the CAD netlist.
//!
//! - [`job`]: the ODB++ section of a CAM job;
//! - [`names`]: entity and object name rules.

pub mod job;
pub mod names;

mod eda;
mod features;

use super::{E, Point, Result, drill, err, gerber};
use crate::eagle::plot::{Plot, Shape, n};
use job::{OdbHeader, OdbLayerConfig, OdbLayerType as Kind, OdbUnits};
use std::fmt::Write as _;

impl OdbHeader {
    fn measure(&self, x: f64) -> f64 {
        if self.units == OdbUnits::Metric {
            x
        } else {
            x / 25.4
        }
    }
    fn point(&self, p: Point) -> String {
        format!("{:.7} {:.7}", self.measure(p.0), self.measure(p.1))
    }
    fn units_line(&self) -> String {
        if !self.export_unit {
            String::new()
        } else if self.units == OdbUnits::Metric {
            "UNITS=MM\n".into()
        } else {
            "UNITS=INCH\n".into()
        }
    }
}

use super::{EagleFile, ExportManager, destination, relative};
use job::{DrillKinds, OdbDielectric, OdbJob, OdbLayerContext, OdbLayerSide as Side};
use std::{
    collections::BTreeMap,
    fs,
    path::{Path, PathBuf},
};
type Files = BTreeMap<String, String>;

fn automatic(board: &E) -> Vec<OdbLayerConfig> {
    let setup = board
        .child("designrules")
        .and_then(|r| {
            r.children_named("param")
                .find(|p| p.attr("name") == Some("layerSetup"))
        })
        .and_then(|e| e.attr("value"))
        .unwrap_or("");
    let mut copper = vec![1, 16];
    copper.extend(
        setup
            .split(|c: char| !c.is_ascii_digit())
            .filter_map(|s| s.parse::<i32>().ok())
            .filter(|x| (2..16).contains(x)),
    );
    copper.sort();
    copper.dedup();
    let mut rows = Vec::new();
    let mut add = |ty: Kind, side: Side, name: String, layers: Vec<i32>| {
        let spans = matches!(ty, Kind::Drill | Kind::Rout);
        rows.push(OdbLayerConfig {
            row: rows.len() as i32 + 1,
            name,
            context: OdbLayerContext::Board,
            layer_type: ty,
            side,
            positive: true,
            layers,
            dielectric: (ty == Kind::Dielectric).then_some(OdbDielectric::Core),
            start_name: if spans { "top".into() } else { String::new() },
            end_name: if spans {
                "bottom".into()
            } else {
                String::new()
            },
            drills: DrillKinds {
                pth: true,
                npth: true,
                via: true,
                pslot: true,
            },
        });
    };
    add(Kind::Component, Side::Top, "comp_+_top".into(), vec![]);
    add(Kind::SolderPaste, Side::Top, "paste_top".into(), vec![31]);
    add(Kind::SilkScreen, Side::Top, "silk_top".into(), vec![21, 25]);
    add(Kind::SolderMask, Side::Top, "mask_top".into(), vec![29]);
    for (i, &n) in copper.iter().enumerate() {
        if i > 0 {
            add(
                Kind::Dielectric,
                Side::Inner,
                format!("core_{i}"),
                vec![copper[i - 1], n],
            )
        }
        let (side, name) = match n {
            1 => (Side::Top, "top".into()),
            16 => (Side::Bottom, "bottom".into()),
            _ => (Side::Inner, format!("route{n}")),
        };
        add(Kind::Signal, side, name, vec![n, 17, 18])
    }
    add(
        Kind::SolderMask,
        Side::Bottom,
        "mask_bottom".into(),
        vec![30],
    );
    add(
        Kind::SilkScreen,
        Side::Bottom,
        "silk_bottom".into(),
        vec![22, 26],
    );
    add(
        Kind::SolderPaste,
        Side::Bottom,
        "paste_bottom".into(),
        vec![32],
    );
    add(Kind::Component, Side::Bottom, "comp_+_bot".into(), vec![]);
    add(
        Kind::Drill,
        Side::None,
        "through_+_hole".into(),
        vec![1, 16],
    );
    add(Kind::Rout, Side::None, "rout".into(), vec![1, 16]);
    rows
}

fn product(board: &E, j: &OdbJob) -> Result<Files> {
    let h = &j.header;
    let mut files = Files::new();
    eda::write(board, j, &mut files)?;
    let mut matrix = String::from("STEP {\n COL=1\n NAME=pcb\n}\n");
    let mut uid = 0;
    let plot = crate::eagle::plot::flatten(board, board, board);
    files.insert(
        "steps/pcb/profile".into(),
        features::profile(&plot, h, &mut uid)?,
    );
    for row in &j.layers {
        writeln!(
            matrix,
            "LAYER {{\n ROW={}\n CONTEXT={}\n TYPE={}\n NAME={}\n POLARITY=POSITIVE",
            row.row,
            row.context.keyword(),
            row.layer_type.keyword(),
            row.name
        )
        .unwrap();
        if let Some(d) = row.dielectric {
            writeln!(matrix, " DIELECTRIC_TYPE={}", d.keyword()).unwrap()
        }
        if matches!(row.layer_type, Kind::Drill | Kind::Rout) {
            for end in [&row.start_name, &row.end_name] {
                if !j
                    .layers
                    .iter()
                    .any(|l| l.name == *end && l.layer_type == Kind::Signal)
                {
                    return Err(err("missing ODB span endpoint"));
                }
            }
            writeln!(
                matrix,
                " START_NAME={}\n END_NAME={}",
                row.start_name, row.end_name
            )
            .unwrap();
        }
        matrix.push_str("}\n");
        if row.layer_type != Kind::Dielectric {
            files.insert(
                format!("steps/pcb/layers/{}/features", row.name),
                features::layer(board, &plot, h, row, &mut uid)?,
            );
        }
    }
    files.insert("matrix/matrix".into(), matrix);
    files.insert(
        "steps/pcb/stephdr".into(),
        format!(
            "{}X_DATUM=0\nY_DATUM=0\nX_ORIGIN=0\nY_ORIGIN=0\n",
            h.units_line()
        ),
    );
    let label = if h.job_name_instead_of_product_model_name {
        "JOB_NAME"
    } else {
        "PRODUCT_MODEL_NAME"
    };
    let date = chrono::Utc::now().format("%Y%m%d.%H%M%S").to_string();
    files.insert("misc/info".into(),format!("{}{label}={}\nODB_VERSION_MAJOR={}\nODB_VERSION_MINOR={}\nCREATION_DATE={date}\nSAVE_DATE={date}\nMAX_UID={uid}\n",h.units_line(),h.output_name,h.version.major(),h.version.minor()));
    Ok(files)
}

fn save(root: &Path, files: Files, job: &OdbHeader, inputs: &[&Path]) -> Result<PathBuf> {
    let prefix = if job.filename_prefix.is_empty() {
        PathBuf::new()
    } else {
        relative(&job.filename_prefix)?
    };
    let parent = destination(root, &prefix)?;
    fs::create_dir_all(&parent).map_err(err)?;
    let staging = tempfile::tempdir_in(&parent).map_err(err)?;
    let name = &job.output_name;
    let folder = staging.path().join(name);
    for dir in ["fonts", "input", "symbols", "user"] {
        fs::create_dir_all(folder.join(dir)).map_err(err)?
    }
    for (file, body) in files {
        let p = folder.join(file);
        fs::create_dir_all(p.parent().unwrap()).map_err(err)?;
        fs::write(p, body).map_err(err)?
    }
    let target = if job.compress_output {
        let path = parent.join(format!("{name}.tgz"));
        if path.try_exists().map_err(err)? {
            let existing = path.canonicalize().map_err(err)?;
            for input in inputs {
                if existing == input.canonicalize().map_err(err)? {
                    return Err(err("archive would overwrite an input"));
                }
            }
        }
        let mut archive = tempfile::NamedTempFile::new_in(&parent).map_err(err)?;
        let encoder =
            flate2::write::GzEncoder::new(archive.as_file_mut(), flate2::Compression::default());
        let mut tar = tar::Builder::new(encoder);
        tar.append_dir_all(name, &folder).map_err(err)?;
        tar.into_inner().map_err(err)?.finish().map_err(err)?;
        archive.persist(&path).map_err(err)?;
        path
    } else {
        let path = parent.join(name);
        if path.try_exists().map_err(err)? {
            return Err(err("ODB destination already exists"));
        }
        fs::rename(folder, &path).map_err(err)?;
        path
    };
    Ok(target)
}

impl ExportManager<'_> {
    /// Export ODB++ separately from the CAM sections. Use a saved board and
    /// optionally a CAM job. Without a matrix derive the stack from design rules.
    pub fn execute_odb_export(
        &self,
        board_path: &Path,
        cam_file: Option<&Path>,
        output: &Path,
    ) -> Result<PathBuf> {
        if self.0.board().is_none() {
            return Err(err("ODB requires a board"));
        }
        let file = EagleFile::load(board_path).map_err(err)?;
        let board = file.board().ok_or_else(|| err("expected board drawing"))?;
        let text = match cam_file {
            Some(p) => fs::read_to_string(p).map_err(err)?,
            None => "{}".into(),
        };
        let mut j = job::parse_job(text.trim_start_matches('\u{feff}')).map_err(err)?;
        if j.layers.is_empty() {
            j.layers = automatic(board)
        }
        j.layers.sort_by_key(|r| r.row);
        let files = product(board, &j)?;
        let mut inputs = vec![board_path];
        inputs.extend(cam_file);
        save(output, files, &j.header, &inputs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Read;
    const BOARD: &str = r#"<eagle><drawing><board>
<plain>
<wire x1="0" y1="0" x2="25.4" y2="0" layer="20"/>
<wire x1="25.4" y1="10" x2="25.4" y2="0" layer="20"/>
<wire x1="0" y1="0" x2="0" y2="10" layer="20"/>
<wire x1="0" y1="10" x2="25.4" y2="10" layer="20"/>
<circle x="18" y="5" radius="1" layer="20"/>
</plain>
<libraries><library name="L"><packages><package name="P">
<smd name="A" x="1" y="0" dx="1" dy="2" layer="1"/>
</package></packages></library></libraries>
<elements><element name="U1" x="4" y="3" rot="MR90" package="P" library="L"/></elements>
<signals><signal name="SIG"><contactref element="U1" pad="A"/>
<via x="5" y="2" drill="0.3" diameter="0.6" extent="1-16"/></signal></signals>
</board></drawing></eagle>"#;
    #[test]
    fn compressed_product_indices_and_geometry() {
        let dir = tempfile::tempdir().unwrap();
        let board = dir.path().join("test.brd");
        fs::write(&board, BOARD).unwrap();
        let file = EagleFile::parse(BOARD).unwrap();
        let path = file
            .export_manager()
            .execute_odb_export(&board, None, dir.path())
            .unwrap();
        let mut tar =
            tar::Archive::new(flate2::read::GzDecoder::new(fs::File::open(path).unwrap()));
        let mut data = Files::new();
        for entry in tar.entries().unwrap() {
            let mut e = entry.unwrap();
            if e.header().entry_type().is_file() {
                let mut body = String::new();
                e.read_to_string(&mut body).unwrap();
                data.insert(e.path().unwrap().to_str().unwrap().into(), body);
            }
        }
        assert!(data["odb/steps/pcb/profile"].contains(" H\n"));
        assert!(data["odb/steps/pcb/eda/data"].contains("NET NET1\nSNT VIA\nSNT TOP B 0 0"));
        assert!(
            data["odb/steps/pcb/layers/comp_+_bot/components"]
                .contains("TOP 0 4.0000000 4.0000000 270.000000 M 1 1 A")
        );
        assert!(data["odb/steps/pcb/layers/through_+_hole/features"].contains("r300.00000"));
        assert!(data["odb/steps/pcb/netlists/cadnet/netlist"].contains("4.0000000 4.0000000 D"));
    }
    #[test]
    fn folder_output_and_input_protection() {
        let dir = tempfile::tempdir().unwrap();
        let board = dir.path().join("test.brd");
        let job = dir.path().join("odb.tgz");
        let file = EagleFile::parse(BOARD).unwrap();
        let manager = file.export_manager();
        fs::write(&board, BOARD).unwrap();
        for body in [
            "{}",
            r#"{"outputs":[{"output_type":"odb++","filename_prefix":"../other"}]}"#,
        ] {
            fs::write(&job, body).unwrap();
            assert!(
                manager
                    .execute_odb_export(&board, Some(&job), dir.path())
                    .is_err()
            );
            assert_eq!(fs::read_to_string(&job).unwrap(), body)
        }
        fs::write(&job,r#"{"units":"imperial","outputs":[{"output_type":"odb++","output_name":"small","export_unit":true}]}"#).unwrap();
        let folder = manager
            .execute_odb_export(&board, Some(&job), dir.path())
            .unwrap();
        let profile = fs::read_to_string(folder.join("steps/pcb/profile")).unwrap();
        assert!(profile.starts_with("UNITS=INCH\n"));
        assert!(profile.contains("1.0000000 "));
        assert!(!profile.contains(" H\n"));
        assert!(!folder.join("steps/pcb/eda/data").exists());
    }
}
