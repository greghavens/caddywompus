//! Nest sheet export from the outlines stored at generation time.
use super::{
    dxf::{NestDxfExportOptions, sheet_file_names},
    model::{ResultSheet, StudyRecord},
};
use crate::error::{CamError, CamResult};
use cw_math::Vector3;
use cw_translators::formats::{
    cad::{CadDatabase, CadEntity, CadKind, CadVersion, LwVertex},
    dxf::write_dxf,
};
use std::{
    fs,
    io::{self, Write},
    path::{Path, PathBuf},
};

fn convert(sheet: &ResultSheet, options: &NestDxfExportOptions) -> Result<String, String> {
    let outlines: Vec<Vec<[f64; 2]>> =
        serde_json::from_str(&sheet.result_file).map_err(|e| e.to_string())?;
    if outlines.is_empty() {
        return Err("empty sheet geometry".into());
    }
    let mut db = CadDatabase::new();
    db.insunits = 4;
    db.measurement = 1;
    let name = if options.geometry_check_features() & 8 != 0 {
        "0".into()
    } else {
        options.layer_mappings().layer_name_for(1)
    };
    if name.contains(['\r', '\n', '\0']) {
        return Err("invalid DXF layer name".into());
    }
    let layer = db.layer(&name);
    for mut contour in outlines {
        if contour.first() == contour.last() {
            contour.pop();
        }
        if contour.len() < 3 {
            return Err("incomplete outline".into());
        }
        let vertices = contour
            .into_iter()
            .map(|[x, y]| LwVertex {
                x: if options.translation_flags() & 4 == 0 {
                    x
                } else {
                    sheet.lower.0 + sheet.upper.0 - x
                },
                y,
                bulge: 0.,
            })
            .collect();
        db.entities.push(CadEntity::new(
            layer,
            CadKind::LwPolyline {
                vertices,
                elevation: 0.,
                normal: Vector3::Z,
                closed: true,
            },
        ));
    }
    Ok(write_dxf(&db, CadVersion::R2018))
}
fn write(path: &Path, data: &str) -> io::Result<()> {
    let temp = path.with_extension(uuid::Uuid::new_v4().to_string());
    let mut file = fs::File::create_new(&temp)?;
    let result = file.write_all(data.as_bytes());
    drop(file);
    let result = result.and_then(|()| fs::rename(&temp, path));
    if result.is_err() {
        let _ = fs::remove_file(temp);
    }
    result
}

impl StudyRecord {
    /// Write one DXF for each stored layout. Retain earlier files if a later sheet fails.
    /// A missing legacy-export preference disables the synchronous exporter.
    pub fn export_dxf(
        &self,
        options: &NestDxfExportOptions,
        legacy_export: Option<bool>,
    ) -> CamResult<Vec<PathBuf>> {
        let folder = PathBuf::from(options.directory_path());
        if folder.as_os_str().is_empty() || self.sheet_count() == 0 {
            return Err(CamError::bad_call("missing output folder or result sheets"));
        }
        fs::create_dir_all(&folder).map_err(|e| CamError::bad_call(e.to_string()))?;
        let sheets: Vec<_> = self.nests.iter().flat_map(|n| &n.sheets).collect();
        let labels: Vec<_> = sheets.iter().map(|s| s.label.clone()).collect();
        let mut written = Vec::new();
        for (sheet, name) in sheets.into_iter().zip(sheet_file_names(&labels)) {
            let path = folder.join(name);
            let failed = |stage: &str, reason: &str| {
                CamError::bad_call(format!(
                    "{stage} failed for {} after {} files ({reason})",
                    path.display(),
                    written.len()
                ))
            };
            if legacy_export != Some(false) {
                return Err(failed("conversion", "synchronous export disabled"));
            }
            let text = convert(sheet, options).map_err(|e| failed("conversion", &e))?;
            write(&path, &text).map_err(|e| failed("write", &e.to_string()))?;
            written.push(path);
        }
        Ok(written)
    }
}
