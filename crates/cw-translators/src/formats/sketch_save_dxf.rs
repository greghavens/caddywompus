//! `Sketch.saveAsDXF(fullFilename)`: one sketch written with the sketch DXF writer and its
//! default options (points, construction and projected geometry exported, splines kept as
//! splines), in the design's active unit system.
//!
//! The writer itself is [`super::sketch_dxf`]; this module only gathers a
//! [`cw_sketch::Sketch`]'s points and curves for it.

use cw_sketch::{Sketch, SketchEntity, SketchError};

use super::sketch_dxf::{DxfSketch, DxfSketchCurve, DxfSketchPoint, SketchDxfOptions};

/// The writer's view of `sketch`: every point (a point no curve uses is a user point) and
/// every curve the kernel can represent, in creation order.
#[must_use]
pub fn dxf_sketch(sketch: &Sketch) -> DxfSketch {
    let mut out = DxfSketch::default();
    for entity in sketch.iter() {
        match entity {
            SketchEntity::Point(p) => out.points.push(DxfSketchPoint {
                point: p.geometry(),
                projected: p.is_projected(),
                user: sketch.connected_entities(p.id()).is_none(),
            }),
            SketchEntity::Curve(c) => {
                if let Some(curve) = c.geometry().to_curve3d() {
                    out.curves.push(DxfSketchCurve {
                        curve,
                        construction: c.is_construction(),
                        projected: c.is_projected(),
                        layer: None,
                    });
                }
            }
            SketchEntity::Text(_) => {}
        }
    }
    out
}

/// Writes `sketch` to `full_filename` in `active_unit_system` (a unit system id;
/// `custom_length_unit` names the length unit of a `Custom` system). `Ok(false)` when no
/// unit system is set, as the writer then writes nothing.
///
/// # Errors
/// Code 3 for an empty file name; code 2 when the file cannot be written.
pub fn save_as_dxf(
    sketch: &Sketch,
    full_filename: &str,
    active_unit_system: &str,
    custom_length_unit: Option<&str>,
) -> Result<bool, SketchError> {
    if full_filename.is_empty() {
        return Err(SketchError::InvalidArgument("fullFilename"));
    }
    let options = SketchDxfOptions {
        active_unit_system: active_unit_system.to_owned(),
        custom_length_unit: custom_length_unit.map(str::to_owned),
        ..SketchDxfOptions::default()
    };
    super::sketch_dxf::export_sketch_dxf(
        std::path::Path::new(full_filename),
        &[dxf_sketch(sketch)],
        &options,
    )
    .map_err(|_| SketchError::InternalValidation("file_write"))
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Point3;
    use cw_sketch::PointArg;

    fn sketch_with_line_and_point() -> Sketch {
        let mut s = Sketch::new("s", cw_math::Matrix4::IDENTITY);
        s.add_line_by_two_points(
            Some(PointArg::Raw(Point3::new(1.0, 0.0, 0.0))),
            Some(PointArg::Raw(Point3::new(2.0, 1.0, 0.0))),
        )
        .unwrap();
        s.add_point(Some(Point3::new(5.0, 5.0, 0.0))).unwrap();
        s
    }

    #[test]
    fn points_used_by_a_curve_are_not_user_points() {
        let d = dxf_sketch(&sketch_with_line_and_point());
        assert_eq!(d.curves.len(), 1);
        let users: Vec<_> = d
            .points
            .iter()
            .filter(|p| p.user)
            .map(|p| p.point)
            .collect();
        assert!(users.contains(&Point3::new(5.0, 5.0, 0.0)));
        assert!(!users.contains(&Point3::new(1.0, 0.0, 0.0)));
        assert!(!users.contains(&Point3::new(2.0, 1.0, 0.0)));
    }

    #[test]
    fn an_empty_file_name_is_code_3() {
        let e = save_as_dxf(&sketch_with_line_and_point(), "", "CmMKS", None).unwrap_err();
        assert_eq!(e.code(), cw_sketch::SketchErrorCode::BadApiCallError);
    }

    #[test]
    fn the_file_is_the_writers_text_in_the_active_unit() {
        let dir = std::env::temp_dir().join(format!("cw_sketch_save_dxf_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("s.dxf");
        let s = sketch_with_line_and_point();
        assert!(save_as_dxf(&s, path.to_str().unwrap(), "MmMKS", None).unwrap());
        let written = std::fs::read_to_string(&path).unwrap();
        let options = SketchDxfOptions {
            active_unit_system: "MmMKS".into(),
            ..SketchDxfOptions::default()
        };
        let want = super::super::sketch_dxf::write_sketch_dxf(&[dxf_sketch(&s)], &options)
            .unwrap()
            .replace('\n', "\r\n");
        assert_eq!(written, want);
        assert!(written.contains("LINE\r\n"));
        assert!(written.contains("POINT\r\n"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn no_unit_system_writes_nothing() {
        let path = std::env::temp_dir().join(format!("cw_sketch_none_{}.dxf", std::process::id()));
        assert!(
            !save_as_dxf(
                &sketch_with_line_and_point(),
                path.to_str().unwrap(),
                "",
                None
            )
            .unwrap()
        );
        assert!(!path.exists());
    }
}
