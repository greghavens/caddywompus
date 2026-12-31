//! The flat-pattern DXF route (translators-and-derivatives.md §11.2): the curves of a
//! flat pattern are placed on a temporary sketch, each mapped to the layer of its role,
//! and the sketch DXF writer ([`super::sketch_dxf`]) writes that sketch.
//!
//! This is the route the flat-pattern DXF export takes while the unified 2D export is off
//! (the default). A flat-pattern DWG export has no such route: with the unified 2D export
//! off it is refused ([`export_flat_pattern_dwg`]). The layers are fixed by
//! role: `OUTER_PROFILES`, `INTERIOR_PROFILES`, `BEND`, `BEND_EXTENT` and `TEXT`. They are
//! not declared in the layer table (the sketch writer declares only layer `0`); a reader
//! creates them from the entities that name them. No layer template applies.
//!
//! The steps, in order:
//! 1. With spline approximation on, every NURBS curve of the outer profile, the inner
//!    profiles and the text becomes a polyline within the tolerance. Bend centre and
//!    bend extent lines are left as they are.
//! 2. The curves go onto the sketch group by group: outer profile, inner profiles, bend
//!    centre lines, bend extent lines, text. Each sketch curve made from them is projected
//!    geometry and is mapped to its group's layer.
//! 3. When no curve was mapped to a layer the export fails.
//! 4. The sketch is written with the export unit, the design's unit system and the two
//!    line switches; every other switch of the sketch writer keeps its default (points,
//!    construction and projected geometry written, splines kept as splines).

use std::path::Path;

use cw_geom::{Curve3D, Polyline3D};
use cw_math::CurveEvaluator;

use super::export2d::{Document, Export2DUnit, GeometryCategory, LayerTemplate, sample_curve};
use super::flat_pattern::FlatPatternCurves;
use super::sketch_dxf::{DxfSketch, DxfSketchCurve, SketchDxfOptions, write_sketch_dxf};
use crate::error::{Result, TranslatorError};

/// The name of the temporary sketch the curves are placed on.
pub const SKETCH_NAME: &str = "Sketch DXF";

/// The layer names of the route, one per curve group.
pub mod layers {
    /// The outer profile.
    pub const OUTER_PROFILES: &str = "OUTER_PROFILES";
    /// The inner profiles.
    pub const INTERIOR_PROFILES: &str = "INTERIOR_PROFILES";
    /// The bend centre lines.
    pub const BEND: &str = "BEND";
    /// The bend extent lines.
    pub const BEND_EXTENT: &str = "BEND_EXTENT";
    /// The outline curves of the pattern's sketch text.
    pub const TEXT: &str = "TEXT";
}

/// The message id of a failed flat-pattern DXF export.
pub const EXPORT_FAILED: &str = "FPExportDXFError";

/// The options of a flat-pattern DXF export, with the request's defaults.
#[derive(Clone, Debug, PartialEq)]
pub struct FlatPatternDxfOptions {
    /// The unit to write in (a unit system id); empty uses `active_unit_system`.
    pub export_units: String,
    /// The design's active unit system id; empty means none (nothing is written).
    pub active_unit_system: String,
    /// The length unit of a `Custom` unit system.
    pub custom_length_unit: Option<String>,
    /// Approximate the NURBS curves of the profiles and the text by polylines.
    pub spline_to_polyline: bool,
    /// The approximation tolerance (cm).
    pub spline_to_polyline_tolerance: f64,
    /// Write bend centre lines.
    pub include_center_line: bool,
    /// Write bend extent lines.
    pub include_extent_line: bool,
}

impl Default for FlatPatternDxfOptions {
    fn default() -> Self {
        Self {
            export_units: String::new(),
            active_unit_system: String::new(),
            custom_length_unit: None,
            spline_to_polyline: true,
            spline_to_polyline_tolerance: 0.01,
            include_center_line: true,
            include_extent_line: true,
        }
    }
}

impl FlatPatternDxfOptions {
    /// The options the sketch writer is given: the unit, the unit system and the two
    /// line switches; the writer's other switches keep their defaults.
    #[must_use]
    pub fn sketch_options(&self) -> SketchDxfOptions {
        SketchDxfOptions {
            save_to_units: self.export_units.clone(),
            active_unit_system: self.active_unit_system.clone(),
            custom_length_unit: self.custom_length_unit.clone(),
            include_center_line: self.include_center_line,
            include_extent_line: self.include_extent_line,
            ..SketchDxfOptions::default()
        }
    }
}

/// A NURBS curve as a polyline within `tol`; any other curve unchanged.
fn approximated(c: &Curve3D, tol: f64) -> Result<Curve3D> {
    if !matches!(c, Curve3D::Nurbs(_)) {
        return Ok(c.clone());
    }
    let r = c.parameter_range();
    let points = sample_curve(c, r.start, r.end, tol);
    Polyline3D::create(points)
        .map(Curve3D::Polyline)
        .map_err(|e| {
            TranslatorError::failed(format!("spline approximation: {e}"))
                .with_message_id(EXPORT_FAILED)
        })
}

/// The temporary sketch of a flat pattern's curves: every curve projected and mapped to
/// its group's layer, groups in route order.
///
/// # Errors
/// A spline cannot be approximated.
pub fn flat_pattern_sketch(
    curves: &FlatPatternCurves,
    options: &FlatPatternDxfOptions,
) -> Result<DxfSketch> {
    let convert = |list: &[Curve3D]| -> Result<Vec<Curve3D>> {
        if options.spline_to_polyline {
            list.iter()
                .map(|c| approximated(c, options.spline_to_polyline_tolerance))
                .collect()
        } else {
            Ok(list.to_vec())
        }
    };
    let groups: [(Vec<Curve3D>, &str); 5] = [
        (convert(&curves.outer)?, layers::OUTER_PROFILES),
        (convert(&curves.inner)?, layers::INTERIOR_PROFILES),
        (curves.bend_centre.clone(), layers::BEND),
        (curves.bend_extent.clone(), layers::BEND_EXTENT),
        (convert(&curves.text)?, layers::TEXT),
    ];
    let mut sketch = DxfSketch::default();
    for (list, layer) in groups {
        for curve in list {
            sketch.curves.push(DxfSketchCurve {
                curve,
                construction: false,
                projected: true,
                layer: Some(layer.to_owned()),
            });
        }
    }
    Ok(sketch)
}

/// The DXF text of a flat pattern; `Ok(None)` when no unit system is set (the writer
/// then writes nothing).
///
/// # Errors
/// [`EXPORT_FAILED`] when the pattern has no curve to write, or a spline cannot be
/// approximated.
pub fn write_flat_pattern_dxf(
    curves: &FlatPatternCurves,
    options: &FlatPatternDxfOptions,
) -> Result<Option<String>> {
    let sketch = flat_pattern_sketch(curves, options)?;
    if sketch.curves.is_empty() {
        return Err(
            TranslatorError::failed("the flat pattern has no curve to export")
                .with_message_id(EXPORT_FAILED),
        );
    }
    Ok(write_sketch_dxf(&[sketch], &options.sketch_options()))
}

/// Writes a flat pattern to `path` as DXF with CR LF line ends.
///
/// # Errors
/// [`EXPORT_FAILED`] when the pattern has no curve to write, a spline cannot be
/// approximated, no unit system is set (nothing is written) or the file cannot be
/// written.
pub fn export_flat_pattern_dxf(
    path: &Path,
    curves: &FlatPatternCurves,
    options: &FlatPatternDxfOptions,
) -> Result<()> {
    let Some(text) = write_flat_pattern_dxf(curves, options)? else {
        return Err(
            TranslatorError::failed("no unit system to write the flat pattern in")
                .with_message_id(EXPORT_FAILED),
        );
    };
    let text = text.replace('\n', "\r\n");
    cw_design::export::place::place(path, cw_design::export::place::Allowed::Any, |p| {
        std::fs::write(p, &text)
    })
    .map(drop)
    .map_err(|e| TranslatorError::io(path, &e.into(), true).with_message_id(EXPORT_FAILED))
}

/// A flat-pattern DWG export. DWG goes only through the unified 2D export, which is off,
/// so the request is refused and nothing is written.
///
/// # Errors
/// Always: DWG output needs the unified 2D export.
pub fn export_flat_pattern_dwg(
    _path: &Path,
    _curves: &FlatPatternCurves,
    _options: &FlatPatternDxfOptions,
) -> Result<()> {
    Err(TranslatorError::unsupported(
        "flat-pattern DWG output needs the unified 2D export, which is turned off",
    ))
}

/// The message id of the unified route's generic failure.
pub const EXPORT_2D_FAILED: &str = "FPExport2DError";

/// The message id of a unit the unified route cannot write in.
pub const UNSUPPORTED_UNIT: &str = "FPExportDXFUnsupportedUnit";

/// The message id of the micron, which the unified route refuses.
pub const MICRON_NOT_SUPPORTED: &str = "FPExportMicronNotSupported";

/// The message id of the warning raised when a `Custom` unit system's length unit is the
/// nautical mile: the export goes on in centimetres.
pub const NAUTICAL_MILE_NOT_SUPPORTED: &str = "nauticalMileNotSupportedWarning";

/// The warning the unified route raises for `options` before it writes: the nautical-mile
/// warning when no export unit is set and the `Custom` unit system's length unit is the
/// nautical mile.
#[must_use]
pub fn unified_unit_warning(options: &FlatPatternDxfOptions) -> Option<&'static str> {
    (options.export_units.is_empty()
        && options.active_unit_system == "Custom"
        && options.custom_length_unit.as_deref() == Some("nauticalMile"))
    .then_some(NAUTICAL_MILE_NOT_SUPPORTED)
}

/// The unit-system id the unified route writes in: the export unit, else the design's
/// unit system, a `Custom` system by its active length unit
/// ([`Export2DUnit::custom_system_id`]).
#[must_use]
pub fn unified_unit_id(options: &FlatPatternDxfOptions) -> String {
    if !options.export_units.is_empty() {
        options.export_units.clone()
    } else if options.active_unit_system == "Custom" {
        Export2DUnit::custom_system_id(options.custom_length_unit.as_deref())
    } else {
        options.active_unit_system.clone()
    }
}

/// The 2D export document of a flat pattern in `unit`: the built-in default template,
/// then the curve groups on the layers of their categories, in order: the outer profile
/// (outer profile), the inner profiles (interior profile), the bend centre lines when
/// they are included (front bend centre), the bend extent lines when they are included
/// (bend extent), the text (text). The profiles and the text are approximated as for the
/// sketch route. `None` when a group cannot be added or nothing was added.
///
/// # Errors
/// A spline cannot be approximated.
pub fn unified_document(
    curves: &FlatPatternCurves,
    options: &FlatPatternDxfOptions,
    unit: Export2DUnit,
) -> Result<Option<Document>> {
    let convert = |list: &[Curve3D]| -> Result<Vec<Curve3D>> {
        if options.spline_to_polyline {
            list.iter()
                .map(|c| approximated(c, options.spline_to_polyline_tolerance))
                .collect()
        } else {
            Ok(list.to_vec())
        }
    };
    let mut doc = Document {
        units: Some(unit),
        ..Document::default()
    };
    let Some(template) = LayerTemplate::builtin("Fusion Default") else {
        return Ok(None);
    };
    doc.apply_template(&template);
    let none = Vec::new();
    let groups = [
        (convert(&curves.outer)?, GeometryCategory::OuterProfile),
        (convert(&curves.inner)?, GeometryCategory::InteriorProfile),
        (
            if options.include_center_line {
                curves.bend_centre.clone()
            } else {
                none.clone()
            },
            GeometryCategory::BendCenterFront,
        ),
        (
            if options.include_extent_line {
                curves.bend_extent.clone()
            } else {
                none
            },
            GeometryCategory::BendExtent,
        ),
        (convert(&curves.text)?, GeometryCategory::Text),
    ];
    for (list, category) in groups {
        let Some(layer) = doc.layer_for_category(category) else {
            return Ok(None);
        };
        if doc.add_curves(&list, layer).is_err() {
            return Ok(None);
        }
    }
    Ok((!doc.entities.is_empty()).then_some(doc))
}

/// A flat-pattern export through the unified 2D export (when its feature switch is on):
/// DXF or DWG by the name's extension, as [`Document::write`] writes it.
///
/// The unit comes from [`unified_unit_id`]. A unit the 2D export does not know fails
/// with [`UNSUPPORTED_UNIT`]; the micron fails with [`MICRON_NOT_SUPPORTED`]. A document
/// that cannot be built fails with [`EXPORT_2D_FAILED`], as does a write error without a
/// message of its own; other write errors take theirs ([`WriteError::message_id`]).
///
/// # Errors
/// As above, or a spline cannot be approximated.
///
/// On success, the warning raised on the way ([`unified_unit_warning`]), if any.
pub fn export_flat_pattern_unified(
    path: &Path,
    curves: &FlatPatternCurves,
    options: &FlatPatternDxfOptions,
) -> Result<Option<&'static str>> {
    let warning = unified_unit_warning(options);
    let id = unified_unit_id(options);
    let Some(unit) = Export2DUnit::from_unit_system(&id) else {
        return Err(
            TranslatorError::unsupported(format!("unit system {id} cannot be exported"))
                .with_message_id(UNSUPPORTED_UNIT),
        );
    };
    if unit == Export2DUnit::Micron {
        return Err(
            TranslatorError::unsupported("the 2D export does not write microns")
                .with_message_id(MICRON_NOT_SUPPORTED),
        );
    }
    let Some(doc) = unified_document(curves, options, unit)? else {
        return Err(
            TranslatorError::failed("the flat pattern has no curve to export")
                .with_message_id(EXPORT_2D_FAILED),
        );
    };
    doc.write(&path.to_string_lossy()).map_err(|e| {
        TranslatorError::failed(format!("2D export write error {}", e.code()))
            .with_message_id(e.message_id().unwrap_or(EXPORT_2D_FAILED))
    })?;
    Ok(warning)
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_geom::{Circle3D, Line3D};
    use cw_math::{Point3, Vector3};

    fn p(x: f64, y: f64) -> Point3 {
        Point3::new(x, y, 0.0)
    }

    fn line(a: Point3, b: Point3) -> Curve3D {
        Curve3D::Line(Line3D::create(a, b).unwrap())
    }

    fn spline() -> Curve3D {
        Curve3D::Nurbs(
            cw_nurbs::NurbsCurve3::create_non_rational(
                &[p(0.0, 6.0), p(3.0, 8.0), p(7.0, 4.0), p(10.0, 6.0)],
                3,
                &[0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0],
                false,
            )
            .unwrap(),
        )
    }

    /// A 10 x 6 plate with one hole, one bend line and two extent lines.
    fn plate() -> FlatPatternCurves {
        FlatPatternCurves {
            outer: vec![
                line(p(0.0, 0.0), p(10.0, 0.0)),
                line(p(10.0, 0.0), p(10.0, 6.0)),
                line(p(10.0, 6.0), p(0.0, 6.0)),
                line(p(0.0, 6.0), p(0.0, 0.0)),
            ],
            inner: vec![Curve3D::Circle(
                Circle3D::create_by_center(p(3.0, 3.0), Vector3::Z, 1.0).unwrap(),
            )],
            bend_centre: vec![line(p(0.0, 5.0), p(10.0, 5.0))],
            bend_extent: vec![
                line(p(0.0, 4.5), p(10.0, 4.5)),
                line(p(0.0, 5.5), p(10.0, 5.5)),
            ],
            text: Vec::new(),
        }
    }

    fn mm() -> FlatPatternDxfOptions {
        FlatPatternDxfOptions {
            active_unit_system: "MmMKS".into(),
            ..FlatPatternDxfOptions::default()
        }
    }

    fn entities(text: &str) -> &str {
        let a = text.find("2\nENTITIES\n").unwrap() + "2\nENTITIES\n".len();
        let b = text[a..].find("0\nENDSEC\n").unwrap();
        &text[a..a + b]
    }

    fn entity_layers(text: &str) -> Vec<(String, String)> {
        let lines: Vec<&str> = entities(text).lines().collect();
        let mut out = Vec::new();
        let mut kind = String::new();
        for pair in lines.chunks(2) {
            match pair {
                ["0", k] => kind = (*k).to_owned(),
                ["8", l] => out.push((kind.clone(), (*l).to_owned())),
                _ => {}
            }
        }
        out
    }

    #[test]
    fn request_defaults() {
        let o = FlatPatternDxfOptions::default();
        assert!(o.spline_to_polyline && o.include_center_line && o.include_extent_line);
        assert_eq!(o.spline_to_polyline_tolerance, 0.01);
        let s = mm().sketch_options();
        // The sketch writer's own switches keep their defaults.
        assert!(!s.spline_to_polyline && s.export_points && s.export_construction);
        assert!(s.export_projected);
        assert_eq!(s.save_to_units, "");
        assert_eq!(s.active_unit_system, "MmMKS");
    }

    #[test]
    fn groups_in_route_order_on_their_layers() {
        let mut c = plate();
        c.text = vec![line(p(1.0, 1.0), p(2.0, 1.0))];
        let sketch = flat_pattern_sketch(&c, &mm()).unwrap();
        let layers: Vec<&str> = sketch
            .curves
            .iter()
            .map(|c| c.layer.as_deref().unwrap())
            .collect();
        assert_eq!(
            layers,
            [
                "OUTER_PROFILES",
                "OUTER_PROFILES",
                "OUTER_PROFILES",
                "OUTER_PROFILES",
                "INTERIOR_PROFILES",
                "BEND",
                "BEND_EXTENT",
                "BEND_EXTENT",
                "TEXT"
            ]
        );
        assert!(sketch.curves.iter().all(|c| c.projected && !c.construction));
        assert!(sketch.points.is_empty() && sketch.text.is_empty());
    }

    #[test]
    fn written_entities_and_undeclared_layers() {
        let text = write_flat_pattern_dxf(&plate(), &mm()).unwrap().unwrap();
        assert_eq!(
            entity_layers(&text),
            [
                ("LWPOLYLINE".to_owned(), "OUTER_PROFILES".to_owned()),
                ("CIRCLE".to_owned(), "INTERIOR_PROFILES".to_owned()),
                ("LINE".to_owned(), "BEND".to_owned()),
                ("LINE".to_owned(), "BEND_EXTENT".to_owned()),
                ("LINE".to_owned(), "BEND_EXTENT".to_owned()),
            ]
        );
        // Only layer 0 is declared; the route's layers come from the entities.
        assert_eq!(text.matches("\n0\nLAYER\n").count(), 1);
        assert!(!text.contains("2\nOUTER_PROFILES\n"));
        // Millimetres.
        assert!(text.contains("9\n$INSUNITS\n70\n4\n"));
        assert!(entities(&text).contains("10\n100\n20\n0\n"));
        let inch = FlatPatternDxfOptions {
            export_units: "InchImperial".into(),
            ..mm()
        };
        let text = write_flat_pattern_dxf(&plate(), &inch).unwrap().unwrap();
        assert!(text.contains("9\n$INSUNITS\n70\n1\n"));
    }

    #[test]
    fn downward_hole_in_object_coordinates() {
        // A flat body facing down gives its holes the normal (0, 0, -1): the circle is
        // written in that normal's object coordinates, so its X is mirrored.
        let mut c = plate();
        c.inner = vec![Curve3D::Circle(
            Circle3D::create_by_center(p(7.0, 5.0), Vector3::new(0.0, 0.0, -1.0), 1.0).unwrap(),
        )];
        let text = write_flat_pattern_dxf(&c, &mm()).unwrap().unwrap();
        assert!(entities(&text).contains(
            "8\nINTERIOR_PROFILES\n100\nAcDbCircle\n10\n-70\n20\n50\n30\n0\n40\n10\n210\n0\n220\n0\n230\n-1\n"
        ));
    }

    #[test]
    fn line_switches() {
        let o = FlatPatternDxfOptions {
            include_center_line: false,
            include_extent_line: false,
            ..mm()
        };
        let text = write_flat_pattern_dxf(&plate(), &o).unwrap().unwrap();
        let layers: Vec<String> = entity_layers(&text).into_iter().map(|(_, l)| l).collect();
        assert_eq!(layers, ["OUTER_PROFILES", "INTERIOR_PROFILES"]);
        let o = FlatPatternDxfOptions {
            include_extent_line: false,
            ..mm()
        };
        let text = write_flat_pattern_dxf(&plate(), &o).unwrap().unwrap();
        let layers: Vec<String> = entity_layers(&text).into_iter().map(|(_, l)| l).collect();
        assert_eq!(layers, ["OUTER_PROFILES", "INTERIOR_PROFILES", "BEND"]);
    }

    #[test]
    fn splines_of_profiles_and_text_only_become_polylines() {
        let mut c = plate();
        c.outer[2] = spline();
        c.text = vec![spline()];
        c.bend_centre = vec![spline()];
        let sketch = flat_pattern_sketch(&c, &mm()).unwrap();
        let kinds: Vec<(&str, bool)> = sketch
            .curves
            .iter()
            .map(|k| {
                (
                    k.layer.as_deref().unwrap(),
                    matches!(k.curve, Curve3D::Polyline(_)),
                )
            })
            .collect();
        assert!(kinds.contains(&("OUTER_PROFILES", true)));
        assert!(kinds.contains(&("TEXT", true)));
        assert!(kinds.contains(&("BEND", false)));
        let Curve3D::Polyline(poly) = &sketch.curves[2].curve else {
            panic!("not a polyline");
        };
        let pts = poly.points();
        assert!(pts[0].distance_to(p(0.0, 6.0)) < 1e-12);
        assert!(pts[pts.len() - 1].distance_to(p(10.0, 6.0)) < 1e-12);
        assert!(pts.len() > 4);
        // Off: splines stay splines.
        let keep = FlatPatternDxfOptions {
            spline_to_polyline: false,
            ..mm()
        };
        let sketch = flat_pattern_sketch(&c, &keep).unwrap();
        assert!(matches!(sketch.curves[2].curve, Curve3D::Nurbs(_)));
        // A coarser tolerance gives fewer points.
        let coarse = FlatPatternDxfOptions {
            spline_to_polyline_tolerance: 0.5,
            ..mm()
        };
        let Curve3D::Polyline(rough) = &flat_pattern_sketch(&c, &coarse).unwrap().curves[2].curve
        else {
            panic!("not a polyline");
        };
        assert!(rough.points().len() < pts.len());
    }

    #[test]
    fn nothing_to_write_fails() {
        let e = write_flat_pattern_dxf(&FlatPatternCurves::default(), &mm()).unwrap_err();
        assert_eq!(e.message_id, Some(EXPORT_FAILED));
        // No unit system: the writer writes nothing.
        assert!(
            write_flat_pattern_dxf(&plate(), &FlatPatternDxfOptions::default())
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn dwg_is_refused_without_writing() {
        let dir = std::env::temp_dir().join(format!("cw_fp_dwg_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("fp.dwg");
        let e = export_flat_pattern_dwg(&f, &plate(), &mm()).unwrap_err();
        assert_eq!(e.kind, crate::error::ErrorKind::Unsupported);
        assert!(!f.exists());
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The layer name of each document entity, in order.
    fn doc_layers(d: &Document) -> Vec<&str> {
        d.entities
            .iter()
            .map(|e| d.layers[e.layer].name.as_str())
            .collect()
    }

    #[test]
    fn unified_route_puts_each_group_on_its_category_layer() {
        let mut c = plate();
        c.text = vec![line(p(1.0, 1.0), p(2.0, 1.0))];
        let d = unified_document(&c, &mm(), Export2DUnit::Millimeter)
            .unwrap()
            .unwrap();
        assert_eq!(d.units, Some(Export2DUnit::Millimeter));
        // The outer loop is chained into one closed entity; the rest follow in order.
        assert_eq!(
            doc_layers(&d),
            [
                "OUTER_PROFILES",
                "INTERIOR_PROFILES",
                "BEND",
                "BEND_EXTENT",
                "BEND_EXTENT",
                "TEXT"
            ]
        );
        // The two line switches drop their groups.
        let off = FlatPatternDxfOptions {
            include_center_line: false,
            include_extent_line: false,
            ..mm()
        };
        let d = unified_document(&c, &off, Export2DUnit::Millimeter)
            .unwrap()
            .unwrap();
        assert_eq!(
            doc_layers(&d),
            ["OUTER_PROFILES", "INTERIOR_PROFILES", "TEXT"]
        );
        // Nothing to add: no document.
        let empty = FlatPatternCurves {
            outer: Vec::new(),
            inner: Vec::new(),
            bend_centre: Vec::new(),
            bend_extent: Vec::new(),
            text: Vec::new(),
        };
        assert!(
            unified_document(&empty, &mm(), Export2DUnit::Millimeter)
                .unwrap()
                .is_none()
        );
    }

    #[test]
    fn unified_route_unit_and_refusals() {
        assert_eq!(unified_unit_id(&mm()), "MmMKS");
        let custom = FlatPatternDxfOptions {
            active_unit_system: "Custom".into(),
            custom_length_unit: Some("inch".into()),
            ..FlatPatternDxfOptions::default()
        };
        assert_eq!(unified_unit_id(&custom), "InchImperial");
        let chosen = FlatPatternDxfOptions {
            export_units: "Imperial".into(),
            ..custom.clone()
        };
        assert_eq!(unified_unit_id(&chosen), "Imperial");
        let dir = std::env::temp_dir().join(format!("cw_fp_unified_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let micron = FlatPatternDxfOptions {
            active_unit_system: "Micron".into(),
            ..FlatPatternDxfOptions::default()
        };
        let f = dir.join("fp.dxf");
        let e = export_flat_pattern_unified(&f, &plate(), &micron).unwrap_err();
        assert_eq!(e.message_id, Some(MICRON_NOT_SUPPORTED));
        let none = FlatPatternDxfOptions::default();
        let e = export_flat_pattern_unified(&f, &plate(), &none).unwrap_err();
        assert_eq!(e.message_id, Some(UNSUPPORTED_UNIT));
        assert!(!f.exists());
        // DXF and DWG are both written, by the name's extension.
        assert_eq!(
            export_flat_pattern_unified(&f, &plate(), &mm()).unwrap(),
            None
        );
        let text = std::fs::read_to_string(&f).unwrap();
        assert!(
            text.contains("AC1032"),
            "the 2D export writes the 2018 release"
        );
        assert!(text.contains("OUTER_PROFILES") && text.contains("BEND_EXTENT"));
        let g = dir.join("fp.dwg");
        export_flat_pattern_unified(&g, &plate(), &mm()).unwrap();
        assert!(std::fs::read(&g).unwrap().starts_with(b"AC1032"));
        // A custom system in nautical miles is written in centimetres, with a warning;
        // a chosen export unit raises none.
        let nautical = FlatPatternDxfOptions {
            active_unit_system: "Custom".into(),
            custom_length_unit: Some("nauticalMile".into()),
            ..FlatPatternDxfOptions::default()
        };
        assert_eq!(
            export_flat_pattern_unified(&f, &plate(), &nautical).unwrap(),
            Some(NAUTICAL_MILE_NOT_SUPPORTED)
        );
        let text = std::fs::read_to_string(&f).unwrap();
        let lines: Vec<&str> = text.lines().map(str::trim).collect();
        let at = lines.iter().position(|l| *l == "$INSUNITS").unwrap();
        assert_eq!(lines[at + 2], "5", "centimetres");
        let chosen_nautical = FlatPatternDxfOptions {
            export_units: "MmMKS".into(),
            ..nautical
        };
        assert_eq!(unified_unit_warning(&chosen_nautical), None);
        // A missing folder takes its own message.
        let e = export_flat_pattern_unified(&dir.join("no/fp.dxf"), &plate(), &mm()).unwrap_err();
        assert_eq!(e.message_id, Some("FPExportFolderNotFound"));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn file_has_crlf_line_ends() {
        let dir = std::env::temp_dir().join(format!("cw_fp_dxf_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let f = dir.join("fp.dxf");
        export_flat_pattern_dxf(&f, &plate(), &mm()).unwrap();
        let bytes = std::fs::read(&f).unwrap();
        assert!(bytes.ends_with(b"0\r\nEOF\r\n"));
        let e = export_flat_pattern_dxf(
            &dir.join("x.dxf"),
            &plate(),
            &FlatPatternDxfOptions::default(),
        )
        .unwrap_err();
        assert_eq!(e.message_id, Some(EXPORT_FAILED));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
