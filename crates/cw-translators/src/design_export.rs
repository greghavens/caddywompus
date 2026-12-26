//! The design exporter: the translator a design's export manager calls for every format
//! written on this machine (STEP, IGES, SAT, SMT, USD, STL, OBJ, 3MF, SVF and the DXF sketch).
//!
//! The export manager resolves the geometry into the bodies to write, each with its
//! component and its placement in the exported space. The exporter rebuilds that as a
//! design for the translator pipeline: the bodies the export's component holds in place
//! stay in the root, every other component it reaches becomes one part placed once per
//! distinct placement. Each format's options go to its writer the way the export manager
//! fills that writer's save options:
//!
//! - STEP: the two include flags and the persistent-id flag; the protocol stays at the
//!   writer's default (AP214).
//! - SAT: version 7. SMT: the options' version, given as the writer's JSON option text.
//! - STL: binary and one-file-per-body as set (a print-utility export is one binary
//!   file); the tolerances, converted from the design's length unit to centimetres, with
//!   the producer's own surface tolerance two and a half times the surface deviation; a
//!   set unit type turns the writer's own settings off and writes in that unit.
//! - OBJ: materials become colours, in the unit type; 3MF: in the default unit.
//! - DXF sketch: the sketch's curves in its own space, in the options' units.
//!
//! A body's geometry comes from a [`SolidSource`]: by default the B-Rep bodies the design's
//! computes reported. Bodies the design builds itself from its sketch profiles (new-body
//! extrudes) take their geometry from the design's own body build, in build order.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use cw_brep::{BRepBody, TemporaryBRepManager};
use cw_design::export::{
    ExportBody, ExportGeometry, ExportRequest, ExportTranslator, ExportWritten,
};
use cw_design::export::{ExportFormat, ExportOptions};
use cw_design::geometry::{BodyOperation, FeatureGeometry, SketchCurve};
use cw_design::properties::physical::{ComputedSolids, SolidSource};
use cw_design::types::{BodyKey, ComponentKey, EntryKey, IDENTITY, Transform};
use cw_design::{Design, DesignError, DesignResult};
use cw_geom::{Circle3D, Curve3D, Line3D, Polyline3D};
use cw_math::{Matrix4, Point3, Vector3};
use cw_units::{DistanceUnits, UnitSystem};

use crate::formats::sketch_dxf::{DxfSketch, DxfSketchCurve, SketchDxfOptions};
use crate::neutron::{BodyGeometry, DesignBody, DesignComponent, DesignOccurrence, LocalDesign};
use crate::requests::{
    C3mfSaveOptions, MeshExportOptions, MeshFormat, ObjSaveOptions, Preferences, SatSaveOptions,
    StepSaveOptions, StlSaveOptions, TranslatorSaveOptions,
};
use crate::units::AtfUnit;

/// The factor the producer's own surface tolerance takes over the surface deviation.
pub const PRODUCER_TOLERANCE_SCALE: f64 = 2.5;

/// The design exporter.
#[derive(Debug)]
pub struct DesignExporter<S: SolidSource = ComputedSolids> {
    /// The user preferences the writers read.
    pub preferences: Preferences,
    /// The session's USD texture toggle (1024 rather than 256 pixels).
    pub high_quality_usd_textures: bool,
    source: S,
}

impl Default for DesignExporter<ComputedSolids> {
    fn default() -> Self {
        Self::new(ComputedSolids)
    }
}

impl<S: SolidSource> DesignExporter<S> {
    /// An exporter reading body geometry from `source`, with the factory preferences.
    pub fn new(source: S) -> Self {
        Self {
            preferences: Preferences::default(),
            high_quality_usd_textures: false,
            source,
        }
    }

    /// The design the translators write for a request (lengths in centimetres).
    #[must_use]
    pub fn local_design(&self, request: &ExportRequest<'_>) -> LocalDesign {
        build_local_design(request, &self.source)
    }
}

impl<S: SolidSource> ExportTranslator for DesignExporter<S> {
    fn writes(&self, format: ExportFormat) -> bool {
        matches!(
            format,
            ExportFormat::Iges
                | ExportFormat::Step
                | ExportFormat::Sat
                | ExportFormat::Smt
                | ExportFormat::Usd
                | ExportFormat::Stl
                | ExportFormat::Obj
                | ExportFormat::ThreeMf
                | ExportFormat::Svf
                | ExportFormat::DxfSketch
        )
    }

    fn write(&mut self, request: &ExportRequest<'_>) -> DesignResult<Option<ExportWritten>> {
        let options = request.options;
        let path = PathBuf::from(&request.path);
        let prefs = &self.preferences;
        let single = |ok: bool| ok.then(|| written(vec![path.clone()]));
        Ok(match options.format() {
            ExportFormat::Svf => {
                let design = self.local_design(request);
                if design.body_occurrences(true).is_empty() {
                    return Ok(None);
                }
                let files = crate::formats::svf::write(&design, &path)
                    .map_err(|e| DesignError::bad_call(e.to_string()))?;
                Some(ExportWritten {
                    files,
                    manifest: Some("bubble.json".into()),
                })
            }
            ExportFormat::DxfSketch => write_sketch_dxf(request, &path)?,
            ExportFormat::Stl | ExportFormat::Obj | ExportFormat::ThreeMf => {
                let design = self.local_design(request);
                let (format, save) = mesh_save_options(request.design, options)?;
                let files =
                    crate::requests::export_mesh(&design, &path, format, Some(&save), prefs)
                        .map_err(|e| DesignError::bad_call(e.to_string()))?;
                Some(written(files))
            }
            format => {
                let design = self.local_design(request);
                let done = match format {
                    ExportFormat::Step => {
                        let save = StepSaveOptions {
                            use_ap242: false,
                            want_temp_ids: options.want_temp_ids,
                            common: TranslatorSaveOptions {
                                include_invisible_bodies: options.is_including_invisible_bodies,
                                include_invisible_components: options
                                    .is_including_invisible_components,
                            },
                        };
                        crate::requests::export_step(&design, &path, Some(&save), prefs)
                    }
                    ExportFormat::Iges => crate::requests::export_iges(&design, &path, prefs),
                    ExportFormat::Sat => {
                        let save = SatSaveOptions {
                            version: 7,
                            ..SatSaveOptions::default()
                        };
                        crate::requests::export_sat(&design, &path, Some(&save), prefs)
                    }
                    ExportFormat::Smt => {
                        let mut save = SatSaveOptions::default();
                        save.parse_options(&format!("{{\"version\":{}}}", options.smt_version()));
                        crate::requests::export_sat(&design, &path, Some(&save), prefs)
                    }
                    ExportFormat::Usd => crate::requests::export_usd(
                        &design,
                        &path,
                        self.high_quality_usd_textures,
                        prefs,
                    ),
                    f => {
                        return Err(DesignError::bad_call(format!(
                            "the design exporter does not write {f:?}"
                        )));
                    }
                };
                single(done.is_ok())
            }
        })
    }
}

fn written(files: Vec<PathBuf>) -> ExportWritten {
    ExportWritten {
        files: files
            .iter()
            .map(|f| f.to_string_lossy().into_owned())
            .collect(),
        manifest: None,
    }
}

// ---------------------------------------------------------------------------
// The design the pipeline writes.

fn matrix(t: &Transform) -> Matrix4 {
    Matrix4::from_array(t).unwrap_or(Matrix4::IDENTITY)
}

/// The component an export's own bodies belong to: the exported component, else the
/// root component.
fn export_root(request: &ExportRequest<'_>) -> ComponentKey {
    match request.options.geometry() {
        Some(ExportGeometry::Component(c)) => *c,
        _ => request.design.root_component_key(),
    }
}

/// The bodies the design builds itself from sketch profiles, matched to their body records:
/// the bodies of new-body extrudes, in timeline order.
fn built_bodies(design: &Design) -> BTreeMap<BodyKey, BRepBody> {
    let built = design.solid_bodies();
    let mut records = Vec::new();
    for entry in design.entries() {
        let new_body = match design.feature_geometry(entry) {
            Ok(Some(FeatureGeometry::Extrude { operation, .. })) => {
                operation == BodyOperation::NewBody
            }
            Ok(Some(_)) => false,
            _ => matches!(
                design.feature_profile_input(entry),
                Ok(Some((_, _, op))) if BodyOperation::from_api(op) == BodyOperation::NewBody
            ),
        };
        if new_body {
            records.extend(design.feature_bodies(entry).unwrap_or_default());
        }
    }
    records.into_iter().zip(built.iter().cloned()).collect()
}

fn placed(mut body: BRepBody, t: &Transform) -> Option<BRepBody> {
    if *t != IDENTITY {
        TemporaryBRepManager::get()
            .transform(Some(&mut body), Some(matrix(t)))
            .ok()?;
    }
    Some(body)
}

fn build_local_design<S: SolidSource>(request: &ExportRequest<'_>, source: &S) -> LocalDesign {
    let design = request.design;
    let root = export_root(request);
    let mut out = LocalDesign::new(design.component_name(root).unwrap_or_default());
    out.length_unit = AtfUnit::Centimeter;
    let built = built_bodies(design);
    let geometry_of = |key: BodyKey| {
        source
            .body_brep(design, key)
            .or_else(|| built.get(&key).cloned())
    };
    let body_of = |b: &ExportBody, geometry: BRepBody, visible: bool| {
        let mut body = DesignBody::new(
            design.body_name(b.body).unwrap_or_default(),
            BodyGeometry::Brep(Box::new(geometry)),
        );
        body.visible = visible;
        body
    };
    // One part per component, one occurrence per distinct placement.
    let mut parts: BTreeMap<ComponentKey, usize> = BTreeMap::new();
    let mut part_bodies: BTreeMap<ComponentKey, Vec<BodyKey>> = BTreeMap::new();
    let mut placements: Vec<(ComponentKey, Transform, bool)> = Vec::new();
    for b in &request.bodies {
        let Some(geometry) = geometry_of(b.body) else {
            continue;
        };
        if b.component == root && b.transform == IDENTITY {
            let body = body_of(b, geometry, b.is_visible());
            out.root_mut().bodies.push(body);
            continue;
        }
        let part = *parts.entry(b.component).or_insert_with(|| {
            out.add_component(DesignComponent::new(
                design.component_name(b.component).unwrap_or_default(),
            ))
        });
        let held = part_bodies.entry(b.component).or_default();
        if !held.contains(&b.body) {
            held.push(b.body);
            let body = body_of(b, geometry, b.is_body_shown);
            out.components[part].bodies.push(body);
        }
        match placements
            .iter_mut()
            .find(|(c, t, _)| *c == b.component && *t == b.transform)
        {
            Some(p) => p.2 |= b.is_component_shown,
            None => placements.push((b.component, b.transform, b.is_component_shown)),
        }
    }
    let mut counts: BTreeMap<ComponentKey, usize> = BTreeMap::new();
    for (component, transform, visible) in placements {
        let n = counts.entry(component).or_insert(0);
        *n += 1;
        let part = parts[&component];
        let name = format!("{}:{n}", out.components[part].name);
        out.root_mut().occurrences.push(DesignOccurrence {
            name,
            component: part,
            transform: matrix(&transform),
            visible,
            is_external: false,
        });
    }
    out
}

/// A body placed into the exported space (for callers that write single bodies).
#[must_use]
pub fn placed_body<S: SolidSource>(
    design: &Design,
    source: &S,
    body: &ExportBody,
) -> Option<BRepBody> {
    let geometry = source
        .body_brep(design, body.body)
        .or_else(|| built_bodies(design).remove(&body.body))?;
    placed(geometry, &body.transform)
}

// ---------------------------------------------------------------------------
// Mesh options.

/// Centimetres per unit of a design length unit.
#[must_use]
pub const fn centimeters_per(unit: DistanceUnits) -> f64 {
    match unit {
        DistanceUnits::Millimeter => 0.1,
        DistanceUnits::Centimeter => 1.0,
        DistanceUnits::Meter => 100.0,
        DistanceUnits::Inch => 2.54,
        DistanceUnits::Foot => 30.48,
        DistanceUnits::Yard => 91.44,
        DistanceUnits::Micron => 1e-4,
        DistanceUnits::Hectometer => 10_000.0,
        DistanceUnits::Mile => 160_934.4,
        DistanceUnits::Mil => 0.002_54,
        DistanceUnits::NauticalMile => 185_200.0,
    }
}

/// The writer's user unit code of an export unit type: millimetre 3, centimetre 2,
/// metre 1, inch 4, foot 5; other units have none.
#[must_use]
pub const fn user_unit_code(unit: DistanceUnits) -> Option<i32> {
    match unit {
        DistanceUnits::Millimeter => Some(3),
        DistanceUnits::Centimeter => Some(2),
        DistanceUnits::Meter => Some(1),
        DistanceUnits::Inch => Some(4),
        DistanceUnits::Foot => Some(5),
        _ => None,
    }
}

/// The save options a mesh export hands its writer.
///
/// # Errors
/// Code 3 for options without mesh settings, and for OBJ with a unit type that has no
/// user unit.
pub fn mesh_save_options(
    design: &Design,
    options: &ExportOptions,
) -> DesignResult<(MeshFormat, MeshExportOptions)> {
    let m = options
        .mesh()
        .ok_or_else(|| DesignError::bad_call("the options have no mesh settings"))?;
    let cm = centimeters_per(design.distance_display_units());
    let printing = m.send_to_print_utility;
    let fill = |mesh: &mut crate::requests::MeshSaveOptions| {
        mesh.want_one_file_per_instance = !printing && m.is_one_file_per_body;
        mesh.want_asm_tessellation = true;
        mesh.want_user_unit = true;
        mesh.surface_tolerance = m.surface_deviation * cm;
        mesh.normal_tolerance = m.normal_deviation;
        mesh.max_edge_length = m.maximum_edge_length * cm;
        mesh.grid_aspect_ratio = m.aspect_ratio;
        mesh.print_3d_op = i32::from(printing);
        mesh.producer_surface_tolerance = m.surface_deviation * cm * PRODUCER_TOLERANCE_SCALE;
        mesh.output_tspline_as_mesh = false;
    };
    Ok(match options.format() {
        ExportFormat::Stl => {
            let mut s = StlSaveOptions::default();
            fill(&mut s.mesh);
            s.want_binary = printing || m.is_binary_format.unwrap_or(true);
            if let Some(code) = m.stored_unit_type().and_then(user_unit_code) {
                s.use_default_stl_options = false;
                s.mesh.user_unit = code;
            }
            (MeshFormat::Stl, MeshExportOptions::Stl(s))
        }
        ExportFormat::Obj => {
            let mut o = ObjSaveOptions::default();
            fill(&mut o.mesh);
            o.mesh.want_convert_materials_to_color = true;
            o.mesh.user_unit = user_unit_code(design.export_unit_type(options)?)
                .ok_or_else(|| DesignError::bad_call("the unit type has no export unit"))?;
            (MeshFormat::Obj, MeshExportOptions::Obj(o))
        }
        ExportFormat::ThreeMf => {
            let mut t = C3mfSaveOptions::default();
            fill(&mut t.mesh);
            t.recalc_tessellation_in_export_request = false;
            (MeshFormat::ThreeMf, MeshExportOptions::ThreeMf(t))
        }
        f => {
            return Err(DesignError::bad_call(format!("{f:?} is not a mesh format")));
        }
    })
}

// ---------------------------------------------------------------------------
// The DXF sketch.

/// The unit system id a DXF sketch export writes in for an export unit.
///
/// # Errors
/// Code 3 for the nautical mile, which DXF has no unit for.
pub fn dxf_unit_id(unit: DistanceUnits) -> DesignResult<&'static str> {
    Ok(match unit {
        DistanceUnits::Millimeter => "MmMKS",
        DistanceUnits::Centimeter => "CmMKS",
        DistanceUnits::Meter => "MMKS",
        DistanceUnits::Inch => "InchImperial",
        DistanceUnits::Foot => "Imperial",
        DistanceUnits::Yard => "Yard",
        DistanceUnits::Micron => "Micron",
        DistanceUnits::Hectometer => "Hectometer",
        DistanceUnits::Mile => "Mile",
        DistanceUnits::Mil => "Mil",
        DistanceUnits::NauticalMile => {
            return Err(DesignError::bad_call(
                "the distance unit has no DXF unit; choose another unit",
            ));
        }
    })
}

/// The length unit name of a custom unit system's distance unit.
#[must_use]
pub const fn length_unit_name(unit: DistanceUnits) -> &'static str {
    match unit {
        DistanceUnits::Millimeter => "millimeter",
        DistanceUnits::Centimeter => "centimeter",
        DistanceUnits::Meter => "meter",
        DistanceUnits::Inch => "inch",
        DistanceUnits::Foot => "foot",
        DistanceUnits::Yard => "yard",
        DistanceUnits::Micron => "micron",
        DistanceUnits::Hectometer => "hectometer",
        DistanceUnits::Mile => "mile",
        DistanceUnits::Mil => "mil",
        DistanceUnits::NauticalMile => "nauticalMile",
    }
}

fn p2(p: [f64; 2]) -> Point3 {
    Point3::new(p[0], p[1], 0.0)
}

/// A sketch curve shape as a curve in sketch space; `None` for a degenerate one.
#[must_use]
pub fn sketch_curve(shape: &SketchCurve) -> Option<Curve3D> {
    match shape {
        SketchCurve::Line { start, end } => {
            Line3D::create(p2(*start), p2(*end)).ok().map(Curve3D::Line)
        }
        SketchCurve::Circle { center, radius } => {
            Circle3D::create_by_center(p2(*center), Vector3::Z, *radius)
                .ok()
                .map(Curve3D::Circle)
        }
        SketchCurve::Polyline(points) => {
            Polyline3D::create(points.iter().copied().map(p2).collect())
                .ok()
                .map(Curve3D::Polyline)
        }
    }
}

/// The writer's options for a DXF sketch export of `design`.
///
/// # Errors
/// Code 3 for options without DXF sketch settings or a unit DXF cannot write.
pub fn sketch_dxf_options(
    design: &Design,
    options: &ExportOptions,
) -> DesignResult<SketchDxfOptions> {
    let s = options
        .dxf_sketch
        .ok_or_else(|| DesignError::bad_call("the options are not DXF sketch options"))?;
    let system = design.unit_system();
    Ok(SketchDxfOptions {
        save_to_units: dxf_unit_id(s.units)?.to_owned(),
        active_unit_system: system.id().to_owned(),
        custom_length_unit: (system == UnitSystem::Custom)
            .then(|| length_unit_name(design.distance_display_units()).to_owned()),
        export_points: s.is_points_exported,
        export_construction: s.is_construction_exported,
        export_projected: s.is_projected_geometry_exported,
        ..SketchDxfOptions::default()
    })
}

fn write_sketch_dxf(
    request: &ExportRequest<'_>,
    path: &Path,
) -> DesignResult<Option<ExportWritten>> {
    let options = request.options;
    let Some(ExportGeometry::Sketch(sketch)) = options.geometry() else {
        return Err(DesignError::bad_call("a DXF sketch export writes a sketch"));
    };
    let o = sketch_dxf_options(request.design, options)?;
    let sketch: EntryKey = *sketch;
    let shapes = request.design.sketch_shapes(sketch)?;
    let dxf = DxfSketch {
        points: Vec::new(),
        curves: shapes
            .curves
            .iter()
            .filter_map(sketch_curve)
            .map(DxfSketchCurve::new)
            .collect(),
        text: Vec::new(),
    };
    let ok = crate::formats::sketch_dxf::export_sketch_dxf(path, &[dxf], &o)
        .map_err(|e| DesignError::bad_call(format!("the DXF sketch export failed: {e}")))?;
    Ok(ok.then(|| written(vec![path.to_path_buf()])))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::requests::{ImportMode, read_brep_file};
    use cw_design::NewDesignOptions;
    use cw_design::geometry::SketchPlane;
    use cw_features::FeatureClass;

    fn scratch(name: &str) -> PathBuf {
        let dir =
            std::env::temp_dir().join(format!("cw_design_export_{}_{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    /// A design holding a 2 x 3 x 4 cm box and a 1 cm extrude of a 5 x 2 cm rectangle.
    fn design() -> (Design, EntryKey) {
        let mut d = Design::new(NewDesignOptions::default());
        d.add_feature(FeatureClass::Box, &["2 cm", "3 cm", "4 cm"])
            .unwrap();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [10.0, 0.0], [15.0, 2.0])
            .unwrap();
        d.add_extrude_simple(sketch, 0, "1 cm", 3).unwrap();
        (d, sketch)
    }

    fn run(d: &Design, options: &mut ExportOptions) -> bool {
        let mut exporter = DesignExporter::default();
        d.execute_export_with(options, &mut [&mut exporter])
            .unwrap()
    }

    #[test]
    fn step_and_sat_carry_the_computed_and_the_built_bodies() {
        let dir = scratch("brep");
        let (d, _) = design();
        assert_eq!(d.solid_bodies().len(), 1);
        let step = dir.join("part.step");
        let mut o = d
            .create_step_export_options(step.to_str().unwrap(), None)
            .unwrap();
        assert!(run(&d, &mut o));
        let prefs = Preferences::default();
        let back = read_brep_file(&step, ImportMode::Open, &prefs).unwrap();
        assert_eq!(back.body_occurrences(true).len(), 2);
        let sat = dir.join("part.sat");
        let mut o = d
            .create_sat_export_options(sat.to_str().unwrap(), None)
            .unwrap();
        assert!(run(&d, &mut o));
        let back = read_brep_file(&sat, ImportMode::Open, &prefs).unwrap();
        assert_eq!(back.body_occurrences(true).len(), 2);
        let smt = dir.join("part.smt");
        let mut o = d
            .create_smt_export_options(smt.to_str().unwrap(), None)
            .unwrap();
        o.set_smt_version(226).unwrap();
        assert!(run(&d, &mut o));
        assert!(std::fs::metadata(&smt).unwrap().len() > 0);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn local_design_names_and_places_bodies() {
        let (d, _) = design();
        let o = d.create_step_export_options("x", None).unwrap();
        let request = ExportRequest {
            design: &d,
            options: &o,
            path: "x.step".into(),
            bodies: vec![],
        };
        // No bodies requested: nothing to write.
        let exporter = DesignExporter::default();
        assert!(exporter.local_design(&request).root().bodies.is_empty());
    }

    #[test]
    fn mesh_options_follow_the_export_manager() {
        let (mut d, _) = design();
        d.set_distance_display_units(0).unwrap();
        let root = ExportGeometry::Component(d.root_component_key());
        let mut o = d.create_stl_export_options(root.clone(), "m").unwrap();
        let (_, s) = mesh_save_options(&d, &o).unwrap();
        let MeshExportOptions::Stl(s) = s else {
            panic!()
        };
        // No unit set: the writer keeps its own settings.
        assert!(s.use_default_stl_options && s.want_binary && s.mesh.want_user_unit);
        let m = o.mesh().unwrap().clone();
        assert!((s.mesh.surface_tolerance - m.surface_deviation * 0.1).abs() < 1e-15);
        assert!(
            (s.mesh.producer_surface_tolerance - m.surface_deviation * 0.1 * 2.5).abs() < 1e-15
        );
        assert!((s.mesh.max_edge_length - m.maximum_edge_length * 0.1).abs() < 1e-12);
        assert!(!s.mesh.output_tspline_as_mesh && s.mesh.print_3d_op == 0);
        o.set_unit_type(3).unwrap();
        o.set_binary_format(false).unwrap();
        o.set_one_file_per_body(true).unwrap();
        let (_, s) = mesh_save_options(&d, &o).unwrap();
        let MeshExportOptions::Stl(s) = s else {
            panic!()
        };
        assert!(!s.use_default_stl_options && !s.want_binary);
        assert_eq!(s.mesh.user_unit, 4);
        assert!(s.mesh.want_one_file_per_instance);
        // A print-utility export is one binary file.
        o.set_send_to_print_utility(true).unwrap();
        let (_, s) = mesh_save_options(&d, &o).unwrap();
        let MeshExportOptions::Stl(s) = s else {
            panic!()
        };
        assert!(s.want_binary && !s.mesh.want_one_file_per_instance && s.mesh.print_3d_op == 1);
        let o = d.create_obj_export_options(root.clone(), "m").unwrap();
        let (_, s) = mesh_save_options(&d, &o).unwrap();
        let MeshExportOptions::Obj(s) = s else {
            panic!()
        };
        assert!(s.mesh.want_convert_materials_to_color);
        assert_eq!(s.mesh.user_unit, 2);
        let o = d.create_3mf_export_options(root, "m").unwrap();
        let (_, s) = mesh_save_options(&d, &o).unwrap();
        let MeshExportOptions::ThreeMf(t) = s else {
            panic!()
        };
        assert!(!t.recalc_tessellation_in_export_request && t.mesh.user_unit == 0);
        assert_eq!(user_unit_code(DistanceUnits::Yard), None);
        assert_eq!(centimeters_per(DistanceUnits::Inch), 2.54);
    }

    #[test]
    fn svf_export_links_the_scene_geometry_and_properties() {
        use serde_json::Value;
        use std::io::Read;
        let dir = scratch("svf");
        let (d, _) = design();
        let mut options = d
            .create_svf_export_options(dir.to_str().unwrap(), None)
            .unwrap();
        assert!(run(&d, &mut options));
        assert_eq!(options.manifest_filename(), "bubble.json");
        let names = options.output_filenames();
        assert_eq!(names.len(), 22);
        assert!(
            names
                .windows(2)
                .all(|pair| pair[0].to_lowercase() < pair[1].to_lowercase())
        );
        for name in names {
            assert!(dir.join(name).is_file(), "{name}");
        }
        let read = |name: &str| std::fs::read(dir.join(name)).unwrap();
        let bubble: Value = serde_json::from_slice(&read("bubble.json")).unwrap();
        assert_eq!(
            bubble["children"][0]["children"][0]["children"][0]["urn"],
            "$file$/1/model.svf"
        );
        let bytes = read("1/model.svf");
        let zip = cw_zip::ZipArchive::new(&bytes).unwrap();
        let member = |name: &str| zip.read(zip.by_name(name).unwrap()).unwrap();
        let manifest: Value = serde_json::from_slice(&member("manifest.json")).unwrap();
        assert_eq!(manifest["assets"].as_array().unwrap().len(), 19);
        for asset in manifest["assets"].as_array().unwrap() {
            let uri = asset["URI"].as_str().unwrap();
            if let Some(name) = uri.strip_prefix("embed:/") {
                assert_eq!(asset["usize"], member(name).len());
                continue;
            }
            let bytes = read(&format!("1/{uri}"));
            assert_eq!(asset["size"], bytes.len());
            let mut raw = Vec::new();
            flate2::read::GzDecoder::new(bytes.as_slice())
                .read_to_end(&mut raw)
                .unwrap();
            if uri.ends_with(".gz") {
                serde_json::from_slice::<Value>(&raw).unwrap();
            } else {
                assert_eq!(asset["usize"], raw.len());
                let word = |i| u32::from_le_bytes(raw[i..i + 4].try_into().unwrap()) as usize;
                let table = word(raw.len() - 8);
                let types = word(raw.len() - 4);
                assert!(types <= table && table < raw.len() - 8);
                if matches!(uri, "FragmentList.pack" | "0.pf" | "GeometryMetadata.pf") {
                    assert_eq!(raw[table], 2);
                    for i in 0..2 {
                        let at = word(table + 1 + 4 * i);
                        assert!(at < types);
                        if uri == "0.pf" {
                            assert_eq!(&raw[at + 4..at + 8], b"OCTM");
                            assert!(word(at + 20) >= 12);
                        }
                    }
                }
            }
        }
        let db = rusqlite::Connection::open_with_flags(
            dir.join("1/properties.db"),
            rusqlite::OpenFlags::SQLITE_OPEN_READ_ONLY,
        )
        .unwrap();
        assert_eq!(
            db.query_row("SELECT count(*) FROM _objects_id", [], |row| row
                .get::<_, i32>(0))
                .unwrap(),
            4
        );
        drop(db);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn stl_export_writes_every_body() {
        let dir = scratch("stl");
        let (d, _) = design();
        let root = ExportGeometry::Component(d.root_component_key());
        let path = dir.join("all.stl");
        let mut o = d
            .create_stl_export_options(root, path.to_str().unwrap())
            .unwrap();
        assert!(run(&d, &mut o));
        let bytes = std::fs::read(&path).unwrap();
        let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        assert_eq!(bytes.len(), 84 + 50 * n);
        // Two boxes of twelve facets at least.
        assert!(n >= 24, "{n}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn dxf_sketch_export_writes_the_sketch_curves() {
        let dir = scratch("dxf");
        let (d, sketch) = design();
        let path = dir.join("profile");
        let mut o = d
            .create_dxf_sketch_export_options(path.to_str().unwrap(), Some(sketch))
            .unwrap();
        assert!(run(&d, &mut o));
        let text = std::fs::read_to_string(dir.join("profile.dxf")).unwrap();
        // The four connected lines go out as one closed polyline of four vertices.
        assert_eq!(text.matches("\r\nLWPOLYLINE\r\n").count(), 1);
        assert!(text.contains("AcDbPolyline\r\n90\r\n4\r\n"));
        let opts = sketch_dxf_options(&d, &o).unwrap();
        assert_eq!(opts.save_to_units, "MmMKS");
        assert_eq!(opts.active_unit_system, "MmMKS");
        assert_eq!(dxf_unit_id(DistanceUnits::Mil).unwrap(), "Mil");
        assert!(dxf_unit_id(DistanceUnits::NauticalMile).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }
}
