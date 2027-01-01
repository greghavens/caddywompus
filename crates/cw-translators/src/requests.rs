//! The per-format translator requests the application runs on top of the pipeline: the
//! save options each format's export dialog and scripting interface fill in, their JSON
//! option parsing, and the open, import and export flows that turn them into producer,
//! consumer and processor options (ui-commands-file-io.md §10).

use serde_json::Value as Json;
use std::path::{Path, PathBuf};

use crate::atf::filter::ProcessorOptions;
use crate::atf::processor::{Consumer, HostProductInfo, Producer, Severity, TranslationProcessor};
use crate::atf::settings::{TessellationSettings, UnitScaleSettings};
use crate::error::{Result, TranslatorError};
use crate::neutron::{
    BodyGeometry, LocalDesign, NeutronProducer, NeutronProducerOptions, OccurrencePath,
};
use crate::options::{
    C3mfConsumerOptions, IgesConsumerOptions, ObjConsumerOptions, SatConsumerOptions,
    StepConsumerOptions, StlConsumerOptions,
};
use crate::units::AtfUnit;

/// Parses an options string as a JSON object; anything else gives `None`, which the
/// option parsers treat as "change nothing".
fn json_object(text: &str) -> Option<serde_json::Map<String, Json>> {
    match serde_json::from_str::<Json>(text) {
        Ok(Json::Object(map)) => Some(map),
        _ => None,
    }
}

/// Applies the `"exportFileStructure"` key: exactly `"single"` or `"multiple"`; any other
/// value, or none, leaves `current` as it is.
fn file_structure(map: &serde_json::Map<String, Json>, current: &mut bool) {
    match map.get("exportFileStructure").and_then(Json::as_str) {
        Some("single") => *current = false,
        Some("multiple") => *current = true,
        _ => {}
    }
}

/// The mesh save options STL, OBJ and 3MF share (the thirteen common fields).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshSaveOptions {
    /// Write colours.
    pub want_color: bool,
    /// Turn materials into colours.
    pub want_convert_materials_to_color: bool,
    /// One file per body instead of one file.
    pub want_one_file_per_instance: bool,
    /// Tessellate with the modeller's faceter.
    pub want_asm_tessellation: bool,
    /// Write in [`MeshSaveOptions::user_unit`] instead of the default unit.
    pub want_user_unit: bool,
    /// The chosen unit (a user unit code).
    pub user_unit: i32,
    /// The 3D print operation.
    pub print_3d_op: i32,
    /// Surface tolerance (cm); 0 lets the translator choose.
    pub surface_tolerance: f64,
    /// Normal tolerance (degrees).
    pub normal_tolerance: f64,
    /// Longest facet edge (cm).
    pub max_edge_length: f64,
    /// Largest facet aspect ratio.
    pub grid_aspect_ratio: f64,
    /// The producer's own surface tolerance (cm); 0 for none.
    pub producer_surface_tolerance: f64,
    /// Write T-spline bodies as meshes.
    pub output_tspline_as_mesh: bool,
}

/// The factory longest-edge value: a single-precision number widened to double.
pub const DEFAULT_MAX_EDGE_LENGTH: f64 = 11.314_645_767_211_914;

impl Default for MeshSaveOptions {
    fn default() -> Self {
        Self {
            want_color: true,
            want_convert_materials_to_color: false,
            want_one_file_per_instance: false,
            want_asm_tessellation: true,
            want_user_unit: false,
            user_unit: 0,
            print_3d_op: 0,
            surface_tolerance: 0.0,
            normal_tolerance: 15.0,
            max_edge_length: DEFAULT_MAX_EDGE_LENGTH,
            grid_aspect_ratio: 21.5,
            producer_surface_tolerance: 0.0,
            output_tspline_as_mesh: true,
        }
    }
}

/// STL save options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StlSaveOptions {
    /// Use the translator's own settings rather than the fields below.
    pub use_default_stl_options: bool,
    /// Binary rather than text.
    pub want_binary: bool,
    /// The shared mesh fields.
    pub mesh: MeshSaveOptions,
}

impl Default for StlSaveOptions {
    fn default() -> Self {
        Self {
            use_default_stl_options: true,
            want_binary: true,
            mesh: MeshSaveOptions::default(),
        }
    }
}

impl StlSaveOptions {
    /// Reads the JSON keys `"format"` (`"binary"` or `"ascii"`), `"exportColor"` (a
    /// boolean) and `"exportFileStructure"` (`"single"` or `"multiple"`). Text that is not
    /// a JSON object changes nothing; a key with another value keeps its field.
    pub fn parse_options(&mut self, text: &str) {
        let Some(map) = json_object(text) else {
            return;
        };
        match map.get("format").and_then(Json::as_str) {
            Some("binary") => self.want_binary = true,
            Some("ascii") => self.want_binary = false,
            _ => {}
        }
        if let Some(b) = map.get("exportColor").and_then(Json::as_bool) {
            self.mesh.want_color = b;
        }
        file_structure(&map, &mut self.mesh.want_one_file_per_instance);
    }
}

/// OBJ save options: the shared mesh fields, no JSON keys.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ObjSaveOptions {
    /// The shared mesh fields.
    pub mesh: MeshSaveOptions,
}

/// 3MF save options.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct C3mfSaveOptions {
    /// The shared mesh fields.
    pub mesh: MeshSaveOptions,
    /// Re-tessellate during the export request.
    pub recalc_tessellation_in_export_request: bool,
}

impl Default for C3mfSaveOptions {
    fn default() -> Self {
        Self {
            mesh: MeshSaveOptions::default(),
            recalc_tessellation_in_export_request: true,
        }
    }
}

impl C3mfSaveOptions {
    /// Resets the fields the reset covers to their factory values; the material-to-colour
    /// switch, the producer tolerance and the T-spline switch are left alone.
    pub fn reset_parameters(&mut self) {
        let keep = (
            self.mesh.want_convert_materials_to_color,
            self.mesh.producer_surface_tolerance,
            self.mesh.output_tspline_as_mesh,
        );
        *self = Self::default();
        (
            self.mesh.want_convert_materials_to_color,
            self.mesh.producer_surface_tolerance,
            self.mesh.output_tspline_as_mesh,
        ) = keep;
    }

    /// Reads `"exportColor"` and `"exportFileStructure"` as for STL; there is no
    /// `"format"` key.
    pub fn parse_options(&mut self, text: &str) {
        let Some(map) = json_object(text) else {
            return;
        };
        if let Some(b) = map.get("exportColor").and_then(Json::as_bool) {
            self.mesh.want_color = b;
        }
        file_structure(&map, &mut self.mesh.want_one_file_per_instance);
    }
}

/// SAT/SMT save options.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SatSaveOptions {
    /// The SAT version (checked by the writer, not here).
    pub version: i32,
    /// Write attributes.
    pub export_attributes: bool,
}

impl Default for SatSaveOptions {
    fn default() -> Self {
        Self {
            version: 7,
            export_attributes: false,
        }
    }
}

impl SatSaveOptions {
    /// Reads `"version"` (an integer, passed on unchecked) and `"attributes"` (a
    /// boolean).
    pub fn parse_options(&mut self, text: &str) {
        let Some(map) = json_object(text) else {
            return;
        };
        if let Some(v) = map
            .get("version")
            .and_then(Json::as_i64)
            .and_then(|v| i32::try_from(v).ok())
        {
            self.version = v;
        }
        if let Some(b) = map.get("attributes").and_then(Json::as_bool) {
            self.export_attributes = b;
        }
    }
}

/// STEP save options (no JSON keys).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StepSaveOptions {
    /// Write AP242 rather than AP214.
    pub use_ap242: bool,
    /// Write persistent topology ids.
    pub want_temp_ids: bool,
    /// The options every translator shares.
    pub common: TranslatorSaveOptions,
}

/// The save options every translator's options derive from.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct TranslatorSaveOptions {
    /// Include hidden bodies.
    pub include_invisible_bodies: bool,
    /// Include hidden components.
    pub include_invisible_components: bool,
}

// ---------------------------------------------------------------------------
// The application side: preferences and the export, import and open flows.

/// The user preferences the translators read, with their factory values.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Preferences {
    /// Imports land as an inserted component (the import flows only).
    pub insert_import: bool,
    /// Sketches go into exported files.
    pub export_sketches_enabled: bool,
    /// Coordinate systems are read from (and written to) STEP files.
    pub import_ucs_from_step_files: bool,
    /// The translation runs may use several threads.
    pub multithread: bool,
    /// Imported OBJ polygons are split into triangles.
    pub mesh_triangulate: bool,
    /// Opening a STEP file is treated as a re-importable (associative) import.
    pub perform_reimport: bool,
}

impl Default for Preferences {
    fn default() -> Self {
        Self {
            insert_import: true,
            export_sketches_enabled: false,
            import_ucs_from_step_files: false,
            multithread: true,
            mesh_triangulate: false,
            perform_reimport: false,
        }
    }
}

/// The product the translators name as the writing application.
pub const HOST_PRODUCT: &str = "Fusion";

/// Message ids of failed exports, imports and opens.
pub mod message_ids {
    /// STEP export failed.
    pub const EXPORT_STEP: &str = "CollectComponentsForExportStepError";
    /// IGES export failed.
    pub const EXPORT_IGES: &str = "CollectComponentsForExportIGESError";
    /// STL export failed.
    pub const EXPORT_STL: &str = "CollectComponentsForExportStlError";
    /// OBJ export failed.
    pub const EXPORT_OBJ: &str = "CollectComponentsForExportObjError";
    /// 3MF export failed.
    pub const EXPORT_3MF: &str = "CollectComponentsForExport3MFError";
    /// USD export failed.
    pub const EXPORT_USD: &str = "CollectComponentsForExportUsdError";
    /// The USD target's name or folder is not acceptable.
    pub const EXPORT_USD_NAME: &str = "NonAlnumStringForExportUsdError";
    /// Nothing to write in a mesh export.
    pub const EXPORT_MESH_EMPTY: &str = "ExportMeshEmpty";
    /// STEP import failed.
    pub const IMPORT_STEP: &str = "CreateComponentsByImportStepError";
    /// STEP open failed.
    pub const OPEN_STEP: &str = "CreateComponentsByOpenStepError";
    /// IGES import failed.
    pub const IMPORT_IGES: &str = "CreateComponentsByImportIGESError";
    /// IGES open failed.
    pub const OPEN_IGES: &str = "CreateComponentsByOpenIGESError";
    /// SAT import failed.
    pub const IMPORT_SAT: &str = "CreateComponentsByImportSatError";
    /// SAT open failed.
    pub const OPEN_SAT: &str = "CreateComponentsByOpenSatError";
}

/// Runs one translation; on failure the error carries the id of the first event whose
/// text starts with one of `passed_on`, else `fail`.
fn run(
    producer: &mut dyn Producer,
    consumer: &mut dyn Consumer,
    options: ProcessorOptions,
    multithread: bool,
    fail: &'static str,
    passed_on: &[&'static str],
) -> Result<()> {
    run_reported(producer, consumer, options, multithread, fail, passed_on).map(|_| ())
}

/// Runs an export so that its files appear whole or not at all. A folder that takes no
/// temporary folder leaves the export to report the target itself.
fn placed<T>(path: &Path, export: impl Fn(&Path) -> Result<T>) -> Result<T> {
    use cw_design::export::place::{Allowed, PlaceError, place};
    match place(path, Allowed::Any, &export) {
        Ok((made, _)) => Ok(made),
        Err(PlaceError::Write(e)) => Err(e),
        Err(PlaceError::Folder(..)) => export(path),
        Err(PlaceError::InTheWay(files)) => Err(TranslatorError::failed(format!(
            "{} files are in the way",
            files.len()
        ))),
        Err(PlaceError::Move(file, e)) => Err(TranslatorError::io(&file, &e, true)),
    }
}

/// [`run`], giving the text of every error the run went on after: what the result lacks.
fn run_reported(
    producer: &mut dyn Producer,
    consumer: &mut dyn Consumer,
    options: ProcessorOptions,
    multithread: bool,
    fail: &'static str,
    passed_on: &[&'static str],
) -> Result<Vec<String>> {
    let mut p = TranslationProcessor::new(
        HostProductInfo::new(HOST_PRODUCT),
        producer,
        consumer,
        options,
    );
    p.disable_multi_thread(!multithread);
    if p.process() {
        return Ok(p
            .events()
            .iter()
            .filter(|e| e.severity == Severity::Error)
            .map(|e| e.message.clone())
            .collect());
    }
    let events = p.events();
    for id in passed_on {
        if let Some(e) = events
            .iter()
            .find(|e| e.message.starts_with(&format!("{id}:")))
        {
            let detail = e.message[id.len() + 1..].trim().to_owned();
            return Err(TranslatorError::failed(detail).with_message_id(id));
        }
    }
    let detail = events
        .iter()
        .map(|e| e.message.as_str())
        .find(|m| !m.is_empty())
        .unwrap_or("the translation failed")
        .to_owned();
    Err(TranslatorError::failed(detail).with_message_id(fail))
}

/// The processor options of an export: hidden objects stay out (the design producer
/// does not offer them).
fn export_processor_options() -> ProcessorOptions {
    let mut o = ProcessorOptions::default();
    o.set_want_invisible(false);
    o
}

/// The mesh settings of the translator's own B-Rep-as-mesh output.
fn producer_tessellation() -> TessellationSettings {
    TessellationSettings::mesh_export_defaults()
}

/// Export just the unfolded sheet solid, excluding the separate bend-line body.
///
/// # Errors
/// Returns the STEP translator error when the solid cannot be written.
pub fn export_flat_pattern_step(
    pattern: &cw_sheetmetal::flatpattern::FlatPattern,
    path: &Path,
    save: &StepSaveOptions,
    prefs: &Preferences,
) -> Result<()> {
    let mut design = LocalDesign::new(pattern.name());
    design
        .root_mut()
        .bodies
        .push(crate::neutron::DesignBody::new(
            pattern.name(),
            BodyGeometry::Brep(Box::new(pattern.flat_body().clone())),
        ));
    export_step(&design, path, Some(save), prefs)
}

/// Exports a design to STEP. With no save options the file is AP242 and hidden objects
/// stay out; with them, the protocol and the hidden bodies and components follow the
/// options.
///
/// # Errors
/// The translation failed (`CollectComponentsForExportStepError`).
pub fn export_step(
    design: &LocalDesign,
    path: &Path,
    save: Option<&StepSaveOptions>,
    prefs: &Preferences,
) -> Result<()> {
    placed(path, |path| write_step(design, path, save, prefs))
}

fn write_step(
    design: &LocalDesign,
    path: &Path,
    save: Option<&StepSaveOptions>,
    prefs: &Preferences,
) -> Result<()> {
    let ap242 = save.is_none_or(|s| s.use_ap242);
    let mut po = NeutronProducerOptions {
        output_temp_ids: save.is_some_and(|s| s.want_temp_ids),
        file_extension: "step".into(),
        want_pmi: ap242,
        export_sketches_enabled: prefs.export_sketches_enabled,
        ..NeutronProducerOptions::default()
    };
    po.export_attributes = false;
    let mut co = StepConsumerOptions {
        want_layer: false,
        ..StepConsumerOptions::default()
    };
    if ap242 {
        co.application_protocol = 3;
        co.want_semantic_pmi = true;
        co.pmi_graphic_presentation = 1;
    } else {
        co.application_protocol = 2;
        co.want_semantic_pmi = false;
    }
    if po.output_temp_ids {
        co.want_persistent_topology_ids = true;
    }
    let mut o = export_processor_options();
    o.set_want_coord_sys(prefs.import_ucs_from_step_files);
    o.set_want_pmi(ap242);
    if let Some(s) = save {
        o.set_want_invisible_solid(s.common.include_invisible_bodies);
        o.set_want_invisible_surface(s.common.include_invisible_bodies);
        o.set_want_invisible_instance(s.common.include_invisible_components);
    }
    let mut producer = NeutronProducer::new(design, po, producer_tessellation());
    let mut consumer = crate::formats::step::translator::StepConsumer::new(path, co);
    run(
        &mut producer,
        &mut consumer,
        o,
        prefs.multithread,
        message_ids::EXPORT_STEP,
        &[],
    )
}

/// Exports a design to IGES with the writer's default options.
///
/// # Errors
/// The translation failed (`CollectComponentsForExportIGESError`).
pub fn export_iges(design: &LocalDesign, path: &Path, prefs: &Preferences) -> Result<()> {
    placed(path, |path| write_iges(design, path, prefs))
}

fn write_iges(design: &LocalDesign, path: &Path, prefs: &Preferences) -> Result<()> {
    let po = NeutronProducerOptions {
        export_sketches_enabled: prefs.export_sketches_enabled,
        ..NeutronProducerOptions::default()
    };
    let mut producer = NeutronProducer::new(design, po, producer_tessellation());
    let mut consumer =
        crate::formats::iges::translator::IgesConsumer::new(path, IgesConsumerOptions::default());
    run(
        &mut producer,
        &mut consumer,
        export_processor_options(),
        prefs.multithread,
        message_ids::EXPORT_IGES,
        &[],
    )
}

/// Exports a design to SAT (`.sat`, version 7 only) or SMT (`.smt`, any listed version),
/// both as text.
///
/// # Errors
/// A `.sat` target with another version (the invalid-version id, posted before any
/// translation), or a failed translation (the SAT or SMT export id).
pub fn export_sat(
    design: &LocalDesign,
    path: &Path,
    save: Option<&SatSaveOptions>,
    prefs: &Preferences,
) -> Result<()> {
    placed(path, |path| write_sat(design, path, save, prefs))
}

fn write_sat(
    design: &LocalDesign,
    path: &Path,
    save: Option<&SatSaveOptions>,
    prefs: &Preferences,
) -> Result<()> {
    let save = save.copied().unwrap_or_default();
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default();
    if ext == "sat" && save.version != 7 {
        crate::formats::sat::check_export(path, save.version)?;
    }
    let po = NeutronProducerOptions {
        export_sketches_enabled: prefs.export_sketches_enabled,
        export_attributes: save.export_attributes,
        ..NeutronProducerOptions::default()
    };
    let co = SatConsumerOptions {
        sat_version: save.version,
        ..SatConsumerOptions::default()
    };
    let fail = crate::formats::sat::export_error_message(path);
    let mut producer = NeutronProducer::new(design, po, producer_tessellation());
    let mut consumer = crate::formats::sat::SatConsumer::new(path, co);
    run(
        &mut producer,
        &mut consumer,
        export_processor_options(),
        prefs.multithread,
        fail,
        &[crate::formats::sat::INVALID_SAT_VERSION_MESSAGE],
    )
}

/// Exports a design to USD (the suffix picks USDZ, USDA, USDC or plain USD). The target's
/// file name must hold none of `< > : " / \\ | ? *` and its folder must exist; bodies
/// go out as meshes with their topology, materials and views, without the design camera.
/// `high_quality_textures` is the session's texture toggle (1024 rather than 256 pixels).
///
/// # Errors
/// An unacceptable target name or folder (`NonAlnumStringForExportUsdError`), an unknown
/// suffix, or a failed translation (`CollectComponentsForExportUsdError`).
pub fn export_usd(
    design: &LocalDesign,
    path: &Path,
    high_quality_textures: bool,
    prefs: &Preferences,
) -> Result<()> {
    placed(path, |path| {
        write_usd(design, path, high_quality_textures, prefs)
    })
}

fn write_usd(
    design: &LocalDesign,
    path: &Path,
    high_quality_textures: bool,
    prefs: &Preferences,
) -> Result<()> {
    if !crate::formats::usd::is_valid_path_name(path) {
        return Err(
            TranslatorError::invalid("the file name or its folder cannot be written to")
                .with_message_id(message_ids::EXPORT_USD_NAME),
        );
    }
    let po = NeutronProducerOptions {
        mark_all_mesh_body_for_export: true,
        include_topology_data: true,
        output_brep_body_as_mesh: true,
        output_materialx_extension_data: true,
        export_method_for_materials_of_meshes: 1,
        output_view_data: true,
        export_neutron_camera: false,
        export_sketches_enabled: prefs.export_sketches_enabled,
        ..NeutronProducerOptions::default()
    };
    let co = crate::options::UsdConsumerOptions {
        face_style_with_higher_priority: true,
        high_quality_texture_baking: high_quality_textures,
        ..crate::options::UsdConsumerOptions::default()
    };
    let mut consumer = crate::formats::usd::UsdConsumer::new(path, co)?;
    let mut producer = NeutronProducer::new(design, po, producer_tessellation());
    run(
        &mut producer,
        &mut consumer,
        export_processor_options(),
        prefs.multithread,
        message_ids::EXPORT_USD,
        &[],
    )
}

/// The length unit of a user unit code: 1 m, 2 cm, 3 mm, 4 in, 5 ft; others none.
#[must_use]
pub fn user_unit(code: i32) -> Option<AtfUnit> {
    match code {
        1 => Some(AtfUnit::Meter),
        2 => Some(AtfUnit::Centimeter),
        3 => Some(AtfUnit::Millimeter),
        4 => Some(AtfUnit::Inch),
        5 => Some(AtfUnit::Foot),
        _ => None,
    }
}

/// The unit a mesh export writes in: centimetres unless the user unit is on; then
/// millimetres for 3D printing, else the design's unit (metric ones by size: mm, cm,
/// anything else m; inch; foot; others none), a set user unit overriding either.
/// `None` means no conversion.
#[must_use]
pub fn mesh_export_unit(options: &MeshSaveOptions, design_unit: AtfUnit) -> Option<AtfUnit> {
    if !options.want_user_unit {
        return Some(AtfUnit::Centimeter);
    }
    let base = if options.print_3d_op != 0 {
        Some(AtfUnit::Millimeter)
    } else {
        match design_unit {
            AtfUnit::Millimeter => Some(AtfUnit::Millimeter),
            AtfUnit::Centimeter => Some(AtfUnit::Centimeter),
            AtfUnit::Inch => Some(AtfUnit::Inch),
            AtfUnit::Foot => Some(AtfUnit::Foot),
            u if u.is_length() && u.code() <= AtfUnit::Yoctometer.code() => Some(AtfUnit::Meter),
            _ => None,
        }
    };
    user_unit(options.user_unit).or(base)
}

/// The smallest and largest bounding-box diagonal (cm) of the design's bodies, or
/// `None` when there are none.
#[must_use]
pub fn body_size_range(design: &LocalDesign) -> Option<(f64, f64)> {
    let mut range: Option<(f64, f64)> = None;
    for c in &design.components {
        for b in &c.bodies {
            let bb = match &b.geometry {
                BodyGeometry::Brep(body) => Some(body.bounding_box()),
                BodyGeometry::Mesh(m) | BodyGeometry::TSpline(m) => m.bounding_box(),
            };
            let Some(bb) = bb else {
                continue;
            };
            let d = bb.min.distance_to(bb.max);
            range = Some(range.map_or((d, d), |(lo, hi)| (lo.min(d), hi.max(d))));
        }
    }
    range
}

/// The medium deviation preset of the automatic mesh settings.
pub const MEDIUM_DEVIATION: f64 = 60.0;

/// The automatic mesh settings: switches the user unit, 3D printing and the modeller's
/// faceter on, and when the design has a size, sets the surface tolerance and the
/// longest edge from its body sizes. Returns the producer tolerance (2.5 times the new
/// surface tolerance) when one was set.
pub fn apply_default_mesh_options(
    options: &mut MeshSaveOptions,
    sizes: Option<(f64, f64)>,
) -> Option<f64> {
    options.want_user_unit = true;
    options.print_3d_op = 1;
    options.want_asm_tessellation = true;
    let (lo, hi) = sizes?;
    if hi <= 0.0 {
        return None;
    }
    let f = MEDIUM_DEVIATION / 100.0;
    options.surface_tolerance = 0.01_f64.powf(1.0 - f) * (lo + (hi - lo) * f).max(1.0) * 0.001;
    options.max_edge_length = hi.max(1.0);
    Some(2.5 * options.surface_tolerance)
}

/// The consumer mesh settings of a mesh export: the four values, absolute, when the
/// modeller's faceter is on.
fn consumer_tessellation(options: &MeshSaveOptions) -> Option<TessellationSettings> {
    if !options.want_asm_tessellation {
        return None;
    }
    Some(TessellationSettings {
        surface_tolerance: options.surface_tolerance,
        surface_tolerance_relative: false,
        normal_tolerance: options.normal_tolerance,
        max_edge_length: options.max_edge_length,
        max_edge_length_relative: false,
        grid_aspect_ratio: options.grid_aspect_ratio,
        ..TessellationSettings::mesh_export_defaults()
    })
}

/// The mesh formats.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MeshFormat {
    /// Binary or text STL.
    Stl,
    /// Wavefront OBJ.
    Obj,
    /// 3D Manufacturing Format.
    ThreeMf,
}

impl MeshFormat {
    const fn extension(self) -> &'static str {
        match self {
            Self::Stl => "stl",
            Self::Obj => "obj",
            Self::ThreeMf => "3mf",
        }
    }

    const fn fail_id(self) -> &'static str {
        match self {
            Self::Stl => message_ids::EXPORT_STL,
            Self::Obj => message_ids::EXPORT_OBJ,
            Self::ThreeMf => message_ids::EXPORT_3MF,
        }
    }
}

/// The save options of a mesh export.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MeshExportOptions {
    /// STL.
    Stl(StlSaveOptions),
    /// OBJ.
    Obj(ObjSaveOptions),
    /// 3MF.
    ThreeMf(C3mfSaveOptions),
}

impl MeshExportOptions {
    const fn format(&self) -> MeshFormat {
        match self {
            Self::Stl(_) => MeshFormat::Stl,
            Self::Obj(_) => MeshFormat::Obj,
            Self::ThreeMf(_) => MeshFormat::ThreeMf,
        }
    }

    const fn mesh(&self) -> &MeshSaveOptions {
        match self {
            Self::Stl(s) => &s.mesh,
            Self::Obj(o) => &o.mesh,
            Self::ThreeMf(t) => &t.mesh,
        }
    }

    const fn mesh_mut(&mut self) -> &mut MeshSaveOptions {
        match self {
            Self::Stl(s) => &mut s.mesh,
            Self::Obj(o) => &mut o.mesh,
            Self::ThreeMf(t) => &mut t.mesh,
        }
    }

    /// Whether the automatic mesh settings apply.
    const fn automatic(&self) -> bool {
        match self {
            Self::Stl(s) => s.use_default_stl_options,
            Self::ThreeMf(t) => t.recalc_tessellation_in_export_request,
            Self::Obj(_) => false,
        }
    }
}

/// One body file of a per-body export: the occurrence path, the body and its file.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BodyFile {
    /// Where the body is.
    pub path: OccurrencePath,
    /// The file it goes to.
    pub file: PathBuf,
}

/// The files of a per-body export, in export order: for every occurrence (depth first,
/// then the root component itself with an empty occurrence name), its component's
/// B-Rep bodies in list order and then its other bodies. Hidden bodies and everything in
/// a hidden occurrence stay out. Each file is named
/// `<path without extension>_<root>_<occurrence>_<body>.<ext>`, the occurrence part
/// left out when empty; a name taken by an earlier body gets a number, so that no body
/// replaces another.
#[must_use]
pub fn per_body_files(design: &LocalDesign, path: &Path, ext: &str) -> Vec<BodyFile> {
    let mut paths: Vec<Vec<usize>> = Vec::new();
    fn walk(
        design: &LocalDesign,
        component: usize,
        prefix: &mut Vec<usize>,
        stack: &mut Vec<usize>,
        out: &mut Vec<Vec<usize>>,
    ) {
        for (k, o) in design.components[component].occurrences.iter().enumerate() {
            if !o.visible || o.component >= design.components.len() || stack.contains(&o.component)
            {
                continue;
            }
            prefix.push(k);
            out.push(prefix.clone());
            stack.push(o.component);
            walk(design, o.component, prefix, stack, out);
            stack.pop();
            prefix.pop();
        }
    }
    if design.components.is_empty() {
        return Vec::new();
    }
    walk(design, 0, &mut Vec::new(), &mut vec![0], &mut paths);
    paths.push(Vec::new());
    let root = design.root().name.as_str();
    let mut out = Vec::new();
    let mut taken = std::collections::HashSet::new();
    for occ in paths {
        let Some((component, _)) = design.resolve_path(&occ) else {
            continue;
        };
        let occurrence_name = occ.last().map_or(String::new(), |_| {
            let mut c = 0;
            let mut name = String::new();
            for &k in &occ {
                let o = &design.components[c].occurrences[k];
                name.clone_from(&o.name);
                c = o.component;
            }
            name
        });
        let bodies = &design.components[component].bodies;
        let breps = bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| matches!(b.geometry, BodyGeometry::Brep(_)));
        let others = bodies
            .iter()
            .enumerate()
            .filter(|(_, b)| !matches!(b.geometry, BodyGeometry::Brep(_)));
        for (i, b) in breps.chain(others).filter(|(_, b)| b.visible) {
            let named = |body: &str| {
                crate::formats::mesh::per_body_file(path, root, &occurrence_name, body, ext)
            };
            let mut file = named(&b.name);
            let mut n = 1;
            while !taken.insert(file.to_string_lossy().to_lowercase()) {
                n += 1;
                file = named(&format!("{}_{n}", b.name));
            }
            out.push(BodyFile {
                path: OccurrencePath {
                    occurrences: occ.clone(),
                    body: Some(i),
                },
                file,
            });
        }
    }
    out
}

/// Every file [`export_mesh`] may write for these arguments: the file of each body, or the
/// one mesh file and, beside an OBJ file, the material file its colours go to (the files
/// of single bodies carry no colours).
#[must_use]
pub fn mesh_files(design: &LocalDesign, path: &Path, save: &MeshExportOptions) -> Vec<PathBuf> {
    let format = save.format();
    if save.mesh().want_one_file_per_instance {
        return per_body_files(design, path, format.extension())
            .into_iter()
            .map(|f| f.file)
            .collect();
    }
    let mut files = vec![path.to_path_buf()];
    if format == MeshFormat::Obj {
        files.push(crate::formats::obj::mtl_path(path));
    }
    files
}

/// Exports a design as a mesh file, or one file per body when the options ask for it.
/// Returns the files written.
///
/// # Errors
/// Nothing to write (`ExportMeshEmpty`) or a failed translation (the format's export
/// id).
pub fn export_mesh(
    design: &LocalDesign,
    path: &Path,
    format: MeshFormat,
    save: Option<&MeshExportOptions>,
    prefs: &Preferences,
) -> Result<Vec<PathBuf>> {
    // The files are named in the temporary folder; they stand beside `path`.
    let written = placed(path, |path| write_mesh(design, path, format, save, prefs))?;
    Ok(written
        .into_iter()
        .map(|f| f.file_name().map_or(f.clone(), |n| path.with_file_name(n)))
        .collect())
}

fn write_mesh(
    design: &LocalDesign,
    path: &Path,
    format: MeshFormat,
    save: Option<&MeshExportOptions>,
    prefs: &Preferences,
) -> Result<Vec<PathBuf>> {
    if let Some(s) = save
        && s.format() != format
    {
        return Err(TranslatorError::invalid(
            "the save options are for another format",
        ));
    }
    let mut save = save.copied();
    let mut po = NeutronProducerOptions {
        export_sketches_enabled: false,
        export_attributes: false,
        preserve_position_over_structure: true,
        ..NeutronProducerOptions::default()
    };
    if let Some(s) = &mut save {
        po.surface_tolerance = s.mesh().producer_surface_tolerance;
        po.output_tspline_as_mesh = s.mesh().output_tspline_as_mesh;
        if s.automatic() {
            if let Some(t) = apply_default_mesh_options(s.mesh_mut(), body_size_range(design)) {
                po.surface_tolerance = t;
            }
            po.output_tspline_as_mesh = false;
        }
        match s {
            MeshExportOptions::Obj(o) if o.mesh.want_convert_materials_to_color => {
                po.export_method_for_materials_of_meshes = 2;
            }
            MeshExportOptions::ThreeMf(t) if t.mesh.want_color => {
                po.export_method_for_materials_of_meshes = 2;
            }
            _ => {}
        }
    }
    let per_body = save.is_some_and(|s| s.mesh().want_one_file_per_instance);
    let jobs: Vec<(PathBuf, OccurrencePath)> = if per_body {
        per_body_files(design, path, format.extension())
            .into_iter()
            .map(|f| (f.file, f.path))
            .collect()
    } else {
        vec![(path.to_path_buf(), OccurrencePath::default())]
    };
    if jobs.is_empty() {
        return Err(TranslatorError::failed("nothing to export")
            .with_message_id(message_ids::EXPORT_MESH_EMPTY));
    }
    let defaults = MeshSaveOptions::default();
    let mesh = save.as_ref().map_or(&defaults, MeshExportOptions::mesh);
    let tessellation = consumer_tessellation(mesh);
    let unit = if save.is_some() {
        mesh_export_unit(mesh, design.length_unit)
    } else {
        Some(AtfUnit::Centimeter)
    };
    let mut written = Vec::new();
    // A per-body export marks the body it writes for the length of its run.
    let mut work = per_body.then(|| design.clone());
    for (file, body_path) in jobs {
        let mut po = po.clone();
        po.export_only_flagged_bodies = per_body;
        if let Some(w) = work.as_mut() {
            for b in w.components.iter_mut().flat_map(|c| c.bodies.iter_mut()) {
                b.flagged_for_export = false;
            }
            if let (Some((component, _)), Some(body)) =
                (w.resolve_path(&body_path.occurrences), body_path.body)
                && let Some(b) = w.components[component].bodies.get_mut(body)
            {
                b.flagged_for_export = true;
            }
        }
        po.path_for_per_body_export = body_path;
        let source = work.as_ref().unwrap_or(design);
        let mut producer = NeutronProducer::new(source, po, producer_tessellation());
        let passed = [message_ids::EXPORT_MESH_EMPTY];
        let o = export_processor_options();
        match format {
            MeshFormat::Stl => {
                let co = StlConsumerOptions {
                    want_binary: match save {
                        Some(MeshExportOptions::Stl(s)) => s.want_binary,
                        _ => true,
                    },
                    want_color: save.is_none() || mesh.want_color,
                    file_save_mode: 0,
                    want_asm_tessellation: mesh.want_asm_tessellation,
                    tessellation,
                    ..StlConsumerOptions::default()
                };
                let mut c = crate::formats::stl::StlConsumer::new(
                    &file,
                    co,
                    unit.unwrap_or(AtfUnit::Centimeter),
                );
                run(
                    &mut producer,
                    &mut c,
                    o,
                    prefs.multithread,
                    format.fail_id(),
                    &passed,
                )?;
                written.extend_from_slice(c.written());
            }
            MeshFormat::Obj => {
                let co = ObjConsumerOptions {
                    file_save_mode: 0,
                    want_asm_tessellation: mesh.want_asm_tessellation,
                    tessellation,
                    ..ObjConsumerOptions::default()
                };
                let mut c = crate::formats::obj::ObjConsumer::new(
                    &file,
                    co,
                    unit.unwrap_or(AtfUnit::Centimeter),
                );
                run(
                    &mut producer,
                    &mut c,
                    o,
                    prefs.multithread,
                    format.fail_id(),
                    &passed,
                )?;
                written.extend_from_slice(c.written());
            }
            MeshFormat::ThreeMf => {
                let mut scale = UnitScaleSettings {
                    want_unit_scale: true,
                    unit_scale_type: 1,
                    ..UnitScaleSettings::default()
                };
                if let Some(u) = unit {
                    scale.set_constant_target_unit(u.code());
                }
                let co = C3mfConsumerOptions {
                    want_color: save.is_none() || mesh.want_color,
                    want_asm_tessellation: mesh.want_asm_tessellation,
                    tessellation,
                    flatten: Some(crate::atf::settings::FlattenSettings {
                        flatten_assembly: true,
                        ..Default::default()
                    }),
                    unit_scale: unit.map(|_| scale),
                    ..C3mfConsumerOptions::default()
                };
                // A single package carries the design thumbnail, written to a scratch
                // folder for the run; a failed render leaves the package without one.
                let scratch = (!per_body).then(|| {
                    std::env::temp_dir().join(format!(
                        "cw_3mf_thumbnail_{}_{}",
                        std::process::id(),
                        std::time::SystemTime::now()
                            .duration_since(std::time::UNIX_EPOCH)
                            .map_or(0, |d| d.as_nanos())
                    ))
                });
                let mut co = co;
                if let Some(dir) = &scratch {
                    let png = dir.join("tmp.png");
                    let ok = std::fs::create_dir_all(dir).is_ok()
                        && design_thumbnail_png(design, TMF_THUMBNAIL_SIZE)
                            .is_ok_and(|bytes| std::fs::write(&png, bytes).is_ok());
                    if ok {
                        co.path_to_thumbnail = png.to_string_lossy().replace('\\', "/");
                    }
                }
                let mut c = crate::formats::tmf::C3mfConsumer::new(&file, co);
                let result = run(
                    &mut producer,
                    &mut c,
                    o,
                    prefs.multithread,
                    format.fail_id(),
                    &passed,
                );
                if let Some(dir) = &scratch {
                    let _ = std::fs::remove_dir_all(dir);
                }
                result?;
                written.extend_from_slice(c.written());
            }
        }
    }
    Ok(written)
}

/// Whether a file is opened as a new design or imported into the active one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ImportMode {
    /// Insert into the active design.
    Import,
    /// Open as a new design.
    Open,
}

/// The B-Rep exchange formats a design can be read from.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BrepFormat {
    /// STEP (`.stp`, `.step`, `.ste`).
    Step,
    /// IGES (`.igs`, `.iges`, `.ige`).
    Iges,
    /// SAT or SMT as text (`.sat`, `.smt`) or binary (`.sab`, `.smb`).
    Sat,
}

impl BrepFormat {
    /// The format of a file name extension, compared without regard to case.
    #[must_use]
    pub fn from_path(path: &Path) -> Option<Self> {
        let ext = path.extension()?.to_string_lossy().to_lowercase();
        match ext.as_str() {
            "stp" | "step" | "ste" => Some(Self::Step),
            "igs" | "iges" | "ige" => Some(Self::Iges),
            "sat" | "smt" | "sab" | "smb" => Some(Self::Sat),
            _ => None,
        }
    }

    const fn fail_id(self, mode: ImportMode) -> &'static str {
        match (self, mode) {
            (Self::Step, ImportMode::Import) => message_ids::IMPORT_STEP,
            (Self::Step, ImportMode::Open) => message_ids::OPEN_STEP,
            (Self::Iges, ImportMode::Import) => message_ids::IMPORT_IGES,
            (Self::Iges, ImportMode::Open) => message_ids::OPEN_IGES,
            (Self::Sat, ImportMode::Import) => message_ids::IMPORT_SAT,
            (Self::Sat, ImportMode::Open) => message_ids::OPEN_SAT,
        }
    }
}

/// The design-side options of a B-Rep import or open.
#[must_use]
pub fn brep_consumer_options(
    format: BrepFormat,
    mode: ImportMode,
    prefs: &Preferences,
) -> crate::neutron::NeutronConsumerOptions {
    let mut o = crate::neutron::NeutronConsumerOptions::default();
    match mode {
        ImportMode::Import => o.insert_import = prefs.insert_import,
        ImportMode::Open => {
            o.insert_import = false;
            o.want_wireframe_sketch = true;
            if format == BrepFormat::Step {
                o.want_pmi = true;
                o.is_anycad_import = prefs.perform_reimport;
            }
        }
    }
    o
}

/// Reads a STEP, IGES or SAT/SMT file into a design: a new design when opening, the
/// component to insert when importing.
///
/// # Errors
/// An unknown extension, or a failed translation (the format's import or open id).
pub fn read_brep_file(path: &Path, mode: ImportMode, prefs: &Preferences) -> Result<LocalDesign> {
    read_brep_file_reported(path, mode, prefs).map(|(design, _)| design)
}

/// [`read_brep_file`] with a line for each part of the file that could not be read and
/// that the design therefore lacks.
///
/// # Errors
/// As [`read_brep_file`].
pub fn read_brep_file_reported(
    path: &Path,
    mode: ImportMode,
    prefs: &Preferences,
) -> Result<(LocalDesign, Vec<String>)> {
    let format = BrepFormat::from_path(path).ok_or_else(|| {
        TranslatorError::file(
            crate::error::FileErrorCode::UnsupportedSuffix,
            path.display().to_string(),
        )
    })?;
    let mut consumer =
        crate::neutron::NeutronConsumer::new(brep_consumer_options(format, mode, prefs));
    let mut o = ProcessorOptions::default();
    if format == BrepFormat::Step {
        o.set_want_coord_sys(prefs.import_ucs_from_step_files);
        if mode == ImportMode::Open {
            o.set_want_pmi(true);
        }
    }
    let fail = format.fail_id(mode);
    let missing = match format {
        BrepFormat::Step => {
            let mut p = crate::formats::step::translator::StepProducer::new(
                path,
                crate::options::StepProducerOptions::default(),
            );
            run_reported(&mut p, &mut consumer, o, prefs.multithread, fail, &[])?
        }
        BrepFormat::Iges => {
            let mut p = crate::formats::iges::translator::IgesProducer::new(
                path,
                crate::options::IgesProducerOptions::default(),
            );
            run_reported(&mut p, &mut consumer, o, prefs.multithread, fail, &[])?
        }
        BrepFormat::Sat => {
            let mut p = crate::formats::sat::SatProducer::new(
                path,
                crate::options::SatProducerOptions::default(),
            );
            run_reported(&mut p, &mut consumer, o, prefs.multithread, fail, &[])?
        }
    };
    consumer
        .take_design()
        .map(|design| (design, missing))
        .ok_or_else(|| TranslatorError::failed("the file gave no design").with_message_id(fail))
}

/// STL import options.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StlImportOptions {
    /// The unit the file's numbers are in (a user unit code; 0 takes them as
    /// centimetres).
    pub user_unit: i32,
}

/// Reads an STL, OBJ or 3MF file into a design of mesh bodies: a new design when
/// opening, the component to insert when importing. STL numbers are read in the import
/// unit when importing (centimetres when none is set, and always when opening); OBJ
/// numbers are centimetres; 3MF files carry their own unit. A translation that fails
/// is not reported: the design holds whatever was read.
///
/// # Errors
/// The file cannot be read, or its extension is not a mesh format.
pub fn read_mesh_file(
    path: &Path,
    mode: ImportMode,
    stl: StlImportOptions,
    prefs: &Preferences,
) -> Result<LocalDesign> {
    let ext = path
        .extension()
        .map(|e| e.to_string_lossy().to_lowercase())
        .unwrap_or_default();
    if !matches!(ext.as_str(), "stl" | "obj" | "3mf") {
        return Err(TranslatorError::file(
            crate::error::FileErrorCode::UnsupportedSuffix,
            path.display().to_string(),
        ));
    }
    let bytes = std::fs::read(path).map_err(|e| TranslatorError::io(path, &e, false))?;
    let name = path
        .file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default();
    let mut co = crate::neutron::NeutronConsumerOptions::default();
    match mode {
        ImportMode::Import => {
            co.insert_import = prefs.insert_import;
            co.is_local_import = true;
            co.process_tagging = false;
        }
        ImportMode::Open => co.insert_import = false,
    }
    let mut consumer = crate::neutron::NeutronConsumer::new(co);
    let options = ProcessorOptions::default();
    let mut producer: Box<dyn Producer> = match ext.as_str() {
        "stl" => {
            let unit = match mode {
                ImportMode::Import => user_unit(stl.user_unit),
                ImportMode::Open => None,
            };
            Box::new(crate::formats::stl::StlProducer::new(
                bytes,
                name.clone(),
                crate::options::StlProducerOptions {
                    want_color: true,
                    ..crate::options::StlProducerOptions::default()
                },
                unit.unwrap_or(AtfUnit::Centimeter),
            ))
        }
        "obj" => Box::new(crate::formats::obj::ObjProducer::new(
            bytes,
            name.clone(),
            crate::options::ObjProducerOptions {
                respect_hierarchy: 1,
                unit_type: 0,
                polygon_mode: if prefs.mesh_triangulate { 0 } else { 2 },
            },
            AtfUnit::Centimeter,
        )),
        _ => Box::new(crate::formats::tmf::C3mfProducer::new(
            bytes,
            name.clone(),
            crate::options::C3mfProducerOptions {
                want_color: true,
                ..crate::options::C3mfProducerOptions::default()
            },
        )),
    };
    // The outcome is not checked: whatever was read stays.
    let _ = run(producer.as_mut(), &mut consumer, options, false, "", &[]);
    Ok(consumer
        .take_design()
        .unwrap_or_else(|| LocalDesign::new(name)))
}

/// Renders the design's thumbnail as PNG bytes: its visible bodies, shaded, seen from
/// its home view (or the standard view when it has none), `size` pixels square.
///
/// # Errors
/// A body cannot be faceted.
pub fn design_thumbnail_png(design: &LocalDesign, size: u32) -> Result<Vec<u8>> {
    use crate::atf::model::Universe;
    use crate::atf::processor::{ConsumeContext, ConsumptionReturn, EventManager};
    struct Collect(crate::formats::mesh::MeshCollector);
    impl Consumer for Collect {
        fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
            Ok(())
        }
        fn consume(
            &mut self,
            u: &Universe,
            ctx: &ConsumeContext,
            events: &mut EventManager,
        ) -> ConsumptionReturn {
            self.0.consume(u, ctx, events);
            ConsumptionReturn::Release
        }
        fn end_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
            Ok(())
        }
    }
    let mut producer = NeutronProducer::new(
        design,
        NeutronProducerOptions::default(),
        producer_tessellation(),
    );
    let mut c = Collect(crate::formats::mesh::MeshCollector::new(
        TessellationSettings::mesh_export_defaults(),
    ));
    run(
        &mut producer,
        &mut c,
        export_processor_options(),
        true,
        "",
        &[],
    )?;
    let meshes: Vec<_> =
        c.0.items
            .iter()
            .map(crate::formats::thumbnail::ThumbnailMesh::from_item)
            .collect();
    Ok(crate::formats::thumbnail::render_png(
        &meshes,
        design.camera.as_ref(),
        size,
    ))
}

/// The size of the design thumbnail a single 3MF file carries.
pub const TMF_THUMBNAIL_SIZE: u32 = 1024;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn mesh_option_defaults() {
        let s = StlSaveOptions::default();
        assert!(s.use_default_stl_options && s.want_binary);
        let m = s.mesh;
        assert!(m.want_color && !m.want_one_file_per_instance && m.want_asm_tessellation);
        assert!(!m.want_user_unit && m.user_unit == 0 && m.print_3d_op == 0);
        assert_eq!(
            (m.surface_tolerance, m.normal_tolerance, m.grid_aspect_ratio),
            (0.0, 15.0, 21.5)
        );
        assert_eq!(m.max_edge_length.to_bits(), 0x4026_a119_4000_0000);
        assert_eq!(f64::from(m.max_edge_length as f32), m.max_edge_length);
        assert!(m.output_tspline_as_mesh && !m.want_convert_materials_to_color);
        assert_eq!(ObjSaveOptions::default().mesh, m);
        assert!(C3mfSaveOptions::default().recalc_tessellation_in_export_request);
    }

    #[test]
    fn stl_json_keys() {
        let mut s = StlSaveOptions::default();
        s.parse_options(
            r#"{"format":"ascii","exportColor":false,"exportFileStructure":"multiple"}"#,
        );
        assert!(!s.want_binary && !s.mesh.want_color && s.mesh.want_one_file_per_instance);
        // Exact, case-sensitive matches only; other values keep the field.
        s.parse_options(r#"{"format":"Binary","exportFileStructure":"Single","exportColor":1}"#);
        assert!(!s.want_binary && !s.mesh.want_color && s.mesh.want_one_file_per_instance);
        s.parse_options(r#"{"format":"binary","exportFileStructure":"single"}"#);
        assert!(s.want_binary && !s.mesh.want_one_file_per_instance);
        // Not JSON, or not an object: nothing changes.
        let before = s;
        s.parse_options("format=ascii");
        s.parse_options(r#"["ascii"]"#);
        s.parse_options("");
        assert_eq!(s, before);
    }

    #[test]
    fn tmf_json_keys_and_reset() {
        let mut t = C3mfSaveOptions::default();
        t.parse_options(
            r#"{"format":"ascii","exportColor":false,"exportFileStructure":"multiple"}"#,
        );
        assert!(!t.mesh.want_color && t.mesh.want_one_file_per_instance);
        t.mesh.want_convert_materials_to_color = true;
        t.mesh.producer_surface_tolerance = 0.5;
        t.mesh.output_tspline_as_mesh = false;
        t.mesh.normal_tolerance = 3.0;
        t.recalc_tessellation_in_export_request = false;
        t.reset_parameters();
        assert!(t.mesh.want_color && !t.mesh.want_one_file_per_instance);
        assert!(t.recalc_tessellation_in_export_request && t.mesh.normal_tolerance == 15.0);
        assert!(t.mesh.want_convert_materials_to_color);
        assert_eq!(t.mesh.producer_surface_tolerance, 0.5);
        assert!(!t.mesh.output_tspline_as_mesh);
    }

    #[test]
    fn sat_json_keys() {
        let mut s = SatSaveOptions::default();
        assert_eq!((s.version, s.export_attributes), (7, false));
        s.parse_options(r#"{"version":5,"attributes":true}"#);
        assert_eq!((s.version, s.export_attributes), (5, true));
        s.parse_options(r#"{"version":"7","attributes":"no"}"#);
        assert_eq!((s.version, s.export_attributes), (5, true));
        s.parse_options(r#"{"version":99999999999}"#);
        assert_eq!(s.version, 5);
    }

    use crate::atf::model::Rgba;
    use crate::neutron::{DesignBody, DesignComponent, DesignOccurrence};
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Matrix4, Point3, Vector3};

    fn block(sx: f64, sy: f64, sz: f64) -> BodyGeometry {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(sx / 2.0, sy / 2.0, sz / 2.0),
            Vector3::X,
            Vector3::Y,
            sx,
            sy,
            sz,
        )
        .unwrap();
        BodyGeometry::Brep(Box::new(
            TemporaryBRepManager::get().create_box(&obb).unwrap(),
        ))
    }

    /// A design with a body in the root and a part placed once, holding two bodies.
    fn design() -> LocalDesign {
        let mut d = LocalDesign::new("Assy");
        d.root_mut()
            .bodies
            .push(DesignBody::new("Base", block(4.0, 2.0, 1.0)));
        let mut part = DesignComponent::new("Part");
        part.bodies
            .push(DesignBody::new("Pin", block(1.0, 1.0, 3.0)));
        part.bodies
            .push(DesignBody::new("Cap", block(1.0, 1.0, 0.5)));
        let c = d.add_component(part);
        d.root_mut().occurrences.push(DesignOccurrence {
            name: "Part:1".into(),
            component: c,
            transform: Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0)),
            visible: true,
            is_external: false,
        });
        d
    }

    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("cw_requests_{}_{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn mesh_units_and_automatic_settings() {
        let mut m = MeshSaveOptions::default();
        assert_eq!(
            mesh_export_unit(&m, AtfUnit::Inch),
            Some(AtfUnit::Centimeter)
        );
        m.want_user_unit = true;
        assert_eq!(mesh_export_unit(&m, AtfUnit::Inch), Some(AtfUnit::Inch));
        assert_eq!(
            mesh_export_unit(&m, AtfUnit::Kilometer),
            Some(AtfUnit::Meter)
        );
        assert_eq!(
            mesh_export_unit(&m, AtfUnit::Micrometer),
            Some(AtfUnit::Meter)
        );
        assert_eq!(mesh_export_unit(&m, AtfUnit::Yard), None);
        m.print_3d_op = 1;
        assert_eq!(
            mesh_export_unit(&m, AtfUnit::Inch),
            Some(AtfUnit::Millimeter)
        );
        m.user_unit = 5;
        assert_eq!(mesh_export_unit(&m, AtfUnit::Inch), Some(AtfUnit::Foot));
        m.user_unit = 9;
        assert_eq!(
            mesh_export_unit(&m, AtfUnit::Inch),
            Some(AtfUnit::Millimeter)
        );
        assert_eq!(
            (1..=5).map(user_unit).collect::<Vec<_>>(),
            [
                Some(AtfUnit::Meter),
                Some(AtfUnit::Centimeter),
                Some(AtfUnit::Millimeter),
                Some(AtfUnit::Inch),
                Some(AtfUnit::Foot)
            ]
        );
        let mut m = MeshSaveOptions {
            want_asm_tessellation: false,
            ..MeshSaveOptions::default()
        };
        assert_eq!(apply_default_mesh_options(&mut m, None), None);
        assert!(m.want_user_unit && m.print_3d_op == 1 && m.want_asm_tessellation);
        assert_eq!(m.max_edge_length, DEFAULT_MAX_EDGE_LENGTH);
        let t = apply_default_mesh_options(&mut m, Some((2.0, 12.0))).unwrap();
        let expect = 0.01_f64.powf(0.4) * 8.0 * 0.001;
        assert!((m.surface_tolerance - expect).abs() < 1e-15);
        assert!((t - 2.5 * expect).abs() < 1e-15);
        assert_eq!(m.max_edge_length, 12.0);
        // Small designs clamp both sizes to one centimetre.
        apply_default_mesh_options(&mut m, Some((0.1, 0.2))).unwrap();
        assert!((m.surface_tolerance - 0.01_f64.powf(0.4) * 0.001).abs() < 1e-15);
        assert_eq!(m.max_edge_length, 1.0);
        assert_eq!((m.normal_tolerance, m.grid_aspect_ratio), (15.0, 21.5));
        let d = design();
        let (lo, hi) = body_size_range(&d).unwrap();
        assert!((lo - 0.5_f64.mul_add(0.5, 2.0).sqrt()).abs() < 1e-9);
        assert!((hi - 21.0_f64.sqrt()).abs() < 1e-9);
    }

    #[test]
    fn per_body_file_names_in_export_order() {
        let d = design();
        let files = per_body_files(&d, Path::new("out/model.stl"), "stl");
        let names: Vec<String> = files
            .iter()
            .map(|f| f.file.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(
            names,
            [
                "model_Assy_Part_1_Pin.stl",
                "model_Assy_Part_1_Cap.stl",
                "model_Assy_Base.stl"
            ]
        );
        assert_eq!(files[0].path.occurrences, [0]);
        assert_eq!(files[1].path.body, Some(1));
        assert!(files[2].path.occurrences.is_empty());
    }

    fn stl_box(bytes: &[u8]) -> (usize, [f32; 3]) {
        let n = u32::from_le_bytes(bytes[80..84].try_into().unwrap()) as usize;
        let mut max = [f32::MIN; 3];
        for f in 0..n {
            let base = 84 + 50 * f + 12;
            for v in 0..3 {
                for (k, m) in max.iter_mut().enumerate() {
                    let o = base + 12 * v + 4 * k;
                    *m = m.max(f32::from_le_bytes(bytes[o..o + 4].try_into().unwrap()));
                }
            }
        }
        (n, max)
    }

    #[test]
    fn stl_export_units_and_files() {
        let dir = scratch("stl");
        let d = design();
        let prefs = Preferences::default();
        // No save options: binary, centimetres, the whole design in one file.
        let p = dir.join("a.stl");
        let files = export_mesh(&d, &p, MeshFormat::Stl, None, &prefs).unwrap();
        assert_eq!(files, std::slice::from_ref(&p));
        let (n, max) = stl_box(&std::fs::read(&p).unwrap());
        assert_eq!(n, 36);
        assert_eq!(max, [11.0, 2.0, 3.0]);
        // The automatic settings write millimetres.
        let save = MeshExportOptions::Stl(StlSaveOptions::default());
        export_mesh(&d, &p, MeshFormat::Stl, Some(&save), &prefs).unwrap();
        let (_, max) = stl_box(&std::fs::read(&p).unwrap());
        assert_eq!(max, [110.0, 20.0, 30.0]);
        // Text output and a chosen unit without the automatic settings.
        let mut s = StlSaveOptions {
            use_default_stl_options: false,
            ..StlSaveOptions::default()
        };
        s.parse_options(r#"{"format":"ascii"}"#);
        s.mesh.want_user_unit = true;
        s.mesh.user_unit = 1;
        export_mesh(
            &d,
            &p,
            MeshFormat::Stl,
            Some(&MeshExportOptions::Stl(s)),
            &prefs,
        )
        .unwrap();
        let text = std::fs::read_to_string(&p).unwrap();
        assert!(text.starts_with("solid"));
        assert!(text.contains("1.100000e-01"));
        // One file per body.
        let mut s = StlSaveOptions::default();
        s.parse_options(r#"{"exportFileStructure":"multiple"}"#);
        let files = export_mesh(
            &d,
            &p,
            MeshFormat::Stl,
            Some(&MeshExportOptions::Stl(s)),
            &prefs,
        )
        .unwrap();
        assert_eq!(files.len(), 3);
        assert!(files.iter().all(|f| f.exists()));
        let (n, max) = stl_box(&std::fs::read(&files[0]).unwrap());
        assert_eq!((n, max), (12, [110.0, 10.0, 30.0]));
        // Mismatched options and an empty design.
        let wrong = MeshExportOptions::Obj(ObjSaveOptions::default());
        assert!(export_mesh(&d, &p, MeshFormat::Stl, Some(&wrong), &prefs).is_err());
        let e = export_mesh(
            &LocalDesign::new("Empty"),
            &p,
            MeshFormat::Stl,
            None,
            &prefs,
        )
        .unwrap_err();
        assert_eq!(e.message_id, Some(message_ids::EXPORT_MESH_EMPTY));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn obj_and_3mf_exports() {
        let dir = scratch("objtmf");
        let d = design();
        let prefs = Preferences::default();
        let p = dir.join("a.obj");
        export_mesh(&d, &p, MeshFormat::Obj, None, &prefs).unwrap();
        let text = std::fs::read_to_string(&p).unwrap();
        assert_eq!(text.lines().filter(|l| l.starts_with("f ")).count(), 36);
        let p = dir.join("a.3mf");
        let save = MeshExportOptions::ThreeMf(C3mfSaveOptions::default());
        let files = export_mesh(&d, &p, MeshFormat::ThreeMf, Some(&save), &prefs).unwrap();
        assert_eq!(files, std::slice::from_ref(&p));
        let bytes = std::fs::read(&p).unwrap();
        let zip = cw_zip::ZipArchive::new(&bytes).unwrap();
        let model = zip.by_name("3D/3dmodel.model").unwrap();
        let model = String::from_utf8(zip.read(model).unwrap().into_owned()).unwrap();
        assert!(model.contains("unit=\"millimeter\""));
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn flat_step_contains_only_the_unfolded_solid() {
        use cw_features::{
            Component,
            extrude::{ProfileGeometry, ProfileShape},
        };
        use cw_sheetmetal::{
            body::FaceKind,
            flanges::{FlangeFeatureInput, FlangeFeatures},
            flatpattern::ComponentFlatPattern,
            fold::FoldSketchLine,
            jog::Jog,
            rules::SheetMetalRule,
            timeline::Timeline,
        };
        let mut component = Component::new();
        let rect = component.add_profile(ProfileGeometry {
            normal: Vector3::Z,
            origin: Point3::ORIGIN,
            shape: ProfileShape::Polygon {
                points: vec![
                    Point3::ORIGIN,
                    Point3::new(10., 0., 0.),
                    Point3::new(10., 6., 0.),
                    Point3::new(0., 6., 0.),
                ],
                closed: true,
            },
        });
        let timeline = Timeline::new();
        let mut flanges = FlangeFeatures::with_timeline(&timeline);
        let input = flanges
            .create_base_flange_input(&component, vec![rect])
            .unwrap();
        flanges.add(FlangeFeatureInput::Base(input)).unwrap();
        let stationary = || {
            let sheet = &timeline.bodies()[0];
            sheet
                .faces()
                .into_iter()
                .find(|&face| sheet.face_kind(face) == Some(FaceKind::Opposite))
                .unwrap()
        };
        Jog::new(
            stationary(),
            FoldSketchLine::new(Point3::new(0., 3., 0.25), Point3::new(10., 3., 0.25)),
            SheetMetalRule::fail_safe(),
        )
        .add_to(&timeline)
        .unwrap();
        let mut patterns = ComponentFlatPattern::with_timeline(&timeline);
        let pattern = patterns.create_flat_pattern(Some(stationary())).unwrap();
        assert!(!pattern.bend_line_edges().is_empty());
        let path = scratch("flat_step").join("plate.stp");
        let prefs = Preferences::default();
        export_flat_pattern_step(pattern, &path, &StepSaveOptions::default(), &prefs).unwrap();
        let back = read_brep_file(&path, ImportMode::Open, &prefs).unwrap();
        let occurrences = back.body_occurrences(true);
        assert_eq!(occurrences.len(), 1);
        let only = &occurrences[0];
        let BodyGeometry::Brep(body) = &back.components[only.component].bodies[only.body].geometry
        else {
            panic!("missing flat solid")
        };
        assert!((body.volume(1e-6).unwrap() - 15.).abs() < 1e-6);
    }

    #[test]
    fn step_protocol_and_round_trip() {
        let dir = scratch("step");
        let d = design();
        let prefs = Preferences::default();
        let p = dir.join("a.step");
        export_step(&d, &p, None, &prefs).unwrap();
        assert!(
            std::fs::read_to_string(&p)
                .unwrap()
                .contains("AP242_MANAGED_MODEL_BASED")
        );
        let save = StepSaveOptions::default();
        export_step(&d, &p, Some(&save), &prefs).unwrap();
        let text = std::fs::read_to_string(&p).unwrap();
        assert!(text.contains("AUTOMOTIVE_DESIGN"));
        for mode in [ImportMode::Open, ImportMode::Import] {
            let back = read_brep_file(&p, mode, &prefs).unwrap();
            let bodies: usize = back.body_occurrences(true).len();
            assert_eq!(bodies, 3, "{mode:?}");
        }
        // A broken file fails with the open or import id.
        let bad = dir.join("bad.STP");
        std::fs::write(&bad, b"not a step file").unwrap();
        let e = read_brep_file(&bad, ImportMode::Open, &prefs).unwrap_err();
        assert_eq!(e.message_id, Some(message_ids::OPEN_STEP));
        let e = read_brep_file(&bad, ImportMode::Import, &prefs).unwrap_err();
        assert_eq!(e.message_id, Some(message_ids::IMPORT_STEP));
        assert!(read_brep_file(&dir.join("x.dwg"), ImportMode::Open, &prefs).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_part_that_cannot_be_read_is_reported_beside_the_rest() {
        let dir = scratch("partial");
        let prefs = Preferences::default();
        let p = dir.join("a.step");
        export_step(&design(), &p, Some(&StepSaveOptions::default()), &prefs).unwrap();
        let (whole, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
        assert_eq!(whole.body_occurrences(true).len(), 3);
        assert!(missing.is_empty(), "{missing:?}");
        // The last solid's shell names a face the file does not hold.
        let text = std::fs::read_to_string(&p).unwrap();
        let at = text.rfind("CLOSED_SHELL('',(#").unwrap() + "CLOSED_SHELL('',(#".len();
        let end = at + text[at..].find(',').unwrap();
        let broken = format!("{}999999{}", &text[..at], &text[end..]);
        std::fs::write(&p, broken).unwrap();
        let (rest, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
        assert_eq!(rest.body_occurrences(true).len(), 2);
        assert_eq!(missing.len(), 1, "{missing:?}");
        // A solid the representation names and the file does not hold.
        let id = |line: &str| line.split('=').next().unwrap().to_owned();
        let solid = text
            .lines()
            .find(|l| l.contains("=MANIFOLD_SOLID_BREP("))
            .unwrap();
        std::fs::write(&p, text.replacen(&format!("{solid}\n"), "", 1)).unwrap();
        let (rest, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
        assert_eq!(rest.body_occurrences(true).len(), 2);
        assert_eq!(missing.len(), 1, "{missing:?}");
        assert!(missing[0].contains(&id(solid)), "{missing:?}");
        // Every record that ties the assembly together, taken out in turn.
        for kind in [
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE",
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
            "ITEM_DEFINED_TRANSFORMATION",
            "PRODUCT_DEFINITION_SHAPE",
            "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION",
            "SHAPE_DEFINITION_REPRESENTATION",
        ] {
            let mut found = 0;
            for line in text.lines().filter(|l| l.contains(kind)) {
                found += 1;
                std::fs::write(&p, text.replacen(&format!("{line}\n"), "", 1)).unwrap();
                match read_brep_file_reported(&p, ImportMode::Open, &prefs) {
                    // The top assembly has no geometry of its own to lose.
                    Ok((d, missing)) => assert!(
                        !missing.is_empty()
                            || (kind == "SHAPE_DEFINITION_REPRESENTATION"
                                && d.body_occurrences(true).len() == 3),
                        "{line}"
                    ),
                    Err(e) => assert!(!e.detail.is_empty(), "{line}"),
                }
            }
            assert!(found > 0, "{kind}");
        }
        // Products that state their documents are products all the same.
        let documented: Vec<String> = text
            .lines()
            .map(|l| {
                if l.contains("=PRODUCT_DEFINITION('") {
                    l.replace(
                        "=PRODUCT_DEFINITION(",
                        "=PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS(",
                    )
                    .replace(");", ",());")
                } else {
                    l.to_owned()
                }
            })
            .collect();
        std::fs::write(&p, documented.join("\n")).unwrap();
        let (same, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
        assert!(missing.is_empty(), "{missing:?}");
        assert_eq!(same.components.len(), whole.components.len());
        assert_eq!(same.body_occurrences(true).len(), 3);
        // Geometry of every kind the assembly holds, cut off from its component.
        let mut scan = design();
        let mesh = |b: &BodyGeometry| match b {
            BodyGeometry::Brep(b) => {
                let s = TessellationSettings::mesh_export_defaults();
                BodyGeometry::Mesh(crate::tess::tessellate_body(b, &s).unwrap())
            }
            other => other.clone(),
        };
        let scanned = mesh(&scan.components[1].bodies[0].geometry);
        scan.components[1].bodies[0].geometry = scanned;
        scan.components[1]
            .sketches
            .push(crate::neutron::DesignSketch {
                name: "Line".into(),
                transform: Matrix4::IDENTITY,
                curves: vec![cw_geom::Curve3D::Line(
                    cw_geom::Line3D::create(Point3::ORIGIN, Point3::new(1.0, 2.0, 3.0)).unwrap(),
                )],
                points: Vec::new(),
                visible: true,
            });
        let drawn = Preferences {
            export_sketches_enabled: true,
            ..Preferences::default()
        };
        for save in [None, Some(&StepSaveOptions::default())] {
            export_step(&scan, &p, save, &drawn).unwrap();
            let text = std::fs::read_to_string(&p).unwrap();
            let (_, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
            assert!(missing.is_empty(), "{missing:?}");
            let mut cut = 0;
            for line in text.lines().filter(|l| {
                l.contains("REPRESENTATION_RELATIONSHIP('") || l.contains("=TESSELLATED_SHAPE_REP")
            }) {
                cut += 1;
                std::fs::write(&p, text.replacen(&format!("{line}\n"), "", 1)).unwrap();
                let (_, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
                assert!(!missing.is_empty(), "{line}");
            }
            assert!(cut >= 4, "{text}");
        }
        // The same for a surface of an IGES file.
        let p = dir.join("a.igs");
        export_iges(&design(), &p, &prefs).unwrap();
        let (_, missing) = read_brep_file_reported(&p, ImportMode::Open, &prefs).unwrap();
        assert!(missing.is_empty(), "{missing:?}");
        // Lists nested without end are refused, not followed.
        let deep = text.replacen(
            "CLOSED_SHELL('',(",
            &format!("CLOSED_SHELL('',{}", "(".repeat(200_000)),
            1,
        );
        std::fs::write(dir.join("deep.step"), deep).unwrap();
        assert!(read_brep_file(&dir.join("deep.step"), ImportMode::Open, &prefs).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_curve_that_passes_its_start_again_goes_out_as_a_wire() {
        use crate::neutron::DesignSketch;
        use cw_geom::{Curve3D, NurbsCurve3};
        let dir = scratch("figure_eight");
        // A figure of eight whose start, middle and end are the crossing.
        let points: Vec<Point3> = [
            (0.0, 0.0),
            (1.0, 2.0),
            (3.0, 2.0),
            (3.0, -2.0),
            (1.0, -2.0),
            (-1.0, 2.0),
            (-3.0, 2.0),
            (-3.0, -2.0),
            (-1.0, -2.0),
            (0.0, 0.0),
        ]
        .iter()
        .map(|&(x, y)| Point3::new(x, y, 0.0))
        .collect();
        let knots: Vec<f64> = [0.0; 4]
            .into_iter()
            .chain((1..=6).map(f64::from))
            .chain([7.0; 4])
            .collect();
        let eight = NurbsCurve3::create_non_rational(&points, 3, &knots, false).unwrap();
        let mut d = design();
        d.root_mut().sketches.push(DesignSketch {
            name: "Eight".into(),
            transform: Matrix4::IDENTITY,
            curves: vec![Curve3D::Nurbs(eight)],
            points: Vec::new(),
            visible: true,
        });
        let prefs = Preferences {
            export_sketches_enabled: true,
            ..Preferences::default()
        };
        let p = dir.join("a.sat");
        export_sat(&d, &p, None, &prefs).unwrap();
        let text = std::fs::read_to_string(&p).unwrap();
        assert_eq!(text.matches("\nwire ").count(), 1);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn sat_coordinates_are_in_the_unit_of_the_header() {
        let dir = scratch("sat_units");
        let prefs = Preferences::default();
        let mut d = LocalDesign::new("box");
        d.root_mut()
            .bodies
            .push(DesignBody::new("Box", block(25.0, 25.0, 25.0)));
        let size = |p: &Path, text: &str| {
            std::fs::write(p, text).unwrap();
            let back = read_brep_file(p, ImportMode::Open, &prefs).unwrap();
            let BodyGeometry::Brep(b) = &back.root().bodies[0].geometry else {
                panic!("a B-Rep body");
            };
            b.bounding_box().max.x - b.bounding_box().min.x
        };
        for (version, name) in [(7, "a.sat"), (232, "a.smt")] {
            let file = dir.join(name);
            let save = SatSaveOptions {
                version,
                ..SatSaveOptions::default()
            };
            export_sat(&d, &file, Some(&save), &prefs).unwrap();
            let text = std::fs::read_to_string(&file).unwrap();
            let line = text.lines().nth(2).unwrap().to_owned();
            assert!(line.starts_with("10 "), "{line}");
            let with = |unit: &str| text.replacen(&line, &line.replacen("10", unit, 1), 1);
            for (unit, want) in [
                ("10", 25.0),
                ("1", 2.5),
                ("25.4", 63.5),
                ("-1", 25.0),
                ("0", 25.0),
                ("NaN", 25.0),
                ("inf", 25.0),
                ("ten", 25.0),
            ] {
                // Each version through its own entry point.
                let got = size(&file, &with(unit));
                assert!((got - want).abs() < 1e-6, "{name} {unit}: {got}");
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// Damaged files: bytes changed, cut out and doubled, numbers and references put in
    /// place of others. Each is read or refused; no reader panics or runs away.
    #[test]
    fn damaged_files_are_read_or_refused() {
        let dir = scratch("damaged");
        let prefs = Preferences::default();
        // The name holds a character of two bytes.
        let mut d = LocalDesign::new("B\u{e4}ll");
        d.root_mut()
            .bodies
            .push(DesignBody::new("B\u{e4}ll", block(1.0, 2.0, 3.0)));
        let mut seed = 0x9E37_79B9_7F4A_7C15_u64;
        let mut next = |n: usize| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            usize::try_from(seed % n.max(1) as u64).unwrap()
        };
        let odd: [&[u8]; 14] = [
            b"@99999999999999999999 ",
            b"@18446744073709551615 \xc3",
            b"@3 a\xc3\xa4",
            b"-1",
            b"NaN",
            b"9223372036854775807",
            b"0",
            b"#",
            b"'",
            b"\\P\\",
            b"\\X2\\D800",
            b".",
            b"\"",
            b"((((",
        ];
        for name in ["a.step", "a.igs", "a.sat", "a.smt"] {
            let p = dir.join(name);
            match name {
                "a.step" => export_step(&d, &p, Some(&StepSaveOptions::default()), &prefs),
                "a.igs" => export_iges(&d, &p, &prefs),
                _ => {
                    let version = if name == "a.sat" { 7 } else { 232 };
                    let save = SatSaveOptions {
                        version,
                        ..SatSaveOptions::default()
                    };
                    export_sat(&d, &p, Some(&save), &prefs)
                }
            }
            .unwrap();
            let whole = std::fs::read(&p).unwrap();
            // An IGES file takes seconds where the others take milliseconds.
            for _ in 0..if name == "a.igs" { 60 } else { 500 } {
                let mut bytes = whole.clone();
                for _ in 0..=next(3) {
                    let at = next(bytes.len());
                    match next(5) {
                        0 => bytes[at] = u8::try_from(next(256)).unwrap(),
                        1 => bytes.truncate(at.max(1)),
                        2 => {
                            let with = odd[next(odd.len())];
                            let end = (at + with.len()).min(bytes.len());
                            bytes.splice(at..end, with.iter().copied());
                        }
                        3 => {
                            let end = (at + 1 + next(40)).min(bytes.len());
                            bytes.drain(at..end);
                            bytes.push(b'\n');
                        }
                        // One digit for another: counts and references that name others.
                        _ => {
                            if let Some(k) = bytes[at..].iter().position(u8::is_ascii_digit) {
                                bytes[at + k] = b'0' + u8::try_from(next(10)).unwrap();
                            }
                        }
                    }
                }
                std::fs::write(&p, &bytes).unwrap();
                let read = std::panic::catch_unwind(|| {
                    let _ = read_brep_file(&p, ImportMode::Open, &Preferences::default());
                });
                if read.is_err() {
                    let kept = std::env::temp_dir().join(format!("damaged-{name}"));
                    std::fs::write(&kept, &bytes).unwrap();
                    panic!("{name} panics; the file is {}", kept.display());
                }
            }
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn sat_bodies_keep_their_colour() {
        let dir = scratch("sat_colour");
        let prefs = Preferences::default();
        let mut d = LocalDesign::new("box");
        d.root_mut()
            .bodies
            .push(DesignBody::new("Box", block(1.0, 1.0, 1.0)));
        for (version, attribute, want) in [
            (
                7,
                "rgb_color-st-attrib $-1 -1 $-1 $-1 $-1 $0 0.2 0.4 1 #",
                Rgba::rgb(51, 102, 255),
            ),
            (
                232,
                "rgb_color-st-attrib $-1 -1 $-1 $-1 $-1 $0 1 0 0 0.5019607843 #",
                Rgba {
                    r: 255,
                    g: 0,
                    b: 0,
                    a: 128,
                },
            ),
            (
                7,
                "colour-tsl-attrib $-1 -1 $-1 $-1 $-1 $0 6 #",
                Rgba::rgb(255, 0, 255),
            ),
        ] {
            let p = dir.join(if version == 7 { "a.sat" } else { "a.smt" });
            let save = SatSaveOptions {
                version,
                ..SatSaveOptions::default()
            };
            export_sat(&d, &p, Some(&save), &prefs).unwrap();
            let text = std::fs::read_to_string(&p).unwrap();
            // The new record goes last and the body points to it.
            let mut lines: Vec<String> = text.lines().map(str::to_owned).collect();
            let first = 3;
            let end = lines.iter().position(|l| l.starts_with("End-of")).unwrap();
            let records = lines[first..end]
                .iter()
                .filter(|l| l.ends_with('#'))
                .count();
            let body = lines
                .iter()
                .position(|l| l.starts_with("body $-1"))
                .unwrap();
            lines[body] = lines[body].replacen("$-1", &format!("${records}"), 1);
            lines.insert(end, attribute.to_owned());
            std::fs::write(&p, lines.join("\n")).unwrap();
            let back = read_brep_file(&p, ImportMode::Open, &prefs).unwrap();
            assert_eq!(back.root().bodies[0].appearance, Some(want), "{attribute}");
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn one_file_per_body_leaves_hidden_bodies_out_and_loses_none() {
        let dir = scratch("per_body");
        let prefs = Preferences::default();
        let mut d = design();
        let hidden = DesignOccurrence {
            name: "Part:2".into(),
            visible: false,
            ..d.root().occurrences[0].clone()
        };
        d.root_mut().occurrences.push(hidden);
        // Two bodies of one name, and a hidden one.
        d.root_mut()
            .bodies
            .push(DesignBody::new("base", block(1.0, 1.0, 1.0)));
        let mut off = DesignBody::new("Off", block(1.0, 1.0, 1.0));
        off.visible = false;
        d.root_mut().bodies.push(off);
        for b in &mut d.root_mut().bodies {
            b.appearance = Some(Rgba::rgb(1, 2, 3));
        }
        let mut save = ObjSaveOptions::default();
        save.mesh.want_one_file_per_instance = true;
        save.mesh.want_convert_materials_to_color = true;
        let mut whole = save;
        whole.mesh.want_one_file_per_instance = false;
        let p = dir.join("a.obj");
        // The plan names every file the export writes.
        let bodies = MeshExportOptions::Obj(save);
        let written = export_mesh(&d, &p, MeshFormat::Obj, Some(&bodies), &prefs).unwrap();
        assert_eq!(written, mesh_files(&d, &p, &bodies));
        let names: std::collections::HashSet<_> = written.iter().collect();
        assert_eq!(names.len(), 4, "{written:?}");
        assert!(
            !written
                .iter()
                .any(|f| f.to_string_lossy().contains("Part:2"))
        );
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 4);
        // One file for the whole design brings its material file.
        let whole = MeshExportOptions::Obj(whole);
        let written = export_mesh(&d, &p, MeshFormat::Obj, Some(&whole), &prefs).unwrap();
        assert_eq!(written, [p.clone(), dir.join("a.mtl")]);
        assert_eq!(written, mesh_files(&d, &p, &whole));
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 6);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn sat_versions_and_iges() {
        let dir = scratch("sat");
        let d = design();
        let prefs = Preferences::default();
        let sat = dir.join("a.sat");
        export_sat(&d, &sat, None, &prefs).unwrap();
        let e = export_sat(
            &d,
            &sat,
            Some(&SatSaveOptions {
                version: 218,
                export_attributes: false,
            }),
            &prefs,
        )
        .unwrap_err();
        assert_eq!(
            e.message_id,
            Some(crate::formats::sat::INVALID_SAT_VERSION_MESSAGE)
        );
        let back = read_brep_file(&sat, ImportMode::Open, &prefs).unwrap();
        assert_eq!(back.body_occurrences(true).len(), 3);
        let igs = dir.join("a.igs");
        export_iges(&d, &igs, &prefs).unwrap();
        let back = read_brep_file(&igs, ImportMode::Import, &prefs).unwrap();
        assert!(!back.body_occurrences(true).is_empty());
        let o = brep_consumer_options(BrepFormat::Step, ImportMode::Open, &prefs);
        assert!(o.want_pmi && o.want_wireframe_sketch && !o.insert_import && !o.is_anycad_import);
        let o = brep_consumer_options(BrepFormat::Sat, ImportMode::Import, &prefs);
        assert!(o.insert_import && !o.want_wireframe_sketch && !o.want_pmi);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn usd_export_checks_the_target_and_writes_a_package() {
        let dir = scratch("usd");
        let d = design();
        let prefs = Preferences::default();
        let usdz = dir.join("assy model.usdz");
        export_usd(&d, &usdz, false, &prefs).unwrap();
        let bytes = std::fs::read(&usdz).unwrap();
        let zip = cw_zip::ZipArchive::new(&bytes).unwrap();
        assert!(
            zip.entries()
                .iter()
                .filter_map(cw_zip::Entry::name)
                .any(|n| n.ends_with(".usdc") || n.ends_with(".usda"))
        );
        for bad in ["a:b.usdz", "a?.usdz", "a*.usdz", "a|b.usdz", "a\"b.usdz"] {
            let e = export_usd(&d, &dir.join(bad), false, &prefs).unwrap_err();
            assert_eq!(e.message_id, Some(message_ids::EXPORT_USD_NAME), "{bad}");
        }
        let e = export_usd(&d, &dir.join("missing").join("a.usdz"), false, &prefs).unwrap_err();
        assert_eq!(e.message_id, Some(message_ids::EXPORT_USD_NAME));
        assert!(export_usd(&d, &dir.join("a.obj"), false, &prefs).is_err());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn mesh_files_read_in_their_units() {
        let dir = scratch("meshread");
        let d = design();
        let prefs = Preferences::default();
        let stl = dir.join("a.stl");
        export_mesh(&d, &stl, MeshFormat::Stl, None, &prefs).unwrap();
        let extent = |design: &LocalDesign| {
            let mut hi = f64::MIN;
            for c in &design.components {
                for b in &c.bodies {
                    if let BodyGeometry::Mesh(m) = &b.geometry {
                        hi = hi.max(m.bounding_box().unwrap().max.x);
                    }
                }
            }
            hi
        };
        // Centimetres when opening or with no unit; millimetres when asked.
        let open = read_mesh_file(
            &stl,
            ImportMode::Open,
            StlImportOptions { user_unit: 3 },
            &prefs,
        )
        .unwrap();
        assert!((extent(&open) - 11.0).abs() < 1e-5);
        let mm = read_mesh_file(
            &stl,
            ImportMode::Import,
            StlImportOptions { user_unit: 3 },
            &prefs,
        )
        .unwrap();
        assert!((extent(&mm) - 1.1).abs() < 1e-5);
        // OBJ keeps polygons unless triangulation is on.
        let obj = dir.join("q.obj");
        std::fs::write(&obj, "v 0 0 0\nv 1 0 0\nv 1 1 0\nv 0 1 0\nf 1 2 3 4\n").unwrap();
        let kept =
            read_mesh_file(&obj, ImportMode::Open, StlImportOptions::default(), &prefs).unwrap();
        let mesh = |d: &LocalDesign| {
            d.components
                .iter()
                .flat_map(|c| &c.bodies)
                .find_map(|b| match &b.geometry {
                    BodyGeometry::Mesh(m) => Some(m.clone()),
                    _ => None,
                })
                .unwrap()
        };
        assert_eq!(mesh(&kept).polygon_sizes, [4]);
        let tri = read_mesh_file(
            &obj,
            ImportMode::Open,
            StlImportOptions::default(),
            &Preferences {
                mesh_triangulate: true,
                ..prefs
            },
        )
        .unwrap();
        assert!(mesh(&tri).polygon_sizes.is_empty());
        assert_eq!(mesh(&tri).triangles.len(), 2);
        // A broken file still opens, empty; an unknown suffix does not.
        let bad = dir.join("bad.stl");
        std::fs::write(&bad, b"\x00\x01").unwrap();
        let empty =
            read_mesh_file(&bad, ImportMode::Open, StlImportOptions::default(), &prefs).unwrap();
        assert!(empty.body_occurrences(true).is_empty());
        assert!(
            read_mesh_file(
                &dir.join("a.ply"),
                ImportMode::Open,
                StlImportOptions::default(),
                &prefs
            )
            .is_err()
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn single_3mf_carries_the_design_thumbnail() {
        let dir = scratch("thumb");
        let d = design();
        let png = design_thumbnail_png(&d, 64).unwrap();
        let r = crate::formats::raster::decode_png(&png).unwrap();
        assert_eq!((r.width, r.height), (64, 64));
        assert!(r.rgba.chunks(4).any(|p| p[3] == 255));
        let p = dir.join("t.3mf");
        export_mesh(&d, &p, MeshFormat::ThreeMf, None, &Preferences::default()).unwrap();
        let bytes = std::fs::read(&p).unwrap();
        let zip = cw_zip::ZipArchive::new(&bytes).unwrap();
        let thumb = zip.by_name("Metadata/thumbnail.png").unwrap();
        let r = crate::formats::raster::decode_png(&zip.read(thumb).unwrap()).unwrap();
        assert_eq!(
            (r.width, r.height),
            (TMF_THUMBNAIL_SIZE, TMF_THUMBNAIL_SIZE)
        );
        let _ = std::fs::remove_dir_all(&dir);
    }
}
