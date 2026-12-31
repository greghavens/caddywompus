//! The export manager and its options (design-structure.md §16).
//!
//! `create*ExportOptions` builds an [`ExportOptions`] and exports nothing;
//! [`Design::execute_export`] performs the export. The options model is complete here:
//! the per-format members and their defaults, the file-name rules, the geometry each
//! factory and the geometry setter accept, and the mesh refinement presets with the
//! tolerances they compute from the size of the geometry.
//!
//! Writing a file is a translator's work. Two translators are built in: the `.f3d`
//! archive (`FusionArchiveExportOptions`) and the native `.c3d` design file (this
//! project's own format). Every other format is written by an [`ExportTranslator`] the
//! caller supplies through [`Design::execute_export_with`]; the manager resolves the
//! geometry into the bodies to write, with their placements and visibility, and hands
//! that [`ExportRequest`] to it.

use std::path::Path;

pub use cw_c3d::place;
use cw_units::{DistanceUnits, UnitSystem};

use crate::attributes::AttributeTarget;
use crate::components::ROOT;
use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::state::BodyRecord;
use crate::types::{
    BodyKey, ComponentFolder, ComponentKey, EntryKey, EntryKind, IDENTITY, OccurrencePath,
    Transform,
};

/// The file format of an export.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ExportFormat {
    /// IGES (`IGESExportOptions`).
    Iges,
    /// STEP (`STEPExportOptions`).
    Step,
    /// SAT (`SATExportOptions`).
    Sat,
    /// SMT (`SMTExportOptions`).
    Smt,
    /// The `.f3d` archive (`FusionArchiveExportOptions`).
    FusionArchive,
    /// USD (`USDExportOptions`).
    Usd,
    /// STL (`STLExportOptions`).
    Stl,
    /// OBJ (`OBJExportOptions`).
    Obj,
    /// 3MF (`C3MFExportOptions`).
    ThreeMf,
    /// A sketch as DXF (`DXFSketchExportOptions`).
    DxfSketch,
    /// SVF (`SVFExportOptions`): `filename` is the output folder.
    Svf,
    /// The native `.c3d` design file.
    C3d,
}

impl ExportFormat {
    /// Whether the format is one of the mesh formats (STL, OBJ, 3MF).
    #[must_use]
    pub const fn is_mesh(self) -> bool {
        matches!(self, Self::Stl | Self::Obj | Self::ThreeMf)
    }

    /// The extension `execute` appends when the file name has none of the accepted
    /// ones, and the extensions accepted as they are (compared ignoring case).
    #[must_use]
    pub const fn extensions(self) -> (&'static str, &'static [&'static str]) {
        match self {
            Self::Iges => (".igs", &[".igs", ".iges"]),
            Self::Step => (".step", &[".step", ".stp"]),
            Self::Sat => (".sat", &[".sat"]),
            Self::Smt => (".smt", &[".smt"]),
            Self::FusionArchive => (".f3d", &[".f3d"]),
            Self::Usd => (".usdz", &[".usdz"]),
            Self::Stl => (".stl", &[".stl"]),
            Self::Obj => (".obj", &[".obj"]),
            Self::ThreeMf => (".3mf", &[".3mf"]),
            Self::DxfSketch => (".dxf", &[".dxf"]),
            Self::Svf => ("", &[]),
            Self::C3d => (".c3d", &[".c3d"]),
        }
    }

    /// Whether file names are checked when set (the solid, archive and DXF formats);
    /// the mesh formats check only non-empty names and SVF names a folder.
    const fn checks_names(self) -> bool {
        !self.is_mesh() && !matches!(self, Self::Svf)
    }
}

/// The file name with the format's extension appended when it carries none of the
/// accepted ones.
#[must_use]
pub fn with_extension(filename: &str, format: ExportFormat) -> String {
    let (append, accepted) = format.extensions();
    let lower = filename.to_ascii_lowercase();
    if append.is_empty() || accepted.iter().any(|e| lower.ends_with(e)) {
        filename.to_owned()
    } else {
        format!("{filename}{append}")
    }
}

/// Whether a file name is acceptable: not empty, not ending in a path separator; its
/// last part neither starts nor ends with a space, holds no control character and none
/// of `< > : " |`, and does not end in a dot (`.` and `..` excepted).
#[must_use]
pub fn is_valid_filename(filename: &str) -> bool {
    if filename.is_empty() || filename.ends_with(['/', '\\']) {
        return false;
    }
    let name = filename.rsplit(['/', '\\']).next().unwrap_or(filename);
    if name.starts_with(' ') || name.ends_with(' ') {
        return false;
    }
    if name
        .chars()
        .any(|c| c.is_control() || matches!(c, '<' | '>' | ':' | '"' | '|'))
    {
        return false;
    }
    !(name.ends_with('.') && name != "." && name != "..")
}

/// What an export writes.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
pub enum ExportGeometry {
    /// A component and everything in it.
    Component(ComponentKey),
    /// An occurrence and everything in it, in its context.
    Occurrence(OccurrencePath),
    /// One B-Rep body.
    Body(BodyKey),
    /// A sketch (DXF sketch export).
    Sketch(EntryKey),
}

/// `MeshRefinementSettings`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum MeshRefinement {
    /// Fine tessellation.
    High = 0,
    /// The default.
    Medium = 1,
    /// Coarse tessellation.
    Low = 2,
    /// The four tolerances as set.
    Custom = 3,
}

impl MeshRefinement {
    /// The refinement for an API value.
    #[must_use]
    pub const fn from_api(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::High),
            1 => Some(Self::Medium),
            2 => Some(Self::Low),
            3 => Some(Self::Custom),
            _ => None,
        }
    }

    /// The surface-deviation slider level of a preset.
    const fn surface_level(self) -> Option<f64> {
        match self {
            Self::High => Some(35.0),
            Self::Medium => Some(60.0),
            Self::Low => Some(80.0),
            Self::Custom => None,
        }
    }

    /// The normal deviation of a preset.
    const fn normal_deviation(self) -> Option<f64> {
        match self {
            Self::High => Some(10.0),
            Self::Medium => Some(15.0),
            Self::Low => Some(30.0),
            Self::Custom => None,
        }
    }
}

/// The aspect ratio every preset sets.
pub const PRESET_ASPECT_RATIO: f64 = 21.5;

/// The surface deviation of a slider level `level` (0–100) for bodies whose smallest and
/// largest diagonals are `s` and `big_s`: `0.01^(1 − L/100) × max(s + (S − s)·L/100, 1) ×
/// 0.001`.
#[must_use]
pub fn surface_deviation_for(s: f64, big_s: f64, level: f64) -> f64 {
    let t = level / 100.0;
    0.01_f64.powf(1.0 - t) * (s + (big_s - s) * t).max(1.0) * 0.001
}

/// The maximum edge length of a slider level: `0.001^(1 − L/100) × max(s + (S − s)·L/100,
/// 1)`. The presets use level 100, which gives `max(S, 1)`.
#[must_use]
pub fn edge_length_for(s: f64, big_s: f64, level: f64) -> f64 {
    let t = level / 100.0;
    0.001_f64.powf(1.0 - t) * (s + (big_s - s) * t).max(1.0)
}

/// The mesh members of the STL, OBJ and 3MF options.
#[derive(Clone, Debug, PartialEq)]
pub struct MeshSettings {
    /// `isBinaryFormat` (STL only; `None` for OBJ and 3MF).
    pub is_binary_format: Option<bool>,
    /// `isOneFilePerBody`.
    pub is_one_file_per_body: bool,
    /// `meshRefinement`.
    pub mesh_refinement: MeshRefinement,
    /// `surfaceDeviation`, in the design's default length unit after a preset.
    pub surface_deviation: f64,
    /// `normalDeviation`.
    pub normal_deviation: f64,
    /// `maximumEdgeLength`, in the design's default length unit after a preset.
    pub maximum_edge_length: f64,
    /// `aspectRatio`.
    pub aspect_ratio: f64,
    /// `printUtility`.
    pub print_utility: String,
    /// `sendToPrintUtility`.
    pub send_to_print_utility: bool,
    /// The stored `unitType`: `None` reads the design's length unit (STL until set),
    /// and 3MF has no unit type at all.
    unit_type: Option<DistanceUnits>,
}

impl MeshSettings {
    /// The `unitType` the options hold themselves: `None` until one is set (STL then
    /// reads the design's length unit, and its writer keeps its own default settings).
    #[must_use]
    pub const fn stored_unit_type(&self) -> Option<DistanceUnits> {
        self.unit_type
    }
}

/// The members of `DXFSketchExportOptions`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DxfSketchSettings {
    /// `units`.
    pub units: DistanceUnits,
    /// `isConstructionExported`.
    pub is_construction_exported: bool,
    /// `isPointsExported`.
    pub is_points_exported: bool,
    /// `isProjectedGeometryExported`.
    pub is_projected_geometry_exported: bool,
}

/// Which kinds of a sketch's geometry are shown; new sketches show them all.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SketchDisplay {
    /// The points the user placed.
    pub points: bool,
    /// Geometry projected from elsewhere.
    pub projected: bool,
    /// Construction geometry.
    pub construction: bool,
}

/// The key a sketch keeps its hidden kinds of geometry under.
const SKETCH_HIDDEN: &str = "sketch.hidden";

/// An export options object (`ExportOptions` and its format-specific members).
#[derive(Clone, Debug, PartialEq)]
pub struct ExportOptions {
    design: u64,
    format: ExportFormat,
    filename: String,
    geometry: Option<ExportGeometry>,
    /// `isIncludingInvisibleBodies` (honoured by STEP only).
    pub is_including_invisible_bodies: bool,
    /// `isIncludingInvisibleComponents` (honoured by STEP only).
    pub is_including_invisible_components: bool,
    /// `STEPExportOptions.wantTempIds`.
    pub want_temp_ids: bool,
    smt_version: i32,
    mesh: Option<MeshSettings>,
    /// The DXF sketch members.
    pub dxf_sketch: Option<DxfSketchSettings>,
    manifest_filename: String,
    output_filenames: Vec<String>,
}

/// The SMT version new options carry: the major version of the bundled kernel.
pub const SMT_CURRENT_VERSION: i32 = 232;
/// The oldest SMT version accepted.
pub const SMT_OLDEST_VERSION: i32 = 218;

impl ExportOptions {
    fn new(design: u64, format: ExportFormat, filename: &str) -> Self {
        Self {
            design,
            format,
            filename: filename.to_owned(),
            geometry: None,
            is_including_invisible_bodies: false,
            is_including_invisible_components: false,
            want_temp_ids: false,
            smt_version: SMT_CURRENT_VERSION,
            mesh: None,
            dxf_sketch: None,
            manifest_filename: String::new(),
            output_filenames: Vec::new(),
        }
    }

    /// The format.
    #[must_use]
    pub const fn format(&self) -> ExportFormat {
        self.format
    }

    /// `filename` (the output folder for SVF).
    #[must_use]
    pub fn filename(&self) -> &str {
        &self.filename
    }

    /// `filename` setter. The name is stored first; for the formats that check names an
    /// unacceptable name then fails (the name stays stored), while the mesh formats
    /// accept an empty name.
    ///
    /// # Errors
    /// Code 3 for an unacceptable name.
    pub fn set_filename(&mut self, filename: &str) -> DesignResult<bool> {
        api(|| {
            filename.clone_into(&mut self.filename);
            let refused = if self.format.checks_names() {
                !is_valid_filename(filename)
            } else {
                self.format.is_mesh() && !filename.is_empty() && !is_valid_filename(filename)
            };
            if refused {
                return Err(DesignError::bad_call("the file name is not valid"));
            }
            Ok(true)
        })
    }

    /// `geometry`: `None` is a null geometry (the factories store the root component
    /// when given none).
    #[must_use]
    pub const fn geometry(&self) -> Option<&ExportGeometry> {
        self.geometry.as_ref()
    }

    /// `SMTExportOptions.version`.
    #[must_use]
    pub const fn smt_version(&self) -> i32 {
        self.smt_version
    }

    /// `SMTExportOptions.version` setter: versions from 218 to the current one.
    ///
    /// # Errors
    /// Code 3 for other options or a version outside the range (the value stays).
    pub fn set_smt_version(&mut self, version: i32) -> DesignResult<bool> {
        api(|| {
            if self.format != ExportFormat::Smt {
                return Err(DesignError::bad_call("the options are not SMT options"));
            }
            if !(SMT_OLDEST_VERSION..=SMT_CURRENT_VERSION).contains(&version) {
                return Err(DesignError::bad_call(format!(
                    "SMT version {version} is not supported"
                )));
            }
            self.smt_version = version;
            Ok(true)
        })
    }

    /// The mesh members (STL, OBJ, 3MF).
    #[must_use]
    pub const fn mesh(&self) -> Option<&MeshSettings> {
        self.mesh.as_ref()
    }

    /// `SVFExportOptions.manifestFilename`: empty until an export ran.
    #[must_use]
    pub fn manifest_filename(&self) -> &str {
        &self.manifest_filename
    }

    /// `SVFExportOptions.outputFilenames`: empty until an export ran.
    #[must_use]
    pub fn output_filenames(&self) -> &[String] {
        &self.output_filenames
    }

    fn mesh_mut(&mut self) -> DesignResult<&mut MeshSettings> {
        self.mesh
            .as_mut()
            .ok_or_else(|| DesignError::bad_call("the options have no mesh settings"))
    }

    /// `isOneFilePerBody` setter; true also turns `sendToPrintUtility` off.
    ///
    /// # Errors
    /// Code 3 for options without mesh settings.
    pub fn set_one_file_per_body(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            let m = self.mesh_mut()?;
            m.is_one_file_per_body = on;
            if on {
                m.send_to_print_utility = false;
            }
            Ok(true)
        })
    }

    /// `sendToPrintUtility` setter: stored as given.
    ///
    /// # Errors
    /// Code 3 for options without mesh settings.
    pub fn set_send_to_print_utility(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            self.mesh_mut()?.send_to_print_utility = on;
            Ok(true)
        })
    }

    /// `printUtility` setter.
    ///
    /// # Errors
    /// Code 3 for options without mesh settings.
    pub fn set_print_utility(&mut self, utility: &str) -> DesignResult<bool> {
        api(|| {
            utility.clone_into(&mut self.mesh_mut()?.print_utility);
            Ok(true)
        })
    }

    /// `isBinaryFormat` setter (STL).
    ///
    /// # Errors
    /// Code 3 for options other than STL.
    pub fn set_binary_format(&mut self, on: bool) -> DesignResult<bool> {
        api(|| {
            let m = self.mesh_mut()?;
            match &mut m.is_binary_format {
                Some(b) => {
                    *b = on;
                    Ok(true)
                }
                None => Err(DesignError::bad_call("the format has no binary form")),
            }
        })
    }

    /// `unitType` setter (STL and OBJ): millimetre to foot (0–4) are accepted and fixed.
    ///
    /// # Errors
    /// Code 3 for 3MF and non-mesh options or a value outside 0–4.
    pub fn set_unit_type(&mut self, value: i32) -> DesignResult<bool> {
        api(|| {
            if !matches!(self.format, ExportFormat::Stl | ExportFormat::Obj) {
                return Err(DesignError::bad_call("the format has no unit type"));
            }
            let unit = (0..=4)
                .contains(&value)
                .then(|| DistanceUnits::from_api(value))
                .flatten()
                .ok_or_else(|| {
                    DesignError::bad_call(format!("unit type value {value} out of range"))
                })?;
            self.mesh_mut()?.unit_type = Some(unit);
            Ok(true)
        })
    }

    /// The manual tolerance setters (`surfaceDeviation`, `normalDeviation`,
    /// `maximumEdgeLength`, `aspectRatio`): the value is stored as given and the
    /// refinement becomes Custom.
    ///
    /// # Errors
    /// Code 3 for options without mesh settings or a negative surface deviation.
    pub fn set_tolerance(&mut self, tolerance: MeshTolerance, value: f64) -> DesignResult<bool> {
        api(|| {
            let m = self.mesh_mut()?;
            match tolerance {
                MeshTolerance::SurfaceDeviation => {
                    if value < 0.0 {
                        return Err(DesignError::bad_call(
                            "the surface deviation must not be negative",
                        ));
                    }
                    m.surface_deviation = value;
                }
                MeshTolerance::NormalDeviation => m.normal_deviation = value,
                MeshTolerance::MaximumEdgeLength => m.maximum_edge_length = value,
                MeshTolerance::AspectRatio => m.aspect_ratio = value,
            }
            m.mesh_refinement = MeshRefinement::Custom;
            Ok(true)
        })
    }
}

/// One of the four mesh tolerances.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MeshTolerance {
    /// `surfaceDeviation`.
    SurfaceDeviation,
    /// `normalDeviation`.
    NormalDeviation,
    /// `maximumEdgeLength`.
    MaximumEdgeLength,
    /// `aspectRatio`.
    AspectRatio,
}

/// One body an export writes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExportBody {
    /// The body.
    pub body: BodyKey,
    /// The component that owns it.
    pub component: ComponentKey,
    /// Its placement in the exported geometry's space.
    pub transform: Transform,
    /// Whether the body itself is shown: its light bulb, its groups' and its folder's.
    pub is_body_shown: bool,
    /// Whether every occurrence it is seen through is shown.
    pub is_component_shown: bool,
}

impl ExportBody {
    /// Whether the body is visible.
    #[must_use]
    pub const fn is_visible(&self) -> bool {
        self.is_body_shown && self.is_component_shown
    }
}

/// What an [`ExportTranslator`] writes.
#[derive(Debug)]
pub struct ExportRequest<'a> {
    /// The design.
    pub design: &'a Design,
    /// The options.
    pub options: &'a ExportOptions,
    /// The file (or SVF folder) to write: the options' name with the format's extension.
    pub path: String,
    /// The bodies to write, after the visibility filters.
    pub bodies: Vec<ExportBody>,
}

/// What a translator wrote.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ExportWritten {
    /// The files written, relative to the output folder (SVF) or the file itself.
    pub files: Vec<String>,
    /// The main manifest among them (SVF).
    pub manifest: Option<String>,
}

/// A writer of one export format.
pub trait ExportTranslator {
    /// Whether it writes this format.
    fn writes(&self, format: ExportFormat) -> bool;

    /// Writes the export. `Ok(None)` is a failure the translator reports without an
    /// error (`execute` then returns false).
    ///
    /// # Errors
    /// The translator's failure, reported by `execute`.
    fn write(&mut self, request: &ExportRequest<'_>) -> DesignResult<Option<ExportWritten>>;
}

impl Design {
    fn check_options(&self, options: &ExportOptions) -> DesignResult<()> {
        if options.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the export options belong to another design",
            ));
        }
        Ok(())
    }

    /// Whether a geometry handle resolves.
    fn geometry_resolves(&self, geometry: &ExportGeometry) -> bool {
        match geometry {
            ExportGeometry::Component(c) => self.component_index(*c).is_ok(),
            ExportGeometry::Occurrence(p) => self.path_indices(p).is_ok(),
            ExportGeometry::Body(b) => self.body_record(*b).is_ok(),
            ExportGeometry::Sketch(k) => self.entry_index(*k).is_ok_and(|i| {
                self.state.entry(i).map(crate::state::Entry::kind) == Some(EntryKind::Sketch)
            }),
        }
    }

    /// The live record of a body.
    pub(crate) fn body_record(&self, body: BodyKey) -> DesignResult<BodyRecord> {
        if body.design != self.state.uid {
            return Err(DesignError::bad_call("the body belongs to another design"));
        }
        self.state
            .bodies()
            .into_iter()
            .find(|b| b.source == body.source && b.ordinal == body.ordinal)
            .ok_or_else(|| DesignError::bad_call("the body no longer exists"))
    }

    /// The bodies of a geometry with their placements in the geometry's space and their
    /// visibility.
    pub(crate) fn geometry_bodies(&self, geometry: &ExportGeometry) -> Vec<ExportBody> {
        self.geometry_instances(geometry)
            .into_iter()
            .map(|(_, body)| body)
            .collect()
    }

    /// Every instance of a body in a component or occurrence: the path of the occurrence it
    /// stands in, in the space of the geometry (an occurrence's own path from the root
    /// included, `None` for a component's own bodies), and the body with its placement and
    /// visibility there. Two occurrences at one place are two instances.
    ///
    /// # Errors
    /// Code 3 for a geometry that no longer exists.
    pub fn body_instances(
        &self,
        geometry: &ExportGeometry,
    ) -> DesignResult<Vec<(Option<OccurrencePath>, ExportBody)>> {
        api(|| {
            if !self.geometry_resolves(geometry) {
                return Err(DesignError::bad_call("the geometry no longer exists"));
            }
            Ok(self
                .geometry_instances(geometry)
                .into_iter()
                .map(|(path, body)| {
                    let design = self.state.uid;
                    let path = (!path.is_empty()).then_some(OccurrencePath { design, path });
                    (path, body)
                })
                .collect())
        })
    }

    fn geometry_instances(&self, geometry: &ExportGeometry) -> Vec<(Vec<u64>, ExportBody)> {
        let bodies = self.state.bodies();
        // A path is shown when every light bulb along it is on, seen from the context
        // of the exported geometry (proxy bulb records included).
        let in_component = |component: u64, transform: &Transform, path: &[u64]| {
            let shown = self.state.path_visible(path);
            bodies
                .iter()
                .filter(|b| b.component == component)
                .map(|b| {
                    let body = ExportBody {
                        body: self.body_key(b.source, b.ordinal),
                        component: self.component_key(component),
                        transform: *transform,
                        is_body_shown: self.state.body_shown(b.source, b.ordinal, b.component),
                        is_component_shown: shown,
                    };
                    (path.to_vec(), body)
                })
                .collect::<Vec<_>>()
        };
        // Everything below `prefix` (a path in the geometry's context, empty for a
        // component), placed by the prefix's placement.
        let under = |component: u64, prefix: &[u64]| {
            let base = if prefix.is_empty() {
                IDENTITY
            } else {
                self.state.path_transform(prefix).unwrap_or(IDENTITY)
            };
            let mut out = in_component(component, &base, prefix);
            for path in self.state.all_paths(component) {
                let full: Vec<u64> = prefix.iter().chain(&path).copied().collect();
                let t = self.state.path_transform(&full).unwrap_or(IDENTITY);
                let leaf = self.state.occurrences[&path[path.len() - 1]].component;
                out.extend(in_component(leaf, &t, &full));
            }
            out
        };
        match geometry {
            ExportGeometry::Component(c) => under(c.index, &[]),
            ExportGeometry::Occurrence(p) => {
                let leaf = self.state.occurrences[&p.path[p.path.len() - 1]].component;
                under(leaf, &p.path)
            }
            ExportGeometry::Body(k) => bodies
                .iter()
                .filter(|b| b.source == k.source && b.ordinal == k.ordinal)
                .map(|b| {
                    let body = ExportBody {
                        body: *k,
                        component: self.component_key(b.component),
                        transform: IDENTITY,
                        is_body_shown: self.state.body_shown(b.source, b.ordinal, b.component),
                        is_component_shown: true,
                    };
                    (Vec::new(), body)
                })
                .collect(),
            ExportGeometry::Sketch(_) => Vec::new(),
        }
    }

    /// Whether a sketch is shown wherever its component is: its own light bulb, those of
    /// the groups that hold it and that of its component's sketches folder. The bulbs of
    /// occurrences play no part.
    ///
    /// # Errors
    /// Code 3 for an entry that is not a sketch.
    pub fn sketch_is_shown(&self, sketch: EntryKey) -> DesignResult<bool> {
        api(|| {
            let i = self.entry_index(sketch)?;
            let entry = self
                .state
                .entry(i)
                .ok_or_else(|| DesignError::bad_call("the sketch no longer exists"))?;
            let crate::state::EntryData::Sketch { light_bulb, .. } = entry.data else {
                return Err(DesignError::bad_call("the entity is not a sketch"));
            };
            Ok(light_bulb
                && self
                    .state
                    .enclosing_groups_on(crate::journal::GroupMember::Sketch(i))
                && self
                    .state
                    .components
                    .get(&entry.component)
                    .is_some_and(|c| c.folder_bulb(ComponentFolder::Sketches)))
        })
    }

    /// The smallest and largest body diagonal of a geometry, in the design's default
    /// length unit; `None` when no body of it has a known size.
    fn geometry_size(&self, geometry: &ExportGeometry) -> Option<(f64, f64)> {
        let records = self.state.bodies();
        let diagonals: Vec<f64> = self
            .geometry_bodies(geometry)
            .iter()
            .filter_map(|b| {
                records
                    .iter()
                    .find(|r| r.source == b.body.source && r.ordinal == b.body.ordinal)
                    .and_then(|r| r.extent)
                    .map(|e| e.diagonal())
            })
            .collect();
        if diagonals.is_empty() {
            return None;
        }
        let per_unit = self.distance_display_units().unit().to_internal(1.0);
        let s = diagonals.iter().copied().fold(f64::INFINITY, f64::min) / per_unit;
        let big_s = diagonals.iter().copied().fold(f64::NEG_INFINITY, f64::max) / per_unit;
        Some((s, big_s))
    }

    /// Stores a preset, then computes the four tolerances from the geometry's size.
    /// Custom keeps them and gives false; an unknown size gives `None` (nothing more
    /// than the preset stored).
    fn apply_preset(
        &self,
        options: &mut ExportOptions,
        refinement: MeshRefinement,
    ) -> DesignResult<Option<bool>> {
        let size = options
            .geometry
            .as_ref()
            .and_then(|g| self.geometry_size(g));
        let m = options.mesh_mut()?;
        m.mesh_refinement = refinement;
        let (Some(level), Some(normal)) =
            (refinement.surface_level(), refinement.normal_deviation())
        else {
            return Ok(Some(false));
        };
        let Some((s, big_s)) = size else {
            return Ok(None);
        };
        m.surface_deviation = surface_deviation_for(s, big_s, level);
        m.maximum_edge_length = edge_length_for(s, big_s, 100.0);
        m.normal_deviation = normal;
        m.aspect_ratio = PRESET_ASPECT_RATIO;
        Ok(Some(true))
    }

    /// `meshRefinement` setter: stores the value, then a preset recomputes the four
    /// tolerances from the size of the geometry. Custom keeps them and returns false;
    /// when the size cannot be measured the preset stays stored and the result is false
    /// without an error.
    ///
    /// # Errors
    /// Code 3 for options without mesh settings, a value outside the enumeration, or a
    /// null geometry.
    pub fn set_mesh_refinement(
        &self,
        options: &mut ExportOptions,
        value: i32,
    ) -> DesignResult<bool> {
        api(|| {
            self.check_options(options)?;
            let refinement = MeshRefinement::from_api(value).ok_or_else(|| {
                DesignError::bad_call(format!("mesh refinement value {value} out of range"))
            })?;
            if options.geometry.is_none() {
                return Err(DesignError::bad_call("the export has no geometry"));
            }
            Ok(self.apply_preset(options, refinement)?.unwrap_or(false))
        })
    }

    /// `geometry` setter.
    ///
    /// The mesh formats accept a body, an occurrence or a component: the geometry and
    /// the Medium refinement are stored first, then the tolerances are measured; when
    /// they cannot be, the call fails and the four tolerances keep their values. Every
    /// other format stores whatever it is given, null included, and fails only at
    /// export.
    ///
    /// # Errors
    /// Mesh formats: code 3 for a null or sketch geometry or a geometry whose size
    /// cannot be measured.
    pub fn set_export_geometry(
        &self,
        options: &mut ExportOptions,
        geometry: Option<ExportGeometry>,
    ) -> DesignResult<bool> {
        api(|| {
            self.check_options(options)?;
            if !options.format.is_mesh() {
                options.geometry = geometry;
                return Ok(true);
            }
            let g = match geometry {
                None | Some(ExportGeometry::Sketch(_)) => {
                    return Err(DesignError::bad_call(
                        "a mesh export takes a body, an occurrence or a component",
                    ));
                }
                Some(g) => g,
            };
            options.geometry = Some(g);
            match self.apply_preset(options, MeshRefinement::Medium)? {
                Some(_) => Ok(true),
                None => Err(DesignError::bad_call(
                    "the mesh tolerances cannot be computed for the geometry",
                )),
            }
        })
    }

    fn solid_options(
        &self,
        format: ExportFormat,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        api(|| {
            if format.checks_names() && !is_valid_filename(filename) {
                return Err(DesignError::bad_call("the file name is not valid"));
            }
            let component = match geometry {
                Some(c) => {
                    self.component_index(c)?;
                    c
                }
                None => self.component_key(ROOT),
            };
            let mut o = ExportOptions::new(self.state.uid, format, filename);
            o.geometry = Some(ExportGeometry::Component(component));
            Ok(o)
        })
    }

    /// `createIGESExportOptions(filename, geometry)`: a component, `None` for the root
    /// component.
    ///
    /// # Errors
    /// Code 3 for an unacceptable file name or a stale component.
    pub fn create_iges_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::Iges, filename, geometry)
    }

    /// `createSTEPExportOptions(filename, geometry)`.
    ///
    /// # Errors
    /// As [`Design::create_iges_export_options`].
    pub fn create_step_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::Step, filename, geometry)
    }

    /// `createSATExportOptions(filename, geometry)`.
    ///
    /// # Errors
    /// As [`Design::create_iges_export_options`].
    pub fn create_sat_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::Sat, filename, geometry)
    }

    /// `createSMTExportOptions(filename, geometry)`; `version` starts at
    /// [`SMT_CURRENT_VERSION`].
    ///
    /// # Errors
    /// As [`Design::create_iges_export_options`].
    pub fn create_smt_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::Smt, filename, geometry)
    }

    /// `createFusionArchiveExportOptions(filename, geometry)`.
    ///
    /// # Errors
    /// As [`Design::create_iges_export_options`].
    pub fn create_fusion_archive_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::FusionArchive, filename, geometry)
    }

    /// `createUSDExportOptions(filename, geometry)`.
    ///
    /// # Errors
    /// As [`Design::create_iges_export_options`].
    pub fn create_usd_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::Usd, filename, geometry)
    }

    /// `createSVFExportOptions(folder, geometry)` (hidden): `filename` is the folder;
    /// the manifest and output names stay empty until an export ran.
    ///
    /// # Errors
    /// Code 3 for a stale component.
    pub fn create_svf_export_options(
        &self,
        folder: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::Svf, folder, geometry)
    }

    /// Options writing the design to a new native `.c3d` design file.
    ///
    /// # Errors
    /// As [`Design::create_iges_export_options`].
    pub fn create_c3d_export_options(
        &self,
        filename: &str,
        geometry: Option<ComponentKey>,
    ) -> DesignResult<ExportOptions> {
        self.solid_options(ExportFormat::C3d, filename, geometry)
    }

    fn mesh_options(
        &self,
        format: ExportFormat,
        geometry: ExportGeometry,
        filename: &str,
    ) -> DesignResult<ExportOptions> {
        api(|| {
            if matches!(geometry, ExportGeometry::Sketch(_)) || !self.geometry_resolves(&geometry) {
                return Err(DesignError::bad_call(
                    "a mesh export takes a body, an occurrence or a component",
                ));
            }
            if !filename.is_empty() && !is_valid_filename(filename) {
                return Err(DesignError::bad_call("the file name is not valid"));
            }
            let mut o = ExportOptions::new(self.state.uid, format, filename);
            o.mesh = Some(MeshSettings {
                is_binary_format: (format == ExportFormat::Stl).then_some(true),
                is_one_file_per_body: false,
                mesh_refinement: MeshRefinement::Medium,
                surface_deviation: 1.0,
                normal_deviation: 15.0,
                maximum_edge_length: 100.0,
                aspect_ratio: PRESET_ASPECT_RATIO,
                print_utility: String::new(),
                send_to_print_utility: false,
                unit_type: (format == ExportFormat::Obj).then_some(DistanceUnits::Centimeter),
            });
            o.geometry = Some(geometry);
            if self.apply_preset(&mut o, MeshRefinement::Medium)?.is_none() {
                return Err(DesignError::bad_call(
                    "the mesh tolerances cannot be computed for the geometry",
                ));
            }
            Ok(o)
        })
    }

    /// `createSTLExportOptions(geometry, filename)`: a body, occurrence or component
    /// with at least one body of known size.
    ///
    /// # Errors
    /// Code 3 for another geometry, a stale handle, an unacceptable non-empty file
    /// name, or a geometry whose size cannot be measured.
    pub fn create_stl_export_options(
        &self,
        geometry: ExportGeometry,
        filename: &str,
    ) -> DesignResult<ExportOptions> {
        self.mesh_options(ExportFormat::Stl, geometry, filename)
    }

    /// `createOBJExportOptions(geometry, filename)`.
    ///
    /// # Errors
    /// As [`Design::create_stl_export_options`].
    pub fn create_obj_export_options(
        &self,
        geometry: ExportGeometry,
        filename: &str,
    ) -> DesignResult<ExportOptions> {
        self.mesh_options(ExportFormat::Obj, geometry, filename)
    }

    /// `createC3MFExportOptions(geometry, filename)`.
    ///
    /// # Errors
    /// As [`Design::create_stl_export_options`].
    pub fn create_3mf_export_options(
        &self,
        geometry: ExportGeometry,
        filename: &str,
    ) -> DesignResult<ExportOptions> {
        self.mesh_options(ExportFormat::ThreeMf, geometry, filename)
    }

    /// `unitType` of STL and OBJ options. STL reads the design's length unit until a
    /// unit is set; OBJ starts at centimetres.
    ///
    /// # Errors
    /// Code 3 for other formats, and for STL options without a set unit while the
    /// design uses the custom unit system or a length unit beyond the foot.
    pub fn export_unit_type(&self, options: &ExportOptions) -> DesignResult<DistanceUnits> {
        api(|| {
            self.check_options(options)?;
            let m = options
                .mesh
                .as_ref()
                .filter(|_| matches!(options.format, ExportFormat::Stl | ExportFormat::Obj))
                .ok_or_else(|| DesignError::bad_call("the format has no unit type"))?;
            if let Some(u) = m.unit_type {
                return Ok(u);
            }
            let unit = self.distance_display_units();
            if self.unit_system() == UnitSystem::Custom || (unit as i32) > 4 {
                return Err(DesignError::bad_call(
                    "the design's length unit has no export unit type",
                ));
            }
            Ok(unit)
        })
    }

    /// `createDXFSketchExportOptions(filename, sketch)`.
    ///
    /// # Errors
    /// Code 3 for a null sketch, a stale entry, an entry that is not a sketch, or an
    /// unacceptable file name.
    pub fn create_dxf_sketch_export_options(
        &self,
        filename: &str,
        sketch: Option<EntryKey>,
    ) -> DesignResult<ExportOptions> {
        api(|| {
            let sketch = sketch.ok_or_else(|| DesignError::bad_call("the sketch is null"))?;
            let g = ExportGeometry::Sketch(sketch);
            if !self.geometry_resolves(&g) {
                return Err(DesignError::bad_call("the entity is not a sketch"));
            }
            if !is_valid_filename(filename) {
                return Err(DesignError::bad_call("the file name is not valid"));
            }
            let mut o = ExportOptions::new(self.state.uid, ExportFormat::DxfSketch, filename);
            o.geometry = Some(g);
            o.dxf_sketch = Some(DxfSketchSettings {
                units: self.distance_display_units(),
                is_construction_exported: true,
                is_points_exported: true,
                is_projected_geometry_exported: true,
            });
            Ok(o)
        })
    }

    /// The sketch an export writes: its points and curves in its own space.
    ///
    /// # Errors
    /// Code 3 for a stale handle or a sketch without a plane.
    pub fn exported_sketch(&self, sketch: EntryKey) -> DesignResult<&cw_sketch::Sketch> {
        api(|| {
            let index = self.entry_index(sketch)?;
            let placed = self.state.sketches.sketches.get(&index);
            Ok(&placed
                .ok_or_else(|| DesignError::bad_call("the sketch has no plane"))?
                .sketch)
        })
    }

    /// What a sketch shows of itself.
    ///
    /// # Errors
    /// Code 3 for a stale handle.
    pub fn sketch_display(&self, sketch: EntryKey) -> DesignResult<SketchDisplay> {
        let hidden = self
            .entity_value(&AttributeTarget::Entry(sketch), SKETCH_HIDDEN)?
            .unwrap_or_default();
        let shows = |kind: &str| !hidden.split(' ').any(|h| h == kind);
        Ok(SketchDisplay {
            points: shows("points"),
            projected: shows("projected"),
            construction: shows("construction"),
        })
    }

    /// Shows or hides kinds of a sketch's geometry, as one undo step.
    ///
    /// # Errors
    /// Code 3 for a stale handle or an entry that is not a sketch.
    pub fn set_sketch_display(
        &mut self,
        sketch: EntryKey,
        display: SketchDisplay,
    ) -> DesignResult<()> {
        if self.entry_kind(sketch) != Some(EntryKind::Sketch) {
            return Err(DesignError::bad_call("the entity is not a sketch"));
        }
        let hidden: Vec<&str> = [
            (display.points, "points"),
            (display.projected, "projected"),
            (display.construction, "construction"),
        ]
        .into_iter()
        .filter_map(|(shown, kind)| (!shown).then_some(kind))
        .collect();
        let hidden = hidden.join(" ");
        self.set_entity_value(
            "sketch display",
            &AttributeTarget::Entry(sketch),
            SKETCH_HIDDEN,
            (!hidden.is_empty()).then_some(hidden.as_str()),
        )
    }

    /// `ExportManager.execute(options)` with the built-in translators: the `.f3d`
    /// archive and the native `.c3d` file.
    ///
    /// # Errors
    /// As [`Design::execute_export_with`].
    pub fn execute_export(&self, options: &mut ExportOptions) -> DesignResult<bool> {
        self.execute_export_with(options, &mut [])
    }

    /// `ExportManager.execute(options)`: the geometry is resolved into the bodies to
    /// write (STEP alone honours the two include flags), the format's extension is
    /// appended to a name without one, and the first translator that writes the format
    /// writes it; the built-in ones write the `.f3d` archive and the `.c3d` file. An
    /// unresolvable geometry or a file that cannot be written gives false without an
    /// error.
    ///
    /// # Errors
    /// Code 3 for options of another design, a null geometry, a mesh export without a
    /// file name that does not go to a print utility, or a format without a translator;
    /// code 2 for an archive export of something other than a component; a
    /// translator's own failure.
    pub fn execute_export_with(
        &self,
        options: &mut ExportOptions,
        translators: &mut [&mut dyn ExportTranslator],
    ) -> DesignResult<bool> {
        api(|| {
            self.check_options(options)?;
            let geometry = options
                .geometry
                .clone()
                .ok_or_else(|| DesignError::bad_call("the export has no geometry"))?;
            if let Some(m) = &options.mesh
                && options.filename.is_empty()
                && !m.send_to_print_utility
            {
                return Err(DesignError::bad_call("the export needs a file name"));
            }
            if options.format == ExportFormat::FusionArchive
                && !matches!(geometry, ExportGeometry::Component(_))
            {
                return Err(DesignError::internal(
                    "an archive export writes a component",
                ));
            }
            if !self.geometry_resolves(&geometry) {
                return Ok(false);
            }
            let mut bodies = self.geometry_bodies(&geometry);
            if options.format == ExportFormat::Step {
                bodies.retain(|b| {
                    (options.is_including_invisible_bodies || b.is_body_shown)
                        && (options.is_including_invisible_components || b.is_component_shown)
                });
            }
            let path = with_extension(&options.filename, options.format);
            let written = {
                let request = ExportRequest {
                    design: self,
                    options,
                    path: path.clone(),
                    bodies,
                };
                if let Some(t) = translators.iter_mut().find(|t| t.writes(options.format)) {
                    t.write(&request)?
                } else {
                    match options.format {
                        ExportFormat::FusionArchive => self.write_archive(&path, &geometry)?,
                        ExportFormat::C3d => self.write_c3d(&path, &geometry)?,
                        f => {
                            return Err(DesignError::bad_call(format!(
                                "no translator for {f:?} export is available"
                            )));
                        }
                    }
                }
            };
            let Some(written) = written else {
                return Ok(false);
            };
            if options.format == ExportFormat::Svf {
                options.manifest_filename = written.manifest.unwrap_or_default();
                options.output_filenames = written.files;
            }
            Ok(true)
        })
    }

    /// The design a design-file export writes: the whole design for the root
    /// component, the component alone for another.
    fn export_design(&self, geometry: &ExportGeometry) -> DesignResult<Self> {
        match geometry {
            ExportGeometry::Component(c) if c.index != ROOT => self.extract_component(*c),
            _ => {
                let mut design = Self::from_history(*self.seed(), self.history().to_vec())?;
                design.set_root_id(self.root_id());
                Ok(design)
            }
        }
    }

    fn write_archive(
        &self,
        path: &str,
        geometry: &ExportGeometry,
    ) -> DesignResult<Option<ExportWritten>> {
        let design = self.export_design(geometry)?;
        let bytes = crate::document::export_f3d_bytes(&design)?;
        Ok(place::place(Path::new(path), place::Allowed::Any, |p| {
            std::fs::write(p, &bytes)
        })
        .ok()
        .map(|_| ExportWritten {
            files: vec![path.to_owned()],
            manifest: None,
        }))
    }

    fn write_c3d(
        &self,
        path: &str,
        geometry: &ExportGeometry,
    ) -> DesignResult<Option<ExportWritten>> {
        let design = self.export_design(geometry)?;
        let mut doc = crate::document::Document::new(design);
        Ok(doc
            .save_as(Path::new(path), "export")
            .ok()
            .map(|_| ExportWritten {
                files: vec![path.to_owned()],
                manifest: None,
            }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_sketch_keeps_what_it_shows() {
        let mut d = Design::new_parametric();
        let sketch = d.add_sketch(None).unwrap();
        let all = d.sketch_display(sketch).unwrap();
        assert!(all.points && all.projected && all.construction);
        let some = SketchDisplay {
            points: false,
            construction: false,
            ..all
        };
        d.set_sketch_display(sketch, some).unwrap();
        let bytes = crate::document::export_f3d_bytes(&d).unwrap();
        let copy = crate::document::import_f3d_bytes(&bytes).unwrap();
        let again = copy.entries()[0];
        assert_eq!(copy.sketch_display(again).unwrap(), some);
        assert!(d.undo().unwrap());
        assert_eq!(d.sketch_display(sketch).unwrap(), all);
    }

    #[test]
    fn file_names_follow_the_acceptance_rules() {
        for bad in [
            "", "dir/", " a.step", "a.step ", "a<b", "a|b", "a\"b", "a:b", "a.", "x\u{1}",
        ] {
            assert!(!is_valid_filename(bad), "{bad:?}");
        }
        for good in ["a.step", "dir/a?b*.step", "dir/..", "."] {
            assert!(is_valid_filename(good), "{good:?}");
        }
    }

    #[test]
    fn missing_extensions_are_appended_ignoring_case() {
        assert_eq!(with_extension("part", ExportFormat::Step), "part.step");
        assert_eq!(with_extension("part.STP", ExportFormat::Step), "part.STP");
        assert_eq!(with_extension("part.iges", ExportFormat::Iges), "part.iges");
        assert_eq!(with_extension("part", ExportFormat::Iges), "part.igs");
        assert_eq!(with_extension("", ExportFormat::Step), ".step");
        assert_eq!(with_extension("m", ExportFormat::Usd), "m.usdz");
        assert_eq!(with_extension("out", ExportFormat::Svf), "out");
    }

    #[test]
    fn preset_tolerances_follow_the_size_formulas() {
        // One body: both diagonals equal its own.
        let d = 50.0;
        assert!((surface_deviation_for(d, d, 60.0) - d * 1.584_893_192e-4).abs() < 1e-9);
        assert!((surface_deviation_for(d, d, 35.0) - d * 5.011_872_336e-5).abs() < 1e-9);
        assert!((surface_deviation_for(d, d, 80.0) - d * 3.981_071_706e-4).abs() < 1e-9);
        assert_eq!(edge_length_for(d, d, 100.0), d);
        // Sizes below one unit are raised to one.
        assert_eq!(edge_length_for(0.2, 0.4, 100.0), 1.0);
    }
}
