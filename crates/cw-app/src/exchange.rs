//! Exchange files: opening and inserting STEP, IGES, SAT and SMT files, the Export dialog,
//! the Save As Mesh dialog of a component or body, and Save as DXF for a sketch.
//!
//! An opened file becomes a new, unsaved design without history; an inserted one becomes a
//! new occurrence of the active component. Both keep the file's components, names and body
//! colours. An export writes what is shown and never changes the design.
//!
//! An opened design is worked on without history until Capture Design History starts a
//! timeline on it; the opposite command deletes the timeline, after asking.

use std::path::{Path, PathBuf};

use cw_design::export::place::{Allowed, PlaceError, place};
use cw_design::export::{
    ExportBody, ExportGeometry, ExportRequest, ExportTranslator, ExportWritten, MeshRefinement,
    PRESET_ASPECT_RATIO, SketchDisplay, edge_length_for, surface_deviation_for,
};
use cw_design::imports::{
    ImportOutcome, ImportedBody, ImportedComponent, ImportedModel, ImportedOccurrence,
};
use cw_design::units::DefaultUnitsPreferences;
use cw_design::{
    BodyKey, Design, DesignError, DesignResult, DesignType, EntryKey, NewDesignOptions,
    OccurrencePath,
};
use cw_translators::atf::model::Rgba;
use cw_translators::design_export::{DesignExporter, PRODUCER_TOLERANCE_SCALE, user_unit_code};
use cw_translators::neutron::{
    BodyGeometry, DesignBody, DesignComponent, DesignOccurrence, DesignSketch, LocalDesign,
};
use cw_translators::requests::{
    self, BrepFormat, C3mfSaveOptions, ImportMode, MeshExportOptions, MeshFormat, MeshSaveOptions,
    ObjSaveOptions, Preferences, SatSaveOptions, StepSaveOptions, StlSaveOptions,
};
use cw_units::DistanceUnits;
use eframe::egui;

use crate::browser::NodeKind;
use crate::documents::{DocId, OpenDocument};
use crate::error::{AppError, AppResult};
use crate::shell::Shell;

/// Insert Local: places the contents of local files in the design.
pub const INSERT: &str = "FusionImportFromLocalDiskCommand";
/// Save As Mesh, on a component or a body.
pub const SAVE_MESH: &str = "FusionSaveAsSTLCommand";
/// 3D Print: the mesh goes to a print application, a file or the Manufacture workspace.
pub const PRINT: &str = "ThreeDprintCmdDef";
/// Save as DXF, on a sketch.
pub const SAVE_DXF: &str = "SketchExportToDXFCommand";

/// Starts a timeline on a design without history.
pub const CAPTURE_HISTORY: &str = "ConvertToPMDesignCommand";
/// Deletes a design's timeline and goes on without one.
pub const DROP_HISTORY: &str = "ConvertToDMDesignCommand";

/// The commands of this module and the version list.
pub const IDS: [&str; 8] = [
    INSERT,
    SAVE_MESH,
    PRINT,
    SAVE_DXF,
    CAPTURE_HISTORY,
    DROP_HISTORY,
    crate::versions::IDS[0],
    crate::versions::IDS[1],
];

/// The files that open as a new design through a translator.
pub const OPEN_EXTENSIONS: [&str; 10] = [
    "stp", "step", "ste", "igs", "iges", "ige", "sat", "smt", "sab", "smb",
];

/// The mesh files a design cannot take yet.
const MESH_EXTENSIONS: [&str; 3] = ["stl", "obj", "3mf"];

/// The preference that puts sketches into exported files; off unless set.
const EXPORT_SKETCHES: &str = "ExportSketchesEnabled";

/// The SMT version an export writes: the current one.
const SMT_VERSION: i32 = cw_design::export::SMT_CURRENT_VERSION;

fn extension(path: &Path) -> String {
    path.extension()
        .map(|e| e.to_string_lossy().to_ascii_lowercase())
        .unwrap_or_default()
}

fn stem(path: &Path) -> String {
    path.file_stem()
        .map(|s| s.to_string_lossy().into_owned())
        .unwrap_or_default()
}

fn failure(e: &cw_translators::error::TranslatorError) -> AppError {
    AppError::bad_call(e.detail.clone())
}

// ---------------------------------------------------------------------------
// Reading.

/// Whether `path` is a file a translator opens as a design.
#[must_use]
pub fn opens(path: &Path) -> bool {
    BrepFormat::from_path(path).is_some()
}

/// The name of the appearance made for an imported colour; one that lets light through
/// keeps its opacity in the name's four hexadecimal pairs.
fn colour_name(c: Rgba) -> String {
    if c.a == 255 {
        format!("Opaque({},{},{})", c.r, c.g, c.b)
    } else {
        format!("#{:02x}{:02x}{:02x}{:02x}", c.r, c.g, c.b, c.a)
    }
}

/// The component structure of a translated file.
fn model_of(local: &LocalDesign) -> ImportedModel {
    let component = |c: &cw_translators::neutron::DesignComponent| ImportedComponent {
        name: c.name.clone(),
        bodies: c
            .bodies
            .iter()
            .filter_map(|b| match &b.geometry {
                BodyGeometry::Brep(shape) => Some(ImportedBody {
                    name: b.name.clone(),
                    shape: (**shape).clone(),
                    appearance: b.appearance.map(colour_name),
                    visible: b.visible,
                }),
                _ => None,
            })
            .collect(),
        occurrences: c
            .occurrences
            .iter()
            .map(|o| ImportedOccurrence {
                component: o.component,
                transform: o.transform.as_array(),
                visible: o.visible,
            })
            .collect(),
    };
    ImportedModel {
        components: local.components.iter().map(component).collect(),
    }
}

/// What of a translated file a design has no place for.
fn left_out(local: &LocalDesign) -> Vec<String> {
    let count = |of: &dyn Fn(&cw_translators::neutron::DesignComponent) -> usize| {
        local.components.iter().map(of).sum::<usize>()
    };
    let meshes = count(&|c| {
        let brep = |b: &&_| matches!(&(*b as &DesignBody).geometry, BodyGeometry::Brep(_));
        c.bodies.iter().filter(|b| !brep(b)).count()
    });
    let wires = count(&|c| {
        let drawn = |s: &&DesignSketch| !s.curves.is_empty() || !s.points.is_empty();
        c.sketches.iter().filter(drawn).count()
    });
    let mut out = Vec::new();
    for (n, what) in [(meshes, "mesh bodies"), (wires, "sets of loose curves")] {
        if n > 0 {
            out.push(format!("{n} {what}, which a design cannot take yet"));
        }
    }
    out
}

/// Reads a file into a component structure, with a line for each thing the file holds and
/// the structure lacks.
fn read(path: &Path, mode: ImportMode) -> AppResult<(ImportedModel, Vec<String>)> {
    let (local, mut missing) =
        requests::read_brep_file_reported(path, mode, &Preferences::default())
            .map_err(|e| failure(&e))?;
    missing.extend(left_out(&local));
    let mut model = model_of(&local);
    if model.components.iter().all(|c| c.bodies.is_empty()) {
        return Err(AppError::bad_call(match missing.first() {
            Some(why) => format!("no body of the file could be read: {why}"),
            None => "the file holds no solid or surface body".to_owned(),
        }));
    }
    if mode == ImportMode::Import {
        // The inserted component stands for the file, whatever the file calls its top
        // part.
        let file = stem(path);
        if let [top] = model.components[0].occurrences[..]
            && let Some(c) = model.components.get_mut(top.component)
            && c.name.is_empty()
        {
            c.name = file;
        }
    }
    Ok((model, missing))
}

/// The lines of everything that is missing after an import.
fn complete(outcome: &ImportOutcome, mut missing: Vec<String>) -> AppResult<Vec<String>> {
    if outcome.bodies == 0 {
        return Err(AppError::bad_call("no body of the file could be stored"));
    }
    missing.extend(
        outcome
            .failed
            .iter()
            .map(|name| format!("body {name} could not be stored")),
    );
    Ok(missing)
}

/// Reads an exchange file into a new design without history, with a line for each part of
/// the file the design lacks.
///
/// # Errors
/// Code 3 when the file cannot be read or holds no body.
pub fn open_design(
    path: &Path,
    units: DefaultUnitsPreferences,
) -> AppResult<(Design, Vec<String>)> {
    let (model, missing) = read(path, ImportMode::Open)?;
    let options = NewDesignOptions {
        units,
        ..NewDesignOptions::default()
    };
    let (design, outcome) = Design::from_import(options, &model)?;
    Ok((design, complete(&outcome, missing)?))
}

/// Inserts an exchange file into the active component of `design`. Returns a line for each
/// part of the file the design lacks.
///
/// # Errors
/// Code 3 when the file cannot be read or holds no body.
pub fn insert_file(design: &mut Design, path: &Path) -> AppResult<Vec<String>> {
    if MESH_EXTENSIONS.contains(&extension(path).as_str()) {
        return Err(AppError::bad_call("a design cannot hold mesh bodies yet"));
    }
    let (model, missing) = read(path, ImportMode::Import)?;
    complete(&design.insert_import(&model)?, missing)
}

// ---------------------------------------------------------------------------
// Writing.

/// The look of a body: its own appearance, else the design's, else its material's, with
/// the colour as the appearance states it.
fn body_look(design: &Design, body: BodyKey) -> Option<(String, Rgba)> {
    use cw_design::assets::AppearanceOwner;
    let own = design
        .appearance(&AppearanceOwner::Body(body.source(), body.ordinal()))
        .ok()
        .flatten();
    let look = own.or_else(|| design.appearance(&AppearanceOwner::Root).ok().flatten());
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let byte = |c: f32| (c.clamp(0., 1.) * 255.).round() as u8;
    if let Some(name) = &look
        && let Some((rgb, a)) = crate::materials::recipe_color(name)
    {
        let [r, g, b] = rgb.map(|c| byte(cw_render::render::light_color::srgb_encode(c)));
        return Some((name.clone(), Rgba { r, g, b, a }));
    }
    let libraries = crate::materials::libraries();
    let entry = look
        .as_deref()
        .and_then(|name| libraries.appearance(name))
        .or_else(|| {
            let material = libraries.material(&design.body_material(body).ok()?)?;
            let own = material.appearance.as_deref();
            own.and_then(|a| libraries.appearance(a)).or(Some(material))
        })?;
    let [r, g, b] = entry.color.map(byte);
    Some((entry.name.clone(), Rgba::rgb(r, g, b)))
}

/// Collects the translated design of an export without writing it.
struct Collect {
    exporter: DesignExporter,
    design: Option<LocalDesign>,
    /// The number of bodies that are shown.
    shown: usize,
}

impl ExportTranslator for Collect {
    fn writes(&self, _: cw_design::export::ExportFormat) -> bool {
        true
    }

    fn write(&mut self, request: &ExportRequest<'_>) -> DesignResult<Option<ExportWritten>> {
        self.shown = request.bodies.iter().filter(|b| b.is_visible()).count();
        self.design = Some(self.exporter.local_design(request));
        Ok(Some(ExportWritten::default()))
    }
}

fn exporter() -> DesignExporter {
    let mut exporter = DesignExporter::default();
    exporter.body_color = Some(body_look);
    exporter
}

/// What is shown of `geometry`, ready for a writer.
fn shown(design: &Design, geometry: ExportGeometry) -> AppResult<LocalDesign> {
    collect(design, geometry, &Preferences::default())
}

/// A thing picked to be exported.
#[derive(Clone, Debug, PartialEq)]
pub struct Pick {
    /// The body, occurrence or component.
    pub geometry: ExportGeometry,
    /// The occurrence a body was picked under, when the pick says.
    pub under: Option<OccurrencePath>,
}

impl From<ExportGeometry> for Pick {
    fn from(geometry: ExportGeometry) -> Self {
        Self {
            geometry,
            under: None,
        }
    }
}

/// What is shown of everything picked, ready for a writer. One body or component goes out
/// in its own space, one occurrence in the space of its component; several picks go out
/// where the design places them. Each instance of a body goes once.
fn shown_picks(design: &Design, picks: &[Pick]) -> AppResult<LocalDesign> {
    let alone = |pick: &Pick| match &pick.geometry {
        ExportGeometry::Occurrence(o) => Some(o.clone()),
        _ => None,
    };
    let single = if let [one] = picks {
        if matches!(one.geometry, ExportGeometry::Component(_)) {
            return shown(design, one.geometry.clone());
        }
        alone(one)
    } else {
        None
    };
    let single = single.as_ref();
    let whole = ExportGeometry::Component(design.root_component_key());
    let placed = design.body_instances(&whole)?;
    let mut wanted: Vec<(Option<OccurrencePath>, ExportBody)> = Vec::new();
    for pick in picks {
        let found = match &pick.geometry {
            // The body where it was picked, else where it is first seen.
            ExportGeometry::Body(b) => placed
                .iter()
                .find(|(path, p)| {
                    p.body == *b && p.is_visible() && (pick.under.is_none() || *path == pick.under)
                })
                .cloned()
                .into_iter()
                .collect(),
            other => design.body_instances(other)?,
        };
        for (path, b) in found.into_iter().filter(|(_, b)| b.is_visible()) {
            if !wanted.iter().any(|(p, w)| *p == path && w.body == b.body) {
                wanted.push((path, b));
            }
        }
    }
    if wanted.is_empty() {
        return Err(AppError::bad_call("there is no visible body to export"));
    }
    if let [
        Pick {
            geometry: ExportGeometry::Body(b),
            ..
        },
    ] = picks
    {
        return shown(design, ExportGeometry::Body(*b));
    }
    let matrix = |t: &[f64; 16]| {
        cw_math::Matrix4::from_array(t)
            .map_err(|_| AppError::internal("a placement is not a matrix"))
    };
    let (name, back) = match single {
        Some(o) => (
            design.component_name(design.occurrence_component(o.clone())?)?,
            matrix(&design.occurrence_transform2(o.clone())?)?.inverse(),
        ),
        None => ("selection".to_owned(), cw_math::Matrix4::IDENTITY),
    };
    let mut out = LocalDesign::new(name);
    for (path, b) in &wanted {
        let alone = shown(design, ExportGeometry::Body(b.body))?;
        out.length_unit = alone.length_unit;
        let at = alone.body_occurrences(true);
        let at = at
            .first()
            .ok_or_else(|| AppError::bad_call("a selected body has no geometry to export"))?;
        let body = alone.components[at.component].bodies[at.body].clone();
        if single.is_some() && path.as_ref() == single {
            out.root_mut().bodies.push(body);
            continue;
        }
        let part = design.component_name(b.component)?;
        let name = match path {
            Some(p) => design.occurrence_name(p.leaf())?,
            None => part.clone(),
        };
        let mut part = DesignComponent::new(part);
        part.bodies.push(body);
        let component = out.add_component(part);
        out.root_mut().occurrences.push(DesignOccurrence {
            name,
            component,
            transform: back * matrix(&b.transform)?,
            visible: true,
            is_external: false,
        });
    }
    Ok(out)
}

/// What is shown of `geometry`, translated as `prefs` say.
fn collect(
    design: &Design,
    geometry: ExportGeometry,
    prefs: &Preferences,
) -> AppResult<LocalDesign> {
    // STEP options resolve any geometry to the bodies that are shown; the format itself
    // is chosen by the caller.
    let mut options = design.create_step_export_options("export", None)?;
    design.set_export_geometry(&mut options, Some(geometry))?;
    let mut exporter = exporter();
    exporter.preferences = *prefs;
    let mut collect = Collect {
        exporter,
        design: None,
        shown: 0,
    };
    design.execute_export_with(&mut options, &mut [&mut collect])?;
    let local = collect
        .design
        .ok_or_else(|| AppError::bad_call("the selection no longer exists"))?;
    let ready = local
        .body_occurrences(true)
        .iter()
        .filter(|b| b.visible)
        .count();
    if collect.shown == 0 {
        return Err(AppError::bad_call("there is no visible body to export"));
    }
    // A file that silently lacks a body is worse than none.
    if ready < collect.shown {
        return Err(AppError::bad_call(format!(
            "{} of the {} visible bodies have no geometry to export",
            collect.shown - ready,
            collect.shown
        )));
    }
    Ok(local)
}

/// A file type of the Export dialog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ExportType {
    /// The design archive.
    Archive,
    /// 3MF.
    ThreeMf,
    /// IGES.
    Iges,
    /// OBJ.
    Obj,
    /// SAT, always version 7.
    Sat,
    /// SMT, in the current version.
    Smt,
    /// STEP.
    Step,
    /// STL.
    Stl,
    /// USDZ.
    Usd,
}

/// The types in the order the dialog lists them: the archive, then by caption.
pub const EXPORT_TYPES: [ExportType; 9] = [
    ExportType::Archive,
    ExportType::ThreeMf,
    ExportType::Iges,
    ExportType::Obj,
    ExportType::Sat,
    ExportType::Smt,
    ExportType::Step,
    ExportType::Stl,
    ExportType::Usd,
];

impl ExportType {
    const fn caption(self) -> &'static str {
        match self {
            Self::Archive => "Fusion archive",
            Self::ThreeMf => "3MF Files",
            Self::Iges => "IGES Files",
            Self::Obj => "OBJ Files",
            Self::Sat => "SAT Files",
            Self::Smt => "SMT Files",
            Self::Step => "STEP Files",
            Self::Stl => "STL Files",
            Self::Usd => "USD Files",
        }
    }

    /// The accepted extensions, the one added to a bare name first.
    const fn extensions(self) -> &'static [&'static str] {
        match self {
            Self::Archive => &["f3d"],
            Self::ThreeMf => &["3mf"],
            Self::Iges => &["igs", "iges"],
            Self::Obj => &["obj"],
            Self::Sat => &["sat"],
            Self::Smt => &["smt"],
            Self::Step => &["step", "stp"],
            Self::Stl => &["stl"],
            Self::Usd => &["usdz"],
        }
    }

    /// The type a file name's extension stands for.
    #[must_use]
    pub fn of(path: &Path) -> Option<Self> {
        let ext = extension(path);
        EXPORT_TYPES
            .into_iter()
            .find(|t| t.extensions().contains(&ext.as_str()))
    }

    /// `name` with this type's extension, unless it has an accepted one.
    fn named(self, name: &str) -> String {
        if Self::of(Path::new(name)) == Some(self) {
            name.to_owned()
        } else {
            format!("{name}.{}", self.extensions()[0])
        }
    }

    fn label(self) -> String {
        let patterns: Vec<_> = self.extensions().iter().map(|e| format!("*.{e}")).collect();
        format!("{} ({})", self.caption(), patterns.join(" "))
    }
}

/// Writes the shown bodies of a design to an exchange file with the defaults of the
/// Export dialog; the file's top component is called `name`, and sketches go along when
/// `prefs` say so. The archive is not a translated file and is refused here.
///
/// # Errors
/// Code 3 when nothing is shown, the type is not known, or writing fails.
pub fn export_design(
    design: &Design,
    name: &str,
    path: &Path,
    prefs: &Preferences,
) -> AppResult<Vec<PathBuf>> {
    let kind = ExportType::of(path)
        .ok_or_else(|| AppError::bad_call("the file type is not one a design exports to"))?;
    let whole = ExportGeometry::Component(design.root_component_key());
    let mut local = collect(design, whole, prefs)?;
    name.clone_into(&mut local.name);
    name.clone_into(&mut local.root_mut().name);
    let mesh = |format, options: MeshExportOptions| {
        requests::export_mesh(&local, path, format, Some(&options), prefs)
    };
    let one = |r: cw_translators::error::Result<()>| r.map(|()| vec![path.to_path_buf()]);
    let written = match kind {
        ExportType::Archive => {
            return Err(AppError::bad_call("an archive is saved, not translated"));
        }
        ExportType::Step => one(requests::export_step(
            &local,
            path,
            Some(&StepSaveOptions::default()),
            prefs,
        )),
        ExportType::Iges => one(requests::export_iges(&local, path, prefs)),
        ExportType::Sat => one(requests::export_sat(
            &local,
            path,
            Some(&SatSaveOptions::default()),
            prefs,
        )),
        ExportType::Smt => one(requests::export_sat(
            &local,
            path,
            Some(&SatSaveOptions {
                version: SMT_VERSION,
                ..SatSaveOptions::default()
            }),
            prefs,
        )),
        ExportType::Usd => one(requests::export_usd(&local, path, false, prefs)),
        ExportType::Stl => mesh(
            MeshFormat::Stl,
            MeshExportOptions::Stl(StlSaveOptions::default()),
        ),
        ExportType::Obj => mesh(
            MeshFormat::Obj,
            MeshExportOptions::Obj(ObjSaveOptions::default()),
        ),
        ExportType::ThreeMf => mesh(
            MeshFormat::ThreeMf,
            MeshExportOptions::ThreeMf(C3mfSaveOptions::default()),
        ),
    };
    written.map_err(|e| failure(&e))
}

/// The file formats of the Save As Mesh dialog, in its order.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MeshType {
    /// 3MF, which carries its own unit.
    #[default]
    ThreeMf,
    /// Binary STL.
    StlBinary,
    /// Text STL.
    StlAscii,
    /// OBJ.
    Obj,
}

const MESH_TYPES: [(MeshType, &str); 4] = [
    (MeshType::ThreeMf, "3MF"),
    (MeshType::StlBinary, "STL (Binary)"),
    (MeshType::StlAscii, "STL (ASCII)"),
    (MeshType::Obj, "OBJ"),
];

impl MeshType {
    const fn extension(self) -> &'static str {
        match self {
            Self::ThreeMf => "3mf",
            Self::StlBinary | Self::StlAscii => "stl",
            Self::Obj => "obj",
        }
    }
}

/// The units a mesh is written in.
const MESH_UNITS: [(DistanceUnits, &str); 5] = [
    (DistanceUnits::Millimeter, "Millimeter"),
    (DistanceUnits::Centimeter, "Centimeter"),
    (DistanceUnits::Meter, "Meter"),
    (DistanceUnits::Inch, "Inch"),
    (DistanceUnits::Foot, "Foot"),
];

const REFINEMENTS: [(MeshRefinement, &str); 4] = [
    (MeshRefinement::High, "High"),
    (MeshRefinement::Medium, "Medium"),
    (MeshRefinement::Low, "Low"),
    (MeshRefinement::Custom, "Custom"),
];

/// What the mesh dialog prepares a mesh for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Preparation {
    /// Additive setups in the Manufacture workspace.
    Manufacture,
    /// A file.
    #[default]
    Export,
    /// A print application, which gets the file.
    Print,
}

const PREPARATIONS: [(Preparation, &str); 3] = [
    (Preparation::Manufacture, "Manufacturing"),
    (Preparation::Export, "Export"),
    (Preparation::Print, "Print Utility"),
];

/// The settings of the Save As Mesh dialog.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeshSettings {
    /// The file format.
    pub format: MeshType,
    /// The unit one step of the file's numbers stands for.
    pub unit: DistanceUnits,
    /// Every body in a file of its own (not for a print application).
    pub file_per_body: bool,
    /// What the mesh is for.
    pub preparation: Preparation,
    /// The preset the tolerances come from.
    pub refinement: MeshRefinement,
    /// Surface deviation (cm).
    pub surface: f64,
    /// Normal deviation (degrees).
    pub normal: f64,
    /// Longest edge (cm).
    pub edge: f64,
    /// Aspect ratio.
    pub aspect: f64,
}

impl MeshSettings {
    /// The dialog's first settings for bodies whose smallest and largest diagonals (cm)
    /// are `sizes`, in a design that shows `unit`.
    #[must_use]
    pub fn new(unit: DistanceUnits, sizes: (f64, f64)) -> Self {
        let mut s = Self {
            format: MeshType::default(),
            unit: MESH_UNITS
                .iter()
                .find(|(u, _)| *u == unit)
                .map_or(DistanceUnits::Millimeter, |(u, _)| *u),
            file_per_body: false,
            preparation: Preparation::Export,
            refinement: MeshRefinement::Medium,
            surface: 0.,
            normal: 15.,
            edge: 0.,
            aspect: PRESET_ASPECT_RATIO,
        };
        s.refine(MeshRefinement::Medium, sizes);
        s
    }

    /// Chooses a preset; Custom keeps the tolerances.
    pub fn refine(&mut self, refinement: MeshRefinement, (small, large): (f64, f64)) {
        self.refinement = refinement;
        let (level, normal) = match refinement {
            MeshRefinement::High => (35., 10.),
            MeshRefinement::Medium => (60., 15.),
            MeshRefinement::Low => (80., 30.),
            MeshRefinement::Custom => return,
        };
        self.surface = surface_deviation_for(small, large, level);
        self.edge = edge_length_for(small, large, 100.);
        self.normal = normal;
        self.aspect = PRESET_ASPECT_RATIO;
    }

    /// Prepares for a print application: binary STL in millimetres, which every one takes.
    fn prepare(&mut self, preparation: Preparation) {
        self.preparation = preparation;
        if preparation == Preparation::Print {
            self.format = MeshType::StlBinary;
            self.unit = DistanceUnits::Millimeter;
        }
    }

    fn save_options(&self) -> (MeshFormat, MeshExportOptions) {
        let printing = self.preparation == Preparation::Print;
        let mesh = MeshSaveOptions {
            want_one_file_per_instance: self.file_per_body && !printing,
            print_3d_op: i32::from(printing),
            want_asm_tessellation: true,
            want_user_unit: true,
            user_unit: user_unit_code(self.unit).unwrap_or(0),
            surface_tolerance: self.surface,
            normal_tolerance: self.normal,
            max_edge_length: self.edge,
            grid_aspect_ratio: self.aspect,
            producer_surface_tolerance: self.surface * PRODUCER_TOLERANCE_SCALE,
            output_tspline_as_mesh: false,
            ..MeshSaveOptions::default()
        };
        match self.format {
            MeshType::ThreeMf => (
                MeshFormat::ThreeMf,
                MeshExportOptions::ThreeMf(C3mfSaveOptions {
                    mesh,
                    recalc_tessellation_in_export_request: false,
                }),
            ),
            MeshType::StlBinary | MeshType::StlAscii => (
                MeshFormat::Stl,
                MeshExportOptions::Stl(StlSaveOptions {
                    use_default_stl_options: false,
                    want_binary: self.format == MeshType::StlBinary,
                    mesh,
                }),
            ),
            MeshType::Obj => (
                MeshFormat::Obj,
                MeshExportOptions::Obj(ObjSaveOptions {
                    mesh: MeshSaveOptions {
                        want_convert_materials_to_color: true,
                        ..mesh
                    },
                }),
            ),
        }
    }
}

/// Writes the shown bodies of the picked components and bodies as a mesh file, or as one
/// file for each body beside `path`. Returns the files.
///
/// # Errors
/// Code 3 when nothing is shown or writing fails.
pub fn save_mesh(
    design: &Design,
    picks: &[Pick],
    settings: &MeshSettings,
    path: &Path,
) -> AppResult<Vec<PathBuf>> {
    let local = shown_picks(design, picks)?;
    let (format, options) = settings.save_options();
    requests::export_mesh(
        &local,
        path,
        format,
        Some(&options),
        &Preferences::default(),
    )
    .map_err(|e| failure(&e))
}

/// Writes a mesh to a new folder for temporary files and starts `application` on it.
/// Returns the file.
///
/// # Errors
/// As [`save_mesh`]; code 3 when the application cannot be started.
fn print_mesh(
    design: &Design,
    picks: &[Pick],
    settings: &MeshSettings,
    name: &str,
    application: &Path,
) -> AppResult<PathBuf> {
    let io = |e: std::io::Error| AppError::bad_call(format!("the mesh cannot be sent: {e}"));
    // The application reads the file in its own time, so the folder stays.
    let folder = tempfile::Builder::new()
        .prefix("print-")
        .tempdir()
        .map_err(io)?
        .keep();
    let path = folder.join(format!("{name}.{}", settings.format.extension()));
    save_mesh(design, picks, settings, &path)?;
    let mut started = std::process::Command::new(application)
        .arg(&path)
        .stdin(std::process::Stdio::null())
        .spawn()
        .map_err(|e| AppError::bad_call(format!("{} cannot start: {e}", application.display())))?;
    std::thread::spawn(move || started.wait());
    Ok(path)
}

/// The settings of the Save as DXF dialog.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DxfSettings {
    /// The unit written.
    pub unit: DistanceUnits,
    /// Write the points the user placed.
    pub points: bool,
    /// Write projected geometry.
    pub projected: bool,
    /// Write construction geometry.
    pub construction: bool,
}

/// The units a DXF file can be written in, in the dialog's order.
const DXF_UNITS: [(DistanceUnits, &str); 10] = [
    (DistanceUnits::Millimeter, "Millimeter"),
    (DistanceUnits::Centimeter, "Centimeter"),
    (DistanceUnits::Meter, "Meter"),
    (DistanceUnits::Inch, "Inch"),
    (DistanceUnits::Foot, "Foot"),
    (DistanceUnits::Yard, "Yard"),
    (DistanceUnits::Micron, "Micron"),
    (DistanceUnits::Hectometer, "Hectometer"),
    (DistanceUnits::Mile, "Mile"),
    (DistanceUnits::Mil, "Mil"),
];

impl DxfSettings {
    /// The dialog's first settings for a sketch that shows `display` in a design that shows
    /// `unit`: what is shown is written, in that unit, or in millimetres when DXF has no
    /// such unit.
    #[must_use]
    pub fn new(unit: DistanceUnits, display: SketchDisplay) -> Self {
        Self {
            unit: DXF_UNITS
                .iter()
                .find(|(u, _)| *u == unit)
                .map_or(DistanceUnits::Millimeter, |(u, _)| *u),
            points: display.points,
            projected: display.projected,
            construction: display.construction,
        }
    }
}

/// Writes a sketch to a DXF file.
///
/// # Errors
/// Code 3 for a stale sketch or when writing fails.
pub fn save_dxf(
    design: &Design,
    sketch: EntryKey,
    settings: &DxfSettings,
    path: &Path,
) -> AppResult<()> {
    let name = path.to_string_lossy();
    let mut options = design.create_dxf_sketch_export_options(&name, Some(sketch))?;
    options.dxf_sketch = Some(cw_design::export::DxfSketchSettings {
        units: settings.unit,
        is_construction_exported: settings.construction,
        is_points_exported: settings.points,
        is_projected_geometry_exported: settings.projected,
    });
    if design.execute_export_with(&mut options, &mut [&mut exporter()])? {
        Ok(())
    } else {
        Err(DesignError::bad_call("the sketch could not be exported").into())
    }
}

// ---------------------------------------------------------------------------
// The dialogs.

/// The Export dialog.
#[derive(Clone, Debug)]
pub(crate) struct ExportForm {
    document: DocId,
    name: String,
    kind: ExportType,
    folder: PathBuf,
}

/// The Save As Mesh dialog.
#[derive(Clone, Debug)]
pub(crate) struct MeshForm {
    document: DocId,
    picks: Vec<Pick>,
    name: String,
    bodies: usize,
    sizes: (f64, f64),
    settings: MeshSettings,
    /// The print application.
    application: String,
}

/// The Save as DXF dialog.
#[derive(Clone, Debug)]
pub(crate) struct DxfForm {
    document: DocId,
    sketch: EntryKey,
    name: String,
    settings: DxfSettings,
}

/// A write that is ready to go.
#[derive(Clone, Debug)]
enum Write {
    Export(ExportForm, PathBuf),
    Mesh(MeshForm, PathBuf),
    Dxf(DxfForm, PathBuf),
}

impl Write {
    const fn document(&self) -> DocId {
        match self {
            Self::Export(f, _) => f.document,
            Self::Mesh(f, _) => f.document,
            Self::Dxf(f, _) => f.document,
        }
    }

    /// Every file the write may make or replace.
    fn files(&self, design: &Design) -> Vec<PathBuf> {
        match self {
            Self::Export(f, path) => {
                let mut files = vec![path.clone()];
                if f.kind == ExportType::Obj {
                    files.push(cw_translators::formats::obj::mtl_path(path));
                }
                files
            }
            // What cannot be exported writes nothing, and the export itself says why.
            Self::Mesh(f, path) => shown_picks(design, &f.picks)
                .map(|local| requests::mesh_files(&local, path, &f.settings.save_options().1))
                .unwrap_or_default(),
            Self::Dxf(_, path) => vec![path.clone()],
        }
    }
}

/// A write that waits until the user lets it replace files.
#[derive(Clone, Debug)]
struct Replace {
    /// The files that are in the way.
    files: Vec<PathBuf>,
    /// The files the user already agreed to replace.
    allowed: Vec<PathBuf>,
    write: Write,
}

/// The open dialog and what the dialogs remember between uses.
#[derive(Debug, Default)]
pub(crate) struct Exchange {
    export: Option<ExportForm>,
    mesh: Option<MeshForm>,
    dxf: Option<DxfForm>,
    replace: Option<Replace>,
    /// What an imported file held and the design lacks, while the user is told.
    missing: Vec<String>,
    /// Whether the text command's switch for sketches has been set from the preferences.
    sketches_read: bool,
    /// The design whose history is about to be deleted, while the user is asked.
    drop_history: Option<DocId>,
    pub(crate) versions: Option<crate::versions::VersionList>,
    folder: Option<PathBuf>,
    export_type: Option<ExportType>,
    mesh_type: MeshType,
    application: String,
}

/// A name a file can have.
fn file_name(name: &str) -> String {
    name.replace(['/', '\\', '<', '>', ':', '"', '|', '?', '*'], "_")
}

/// The file names of `files`, for a message.
fn names(files: &[PathBuf]) -> String {
    let names: Vec<_> = files
        .iter()
        .map(|f| f.file_name().unwrap_or_default().to_string_lossy())
        .collect();
    let verb = if files.len() == 1 { "is" } else { "are" };
    format!("{} {verb}", names.join(", "))
}

/// `path` with the extension `ext`, and whether it had it already.
fn with_extension(mut path: PathBuf, ext: &str) -> (PathBuf, bool) {
    let had = extension(&path) == ext;
    if !had {
        path.as_mut_os_string().push(format!(".{ext}"));
    }
    (path, had)
}

/// Runs a dialog window at the canvas corner; returns whether OK or Cancel was chosen.
fn window(
    ctx: &egui::Context,
    canvas: egui::Rect,
    id: &str,
    title: &str,
    valid: bool,
    accept: &str,
    contents: impl FnOnce(&mut egui::Ui),
) -> Option<bool> {
    if ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        return Some(false);
    }
    let mut answer = None;
    egui::Window::new(egui::RichText::new(title).size(11.))
        .id(egui::Id::unique(id))
        .collapsible(false)
        .resizable(false)
        .fixed_pos(egui::pos2(canvas.right() - 344., canvas.top() + 4.))
        .default_width(340.)
        .show(ctx, |ui| {
            contents(ui);
            ui.horizontal(|ui| {
                if ui.add_enabled(valid, egui::Button::new(accept)).clicked() {
                    answer = Some(true);
                }
                if ui.button("Cancel").clicked() {
                    answer = Some(false);
                }
            });
        });
    answer
}

fn combo<T: Copy + PartialEq>(
    ui: &mut egui::Ui,
    id: &str,
    enabled: bool,
    value: &mut T,
    items: &[(T, &str)],
) {
    let text = items
        .iter()
        .find(|(v, _)| v == value)
        .map_or("", |(_, t)| *t);
    ui.add_enabled_ui(enabled, |ui| {
        egui::ComboBox::from_id_salt(id)
            .selected_text(text)
            .show_ui(ui, |ui| {
                for (v, t) in items {
                    ui.selectable_value(value, *v, *t);
                }
            });
    });
}

impl Shell {
    /// Runs one of this module's commands; returns whether `id` is one. With a path
    /// argument no dialog is shown.
    pub(crate) fn run_exchange(&mut self, id: &str, argument: &str) -> bool {
        match id {
            INSERT => self.insert_local(argument),
            SAVE_MESH => self.save_mesh_command(argument, Preparation::Export),
            PRINT => self.save_mesh_command(argument, Preparation::Print),
            SAVE_DXF => self.save_dxf_command(argument),
            CAPTURE_HISTORY => self.set_history(true),
            DROP_HISTORY => {
                let active = self.app.documents.active();
                self.exchange.drop_history = active
                    .filter(|d| d.design().design_type() == DesignType::Parametric)
                    .map(OpenDocument::id);
            }
            _ => return self.run_versions(id),
        }
        true
    }

    /// Starts or deletes the active design's timeline.
    fn set_history(&mut self, on: bool) {
        if self.in_drawing() || self.in_electronics() {
            return;
        }
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let wanted = if on {
            DesignType::Parametric
        } else {
            DesignType::Direct
        };
        let r = doc.design_mut().set_design_type(wanted);
        self.report_result("Design history", r.map_err(Into::into));
    }

    fn drop_history_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(id) = self.exchange.drop_history.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(id) {
            return;
        }
        let title = "DELETE DESIGN HISTORY";
        let answer = window(ctx, canvas, DROP_HISTORY, title, true, "Delete", |ui| {
            ui.label(
                "The timeline and every feature in it are deleted for good. The bodies stay \
                 as they are.",
            );
        });
        match answer {
            None => self.exchange.drop_history = Some(id),
            Some(true) => self.set_history(false),
            Some(false) => {}
        }
    }

    fn insert_local(&mut self, argument: &str) {
        if self.in_drawing() || self.in_electronics() {
            "Insert Local needs a design".clone_into(&mut self.status);
            return;
        }
        let files = if argument.is_empty() {
            let mut dialog = rfd::FileDialog::new()
                .set_title("Insert Local")
                .add_filter("All Supported Files", &OPEN_EXTENSIONS);
            if let Some(folder) = &self.exchange.folder {
                dialog = dialog.set_directory(folder);
            }
            dialog.pick_files().unwrap_or_default()
        } else {
            vec![PathBuf::from(argument)]
        };
        let Some(doc) = self.app.documents.active_mut() else {
            return;
        };
        let mut done = 0;
        let mut failed = Vec::new();
        let mut missing = Vec::new();
        for file in &files {
            let name = file.file_name().unwrap_or_default().to_string_lossy();
            match insert_file(doc.design_mut(), file) {
                Ok(lines) => {
                    done += 1;
                    missing.extend(lines.into_iter().map(|l| format!("{name}: {l}")));
                }
                Err(e) => failed.push(format!("{name} ({})", e.message())),
            }
        }
        if let Some(folder) = files.first().and_then(|f| f.parent()) {
            self.exchange.folder = Some(folder.to_path_buf());
        }
        self.app.documents.missing = missing;
        if done > 0 {
            self.fit();
        }
        if !failed.is_empty() {
            self.tell_missing();
            self.status = format!("These files could not be inserted: {}", failed.join(", "));
        } else if done > 0 {
            self.status = format!(
                "Inserted {done} {}",
                if done == 1 { "file" } else { "files" }
            );
            self.tell_missing();
        }
    }

    /// Tells the user what the file just opened or inserted holds and the design lacks.
    pub(crate) fn tell_missing(&mut self) {
        let missing = std::mem::take(&mut self.app.documents.missing);
        if missing.is_empty() {
            return;
        }
        self.status = format!(
            "The file was read in part; {} missing: {}",
            if missing.len() == 1 {
                "1 thing is"
            } else {
                "some things are"
            },
            missing.join("; ")
        );
        self.exchange.missing = missing;
    }

    fn missing_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        if self.exchange.missing.is_empty() {
            return;
        }
        let mut close = ctx.input(|i| i.key_pressed(egui::Key::Escape));
        egui::Window::new("The file was read in part")
            .id(egui::Id::unique("exchange-missing"))
            .collapsible(false)
            .pivot(egui::Align2::CENTER_CENTER)
            .default_pos(canvas.center())
            .show(ctx, |ui| {
                ui.label("The design lacks these parts of the file:");
                egui::ScrollArea::vertical()
                    .max_height(240.)
                    .show(ui, |ui| {
                        for line in &self.exchange.missing {
                            ui.label(line);
                        }
                    });
                close |= ui.button("Close").clicked();
            });
        if close {
            self.exchange.missing.clear();
        }
    }

    /// Whether exported files carry sketches. The text command sets it, and the
    /// preferences keep it.
    fn export_sketches(&mut self) -> bool {
        let pages = &mut self.app.preferences.pages;
        let kept = pages
            .get(EXPORT_SKETCHES)
            .and_then(serde_json::Value::as_bool)
            .unwrap_or(false);
        let Some(services) = &self.services else {
            return kept;
        };
        if !self.exchange.sketches_read {
            self.exchange.sketches_read = true;
            services.export_sketches.set(kept);
        }
        let now = services.export_sketches.get();
        if now != kept {
            pages.insert(EXPORT_SKETCHES.to_owned(), now.into());
        }
        now
    }

    /// Runs a write, asking first when it would replace files. `allowed` are the files the
    /// user already agreed to replace.
    fn write(&mut self, write: Write, allowed: Vec<PathBuf>) {
        let Some(doc) = self.app.documents.get(write.document()) else {
            return;
        };
        let mut files = write.files(doc.design());
        files.retain(|f| !allowed.contains(f) && f.exists());
        if files.is_empty() {
            files = self.perform(&write, &allowed);
        }
        if !files.is_empty() {
            self.exchange.replace = Some(Replace {
                files,
                allowed,
                write,
            });
        }
    }

    /// Runs a write a script gave the path of: the file `path` names may be replaced, any
    /// other that is in the way, the same name with an ending among them, stops the write.
    fn write_named(&mut self, write: Write, path: &Path) {
        let Some(doc) = self.app.documents.get(write.document()) else {
            return;
        };
        let mut files = write.files(doc.design());
        files.retain(|f| f != path && f.exists());
        if files.is_empty() {
            files = self.perform(&write, &[path.to_path_buf()]);
        }
        if !files.is_empty() {
            self.status = format!("Nothing was exported: {} already there", names(&files));
        }
    }

    /// The user agreed to replace the files listed. The targets are worked out again: one
    /// that has appeared since was not on the list and is asked about in turn.
    fn replace(&mut self, ask: Replace) {
        let mut allowed = ask.allowed;
        allowed.extend(ask.files);
        self.write(ask.write, allowed);
    }

    /// Writes the files beside their targets and puts them in place when they are whole.
    /// Returns the files that are in the way and not in `allowed`, one that appeared while
    /// the export was at work among them; then nothing is replaced.
    fn perform(&mut self, write: &Write, allowed: &[PathBuf]) -> Vec<PathBuf> {
        let (label, path) = match write {
            Write::Export(_, path) => ("Export", path),
            Write::Mesh(_, path) => ("Save As Mesh", path),
            Write::Dxf(_, path) => ("Save as DXF", path),
        };
        let r = match place(path, Allowed::Only(allowed), |p| self.make(write, p)) {
            Ok(((), files)) => Ok(files),
            Err(PlaceError::InTheWay(files)) => return files,
            Err(PlaceError::Write(e)) => Err(e),
            Err(e) => Err(AppError::bad_call(e.to_string())),
        };
        if let Some(files) = self.report_result(label, r) {
            self.status = match (write, &files[..]) {
                (Write::Mesh(..), many) if many.len() != 1 => {
                    format!("Exported {} files", many.len())
                }
                _ => format!("Exported {}", files.first().unwrap_or(path).display()),
            };
        }
        Vec::new()
    }

    /// Makes the files of a write at `path`.
    fn make(&mut self, write: &Write, path: &Path) -> AppResult<()> {
        match write {
            Write::Export(form, _) => self.export_to(form.document, path),
            Write::Mesh(form, _) => {
                let doc = self.open_document(form.document)?;
                save_mesh(doc.design(), &form.picks, &form.settings, path).map(drop)
            }
            Write::Dxf(form, _) => {
                let doc = self.open_document(form.document)?;
                save_dxf(doc.design(), form.sketch, &form.settings, path)
            }
        }
    }

    fn open_document(&self, id: DocId) -> AppResult<&crate::documents::OpenDocument> {
        self.app
            .documents
            .get(id)
            .ok_or_else(|| AppError::deleted("the document is closed"))
    }

    /// The path a script gave a write, or nothing, with the reason in the status, when it
    /// names no file: it ends in a separator, is a folder, or holds a name no file has.
    fn scripted_path(&mut self, argument: &str) -> Option<PathBuf> {
        let path = PathBuf::from(argument);
        if cw_design::export::is_valid_filename(argument)
            && path.file_name().is_some()
            && !path.is_dir()
        {
            return Some(path);
        }
        self.status = format!("Nothing was exported: {argument} does not name a file");
        None
    }

    fn replace_window(&mut self, ctx: &egui::Context, canvas: egui::Rect, ask: Replace) {
        let title = "REPLACE FILES";
        let answer = window(
            ctx,
            canvas,
            "exchange-replace",
            title,
            true,
            "Replace",
            |ui| {
                ui.label("These files are already there:");
                egui::ScrollArea::vertical()
                    .max_height(240.)
                    .show(ui, |ui| {
                        for file in &ask.files {
                            ui.label(file.to_string_lossy());
                        }
                    });
            },
        );
        match answer {
            None => self.exchange.replace = Some(ask),
            Some(true) => self.replace(ask),
            // Back to the dialog the write came from.
            Some(false) => match ask.write {
                Write::Export(form, _) => self.exchange.export = Some(form),
                Write::Mesh(form, _) => self.exchange.mesh = Some(form),
                Write::Dxf(form, _) => self.exchange.dxf = Some(form),
            },
        }
    }

    /// File → Export: with a path the design is written there, otherwise the dialog opens.
    pub(crate) fn export_command(&mut self, argument: &str) {
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let folder = self
            .exchange
            .folder
            .clone()
            .or_else(|| doc.path().and_then(Path::parent).map(Path::to_path_buf))
            .or_else(|| self.data_folder.clone())
            .or_else(std::env::home_dir)
            .unwrap_or_default();
        let mut form = ExportForm {
            document: doc.id(),
            name: file_name(doc.name()),
            kind: self.exchange.export_type.unwrap_or(ExportType::Archive),
            folder,
        };
        if argument.is_empty() {
            self.exchange.export = Some(form);
            return;
        }
        let Some(path) = self.scripted_path(argument) else {
            return;
        };
        form.kind = ExportType::of(&path).unwrap_or(form.kind);
        self.write_named(Write::Export(form, path.clone()), &path);
    }

    fn export_to(&mut self, id: DocId, path: &Path) -> AppResult<()> {
        let prefs = Preferences {
            export_sketches_enabled: self.export_sketches(),
            ..Preferences::default()
        };
        if ExportType::of(path) == Some(ExportType::Archive) {
            return self.app.save_as(id, path, "").map(|_| ());
        }
        let doc = self.open_document(id)?;
        let unnamed = doc.name() == crate::documents::DEFAULT_DOCUMENT_NAME;
        let name = if unnamed { "(Unsaved)" } else { doc.name() };
        export_design(doc.design(), name, path, &prefs).map(|_| ())
    }

    /// What Save As Mesh and 3D Print write: every picked body and component, else the
    /// whole design.
    fn mesh_picks(&self) -> Option<(Vec<Pick>, String)> {
        let doc = self.app.documents.active()?;
        let design = doc.design();
        let mut picks: Vec<Pick> = Vec::new();
        let entities = crate::shell::BrowserEntities::new(design);
        for node in self.selected_nodes() {
            let found: Vec<Pick> = match node.kind {
                NodeKind::Body(b) => {
                    let rows: Vec<Pick> = entities
                        .resolve(&node.kind)
                        .iter()
                        .flat_map(|e| doc.selection.rows_of(e))
                        .map(|path| Pick {
                            geometry: ExportGeometry::Body(b),
                            under: Some(path.clone()),
                        })
                        .collect();
                    if rows.is_empty() {
                        vec![ExportGeometry::Body(b).into()]
                    } else {
                        rows
                    }
                }
                NodeKind::Occurrence(o) => vec![ExportGeometry::Occurrence(o).into()],
                NodeKind::Document(_) => {
                    picks.clear();
                    break;
                }
                _ => continue,
            };
            // A body of a component placed twice stands in the browser twice.
            for pick in found {
                if !picks.contains(&pick) {
                    picks.push(pick);
                }
            }
        }
        let name = match &picks[..] {
            [one] => match &one.geometry {
                ExportGeometry::Body(b) => design.body_name(*b).ok()?,
                ExportGeometry::Occurrence(o) => {
                    let component = design.occurrence_component(o).ok()?;
                    design.component_name(component).ok()?
                }
                _ => doc.name().to_owned(),
            },
            _ => doc.name().to_owned(),
        };
        if picks.is_empty() {
            picks.push(ExportGeometry::Component(design.root_component_key()).into());
        }
        Some((picks, name))
    }

    fn save_mesh_command(&mut self, argument: &str, preparation: Preparation) {
        if self.in_drawing() || self.in_electronics() {
            return;
        }
        let Some((picks, name)) = self.mesh_picks() else {
            return;
        };
        let Some(doc) = self.app.documents.active() else {
            return;
        };
        let document = doc.id();
        let local = shown_picks(doc.design(), &picks);
        let unit = doc.design().distance_display_units();
        let Some(local) = self.report_result("Save As Mesh", local) else {
            return;
        };
        let sizes = requests::body_size_range(&local).unwrap_or((1., 1.));
        let mut settings = MeshSettings::new(unit, sizes);
        settings.format = self.exchange.mesh_type;
        settings.prepare(preparation);
        let form = MeshForm {
            document,
            picks,
            name: file_name(&name),
            bodies: local.body_occurrences(true).len(),
            sizes,
            settings,
            application: self.exchange.application.clone(),
        };
        if argument.is_empty() {
            self.exchange.mesh = Some(form);
            return;
        }
        let Some(path) = self.scripted_path(argument) else {
            return;
        };
        let mut form = form;
        form.settings.preparation = Preparation::Export;
        form.settings.format = match extension(&path).as_str() {
            "stl" => MeshType::StlBinary,
            "obj" => MeshType::Obj,
            _ => MeshType::ThreeMf,
        };
        self.write_named(Write::Mesh(form, path.clone()), &path);
    }

    /// Sends the mesh to the print application the dialog names.
    fn send_mesh(&mut self, form: &MeshForm) {
        let Some(doc) = self.app.documents.get(form.document) else {
            return;
        };
        let application = Path::new(&form.application);
        let sent = print_mesh(
            doc.design(),
            &form.picks,
            &form.settings,
            &form.name,
            application,
        );
        if self.report_result("3D Print", sent).is_some() {
            self.status = format!("Sent {} to {}", form.name, stem(application));
        }
    }

    fn save_dxf_command(&mut self, argument: &str) {
        let picked = self
            .selected_nodes()
            .into_iter()
            .find_map(|n| match n.kind {
                NodeKind::Sketch(s) => Some(s),
                _ => None,
            })
            .or_else(|| self.sketch.as_ref().map(|s| s.sketch));
        let Some((sketch, doc)) = picked.zip(self.app.documents.active()) else {
            "Save as DXF: select a sketch".clone_into(&mut self.status);
            return;
        };
        let form = DxfForm {
            document: doc.id(),
            sketch,
            name: doc.design().entry_name(sketch).unwrap_or_default(),
            settings: DxfSettings::new(
                doc.design().distance_display_units(),
                doc.design()
                    .sketch_display(sketch)
                    .unwrap_or(SketchDisplay {
                        points: true,
                        projected: true,
                        construction: true,
                    }),
            ),
        };
        if argument.is_empty() {
            self.exchange.dxf = Some(form);
        } else {
            // The file is written with the ending, so that is the file to look for.
            let Some(typed) = self.scripted_path(argument) else {
                return;
            };
            let (path, _) = with_extension(typed.clone(), "dxf");
            self.write_named(Write::Dxf(form, path), &typed);
        }
    }

    /// Asks where a file of the given type goes, starting from the last folder used. The
    /// answer says whether the file is the very one the picker returned, which it asked
    /// about when it exists, and not one with the extension added since.
    fn pick_target(
        &mut self,
        title: &str,
        filter: &str,
        ext: &str,
        name: &str,
    ) -> Option<(PathBuf, bool)> {
        let mut dialog = rfd::FileDialog::new()
            .set_title(title)
            .add_filter(filter, &[ext])
            .set_file_name(format!("{}.{ext}", file_name(name)));
        if let Some(folder) = &self.exchange.folder {
            dialog = dialog.set_directory(folder);
        }
        let (path, picked) = with_extension(dialog.save_file()?, ext);
        self.exchange.folder = path.parent().map(Path::to_path_buf);
        Some((path, picked))
    }

    /// Draws whichever of the dialogs is open.
    pub(crate) fn exchange_windows(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        self.versions_window(ctx, canvas);
        self.drop_history_window(ctx, canvas);
        self.export_sketches();
        self.tell_missing();
        self.missing_window(ctx, canvas);
        let active = self.app.documents.active_id();
        if let Some(ask) = self
            .exchange
            .replace
            .take()
            .filter(|r| Some(r.write.document()) == active)
        {
            self.replace_window(ctx, canvas, ask);
            return;
        }
        if let Some(form) = self
            .exchange
            .export
            .take()
            .filter(|f| Some(f.document) == active)
        {
            self.export_window(ctx, canvas, form);
        }
        if let Some(form) = self
            .exchange
            .mesh
            .take()
            .filter(|f| Some(f.document) == active)
        {
            self.mesh_window(ctx, canvas, form);
        }
        if let Some(form) = self
            .exchange
            .dxf
            .take()
            .filter(|f| Some(f.document) == active)
        {
            self.dxf_window(ctx, canvas, form);
        }
    }

    fn export_window(&mut self, ctx: &egui::Context, canvas: egui::Rect, mut form: ExportForm) {
        let types: Vec<(ExportType, String)> =
            EXPORT_TYPES.iter().map(|t| (*t, t.label())).collect();
        let items: Vec<(ExportType, &str)> = types.iter().map(|(t, l)| (*t, l.as_str())).collect();
        let valid = cw_design::export::is_valid_filename(&form.name) && form.folder.is_dir();
        let mut browse = false;
        let id = "ExportCommand";
        let answer = window(ctx, canvas, id, "EXPORT", valid, "Export", |ui| {
            egui::Grid::new("export-form")
                .num_columns(2)
                .spacing([12., 6.])
                .show(ui, |ui| {
                    ui.label("Name");
                    ui.text_edit_singleline(&mut form.name);
                    ui.end_row();
                    ui.label("Type");
                    combo(ui, "export-type", true, &mut form.kind, &items);
                    ui.end_row();
                    ui.label("Location");
                    ui.horizontal(|ui| {
                        browse = ui.button("...").clicked();
                        ui.add(egui::Label::new(form.folder.to_string_lossy()).truncate());
                    });
                    ui.end_row();
                });
        });
        if browse
            && let Some(folder) = rfd::FileDialog::new()
                .set_title("Export")
                .set_directory(&form.folder)
                .pick_folder()
        {
            form.folder = folder;
        }
        match answer {
            None => self.exchange.export = Some(form),
            Some(false) => {}
            Some(true) => {
                let path = form.folder.join(form.kind.named(&form.name));
                self.exchange.folder = Some(form.folder.clone());
                self.exchange.export_type = Some(form.kind);
                self.write(Write::Export(form, path), Vec::new());
            }
        }
    }

    fn mesh_window(&mut self, ctx: &egui::Context, canvas: egui::Rect, mut form: MeshForm) {
        let unit = form.settings.unit;
        let per = cw_translators::design_export::centimeters_per(unit);
        let s = form.settings;
        let printing = s.preparation == Preparation::Print;
        let valid = (s.surface >= 0. && s.normal > 0. && s.edge > 0. && s.aspect > 0.)
            && (!printing || !form.application.is_empty());
        let bodies = form.bodies;
        let mut browse = false;
        let title = if printing { "3D PRINT" } else { "SAVE AS MESH" };
        let answer = window(ctx, canvas, SAVE_MESH, title, valid, "OK", |ui| {
            let s = &mut form.settings;
            egui::Grid::new("mesh-form")
                .num_columns(2)
                .spacing([12., 6.])
                .show(ui, |ui| {
                    ui.label("Preparation Type");
                    let mut preparation = s.preparation;
                    combo(ui, "mesh-for", true, &mut preparation, &PREPARATIONS);
                    if preparation != s.preparation {
                        s.prepare(preparation);
                    }
                    ui.end_row();
                    if s.preparation == Preparation::Manufacture {
                        return;
                    }
                    if s.preparation == Preparation::Print {
                        ui.label("Application");
                        ui.horizontal(|ui| {
                            browse = ui.button("...").clicked();
                            ui.text_edit_singleline(&mut form.application);
                        });
                        ui.end_row();
                    }
                    ui.label("Object");
                    ui.label(&form.name);
                    ui.end_row();
                    ui.label("Format");
                    combo(ui, "mesh-format", true, &mut s.format, &MESH_TYPES);
                    ui.end_row();
                    ui.label("Unit Type");
                    let has_unit = s.format != MeshType::ThreeMf;
                    combo(ui, "mesh-unit", has_unit, &mut s.unit, &MESH_UNITS);
                    ui.end_row();
                    ui.label("Structure");
                    let files = [(false, "One File"), (true, "One Body Per File")];
                    let several = bodies > 1 && s.preparation == Preparation::Export;
                    combo(ui, "mesh-files", several, &mut s.file_per_body, &files);
                    ui.end_row();
                    ui.label("Refinement");
                    let mut refinement = s.refinement;
                    combo(ui, "mesh-refinement", true, &mut refinement, &REFINEMENTS);
                    if refinement != s.refinement {
                        s.refine(refinement, form.sizes);
                    }
                    ui.end_row();
                    let length = |ui: &mut egui::Ui, text: &str, value: &mut f64| {
                        ui.label(text);
                        let mut shown = *value / per;
                        let step = shown.abs().max(1e-6) * 0.01;
                        let drag = egui::DragValue::new(&mut shown)
                            .speed(step)
                            .range(0.0..=10. / per)
                            .max_decimals(6)
                            .suffix(format!(" {}", unit.unit()));
                        let changed = ui.add(drag).changed();
                        if changed {
                            *value = shown * per;
                        }
                        ui.end_row();
                        changed
                    };
                    let mut custom = length(ui, "Surface Deviation", &mut s.surface);
                    ui.label("Normal Deviation");
                    let normal = egui::DragValue::new(&mut s.normal)
                        .range(1.0..=90.)
                        .suffix(" deg");
                    custom |= ui.add(normal).changed();
                    ui.end_row();
                    let mut edge = s.edge;
                    ui.label("Maximum Edge Length");
                    let mut shown = edge / per;
                    let step = shown.abs().max(1e-6) * 0.01;
                    let drag = egui::DragValue::new(&mut shown)
                        .speed(step)
                        .range(1e-6..=f64::MAX)
                        .max_decimals(6)
                        .suffix(format!(" {}", unit.unit()));
                    if ui.add(drag).changed() {
                        edge = shown * per;
                        custom = true;
                    }
                    s.edge = edge;
                    ui.end_row();
                    ui.label("Aspect Ratio");
                    let aspect = egui::DragValue::new(&mut s.aspect).range(1e-3..=f64::MAX);
                    custom |= ui.add(aspect).changed();
                    ui.end_row();
                    if custom {
                        s.refinement = MeshRefinement::Custom;
                    }
                });
        });
        if browse && let Some(file) = rfd::FileDialog::new().set_title("3D Print").pick_file() {
            form.application = file.to_string_lossy().into_owned();
        }
        match answer {
            None => self.exchange.mesh = Some(form),
            Some(false) => {}
            Some(true) if form.settings.preparation == Preparation::Manufacture => {
                let r = self.app.activate_workspace("CAMEnvironment");
                self.report_result("3D Print", r);
            }
            Some(true) if printing => {
                self.exchange.application.clone_from(&form.application);
                self.send_mesh(&form);
            }
            Some(true) => {
                let format = form.settings.format;
                self.exchange.mesh_type = format;
                let filter = MESH_TYPES
                    .iter()
                    .find(|(t, _)| *t == format)
                    .map_or("", |(_, t)| *t);
                if let Some((path, picked)) =
                    self.pick_target("Save As Mesh", filter, format.extension(), &form.name)
                {
                    let allowed = picked.then(|| path.clone()).into_iter().collect();
                    self.write(Write::Mesh(form, path), allowed);
                }
            }
        }
    }

    fn dxf_window(&mut self, ctx: &egui::Context, canvas: egui::Rect, mut form: DxfForm) {
        let answer = window(ctx, canvas, SAVE_DXF, "SAVE AS DXF", true, "OK", |ui| {
            egui::Grid::new("dxf-form")
                .num_columns(2)
                .spacing([12., 6.])
                .show(ui, |ui| {
                    ui.label("Sketch");
                    ui.label(&form.name);
                    ui.end_row();
                    ui.label("Units");
                    combo(ui, "dxf-unit", true, &mut form.settings.unit, &DXF_UNITS);
                    ui.end_row();
                });
            egui::CollapsingHeader::new("Visible Geometry")
                .default_open(true)
                .show(ui, |ui| {
                    ui.checkbox(&mut form.settings.points, "Points");
                    ui.checkbox(&mut form.settings.projected, "Projected Geometry");
                    ui.checkbox(&mut form.settings.construction, "Construction Geometry");
                });
        });
        match answer {
            None => self.exchange.dxf = Some(form),
            Some(false) => {}
            Some(true) => {
                if let Some((path, picked)) =
                    self.pick_target("Save as DXF", "DXF Files", "dxf", &form.name)
                {
                    let allowed = picked.then(|| path.clone()).into_iter().collect();
                    self.write(Write::Dxf(form, path), allowed);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::Application;
    use cw_design::assets::AppearanceOwner;
    use cw_design::geometry::{PrimitiveShape, SketchPlane};
    use cw_math::BoundingBox3;

    fn shift(x: f64, y: f64, z: f64) -> [f64; 16] {
        let mut t = cw_math::Matrix4::IDENTITY.as_array();
        (t[3], t[7], t[11]) = (x, y, z);
        t
    }

    fn solid(d: &mut Design, shape: PrimitiveShape, sizes: &[&str]) {
        d.add_primitive(shape, SketchPlane::XY, sizes, 3).unwrap();
    }

    /// A plate and a hidden block in the root, a named bracket (a drilled block from a
    /// sketch, with a pin component on it) placed twice, and a component left empty.
    fn build(d: &mut Design) -> EntryKey {
        solid(d, PrimitiveShape::Box, &["4 cm", "3 cm", "1 cm"]);
        solid(d, PrimitiveShape::Box, &["9 cm", "9 cm", "9 cm"]);
        let root = d.root_component_key();
        let hidden = d.component_bodies(root).unwrap()[1];
        d.set_light_bulb_on(&[cw_design::Entity::Body(hidden)], false)
            .unwrap();
        let bracket = d.add_new_component(root, shift(10., 0., 0.)).unwrap();
        let owner = d.occurrence_component(bracket).unwrap();
        d.set_component_name(owner, "bracket").unwrap();
        d.activate_occurrence(bracket).unwrap();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [2., 2.])
            .unwrap();
        d.add_sketch_circle(sketch, [1., 1., 0.], 0.5).unwrap();
        // The square without its hole.
        let ring = (0..d.sketch_profile_count(sketch).unwrap())
            .find(|i| d.sketch_profile_area(sketch, *i).unwrap() > 3.)
            .unwrap();
        d.add_extrude_simple(sketch, ring, "2 cm", 3).unwrap();
        let pin = d.add_new_component(owner, shift(0., 0., 5.)).unwrap();
        let pin_component = d.occurrence_component(pin).unwrap();
        d.set_component_name(pin_component, "pin").unwrap();
        let path = d
            .create_occurrence_for_assembly_context(pin, bracket)
            .unwrap();
        d.activate_occurrence(path).unwrap();
        solid(d, PrimitiveShape::Cylinder, &["1 cm", "2 cm"]);
        d.activate_root_component().unwrap();
        d.add_existing_component(root, owner, shift(20., 0., 0.))
            .unwrap();
        d.add_new_component(root, shift(0., 0., 0.)).unwrap();
        let body = d.component_bodies(pin_component).unwrap()[0];
        d.set_appearance(
            &AppearanceOwner::Body(body.source(), body.ordinal()),
            Some("Opaque(10,200,30)"),
        )
        .unwrap();
        sketch
    }

    const PIN: f64 = std::f64::consts::PI * 0.25 * 2.;
    const RING: f64 = 8. - std::f64::consts::PI * 0.25 * 2.;

    /// The placed volume of a design's shown bodies, their number and their box.
    fn measure(d: &Design) -> (f64, usize, BoundingBox3) {
        let local = shown(d, ExportGeometry::Component(d.root_component_key())).unwrap();
        let mut out = (0., 0, BoundingBox3::EMPTY);
        for o in local.body_occurrences(true).iter().filter(|o| o.visible) {
            let BodyGeometry::Brep(b) = &local.components[o.component].bodies[o.body].geometry
            else {
                panic!("a B-Rep body");
            };
            out.0 += b.volume(1e-7).unwrap();
            out.1 += 1;
            let local = b.bounding_box();
            // The placements only move, so the extreme corners stay the extremes.
            for p in [local.min, local.max] {
                out.2.expand(o.world.transform_point(p));
            }
        }
        out
    }

    #[test]
    fn brep_files_keep_volume_structure_names_and_colours() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        build(doc.design_mut());
        let whole = 12. + 2. * (PIN + RING);
        let (v, n, bounds) = measure(doc.design());
        assert!((v - whole).abs() < 1e-5 && n == 5, "{v} {n}");
        let source = doc.id();
        for name in ["part.step", "part.igs", "part.sat", "part.smt"] {
            let path = dir.path().join(name);
            shell.app.documents.activate(source).unwrap();
            shell.run_command(
                "ExportCommand",
                path.to_str().unwrap(),
                &mut crate::shell::DesktopPrompter,
            );
            assert!(shell.status().starts_with("Exported"), "{}", shell.status());
            let id = shell.app.open(&path).unwrap();
            let doc = shell.app.documents.get(id).unwrap();
            assert_eq!(doc.name(), "part");
            assert!(!doc.is_saved() && doc.is_modified(), "{name}");
            let d = doc.design();
            assert_eq!(d.design_type(), DesignType::Direct);
            let (v, n, b) = measure(d);
            assert!((v - whole).abs() < 1e-4, "{name}: {v} for {whole}");
            assert_eq!(n, 5, "{name}");
            assert!(b.min.distance_to(bounds.min) < 1e-3, "{name}: {b:?}");
            assert!(b.max.distance_to(bounds.max) < 1e-3, "{name}: {b:?}");
            if name == "part.step" {
                let bracket = d.component_by_name("bracket").expect("the bracket");
                let pin = d.component_by_name("pin").expect("the pin");
                let places = d
                    .component_all_occurrences_by_component(d.root_component_key(), pin)
                    .unwrap();
                assert_eq!(places.len(), 2);
                // Bodies beside occurrences sit in a part of their own, once for both
                // placements of the assembly.
                assert_eq!(d.component_occurrences(bracket).unwrap().len(), 2);
                let own = d.component_by_name("bracket (1)").expect("its own bodies");
                assert_eq!(d.component_bodies(own).unwrap().len(), 1);
                assert!(d.component_by_name("(Unsaved)").is_some());
                let body = d.component_bodies(pin).unwrap()[0];
                assert_eq!(d.body_name(body).unwrap(), "Body1");
                assert_eq!(body_look(d, body).unwrap().1, Rgba::rgb(10, 200, 30));
                // The opened design saves and opens again as a design file.
                let file = dir.path().join("copy.c3d");
                shell.app.save_as(id, &file, "").unwrap();
                shell
                    .app
                    .documents
                    .close(id, false, &mut NoAnswers, &Design::new_direct)
                    .unwrap();
                let again = shell.app.open(&file).unwrap();
                let d = shell.app.documents.get(again).unwrap().design();
                assert!((measure(d).0 - whole).abs() < 1e-4);
                assert!(d.component_by_name("pin").is_some());
            }
        }
    }

    struct NoAnswers;
    impl crate::documents::Prompter for NoAnswers {
        fn save_changes(&mut self, _: &str) -> crate::documents::SaveChoice {
            crate::documents::SaveChoice::DontSave
        }
        fn save_path(&mut self, _: &str) -> Option<PathBuf> {
            None
        }
    }

    #[test]
    fn an_inserted_file_is_one_occurrence_and_one_undo_step() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("unit.step");
        let mut source = Design::new_parametric();
        build(&mut source);
        let named = dir.path().join("named.step");
        export_design(&source, "unit", &named, &Preferences::default()).unwrap();
        // Another program's file names its bodies.
        let text = std::fs::read_to_string(&named).unwrap();
        std::fs::write(&path, text.replace("BREP('Body1'", "BREP('stud'")).unwrap();
        let mut shell = Shell::new(Application::start(None));
        let steps = |s: &Shell| s.app.documents.active().unwrap().undo_label();
        assert!(steps(&shell).is_none());
        shell.run_command(
            INSERT,
            path.to_str().unwrap(),
            &mut crate::shell::DesktopPrompter,
        );
        assert_eq!(shell.status(), "Inserted 1 file");
        let d = shell.app.documents.active().unwrap().design();
        assert_eq!(d.design_type(), DesignType::Parametric);
        let top = d.component_occurrences(d.root_component_key()).unwrap();
        assert_eq!(top.len(), 1);
        let tree = shell.browser_tree().unwrap();
        let labels: Vec<_> = tree.walk().iter().map(|(_, n)| n.label.clone()).collect();
        assert!(labels.iter().any(|l| l == "stud"), "{labels:?}");
        assert!((measure(d).0 - 12. - 2. * (PIN + RING)).abs() < 1e-4);
        assert!(steps(&shell).is_some());
        assert!(shell.app.undo().unwrap());
        let d = shell.app.documents.active().unwrap().design();
        assert!(d.solid_bodies().is_empty() && steps(&shell).is_none());
        shell.run_command(
            INSERT,
            dir.path().join("mesh.stl").to_str().unwrap(),
            &mut crate::shell::DesktopPrompter,
        );
        assert!(shell.status().contains("mesh.stl"), "{}", shell.status());
    }

    fn mesh_box(path: &Path) -> BoundingBox3 {
        let local = requests::read_mesh_file(
            path,
            ImportMode::Open,
            requests::StlImportOptions::default(),
            &Preferences::default(),
        )
        .unwrap();
        let mut out = BoundingBox3::EMPTY;
        for o in local.body_occurrences(true) {
            let BodyGeometry::Mesh(m) = &local.components[o.component].bodies[o.body].geometry
            else {
                panic!("a mesh body");
            };
            let local = m.bounding_box().unwrap();
            for p in [local.min, local.max] {
                out.expand(o.world.transform_point(p));
            }
        }
        out
    }

    #[test]
    fn mesh_files_are_written_in_the_unit_of_their_dialog() {
        let dir = tempfile::tempdir().unwrap();
        let mut d = Design::new_parametric();
        build(&mut d);
        let (_, _, cm) = measure(&d);
        // The Export dialog writes STL in millimetres and OBJ in centimetres; a 3MF file
        // says its unit.
        for (name, scale) in [("a.stl", 10.), ("a.obj", 1.), ("a.3mf", 1.)] {
            let path = dir.path().join(name);
            let files = export_design(&d, "part", &path, &Preferences::default()).unwrap();
            // An OBJ file brings its material file.
            assert_eq!(files[0], path);
            assert_eq!(files.len(), if name == "a.obj" { 2 } else { 1 });
            let b = mesh_box(&path);
            assert!((b.max.x - cm.max.x * scale).abs() < 0.02 * scale, "{name}");
            assert!((b.max.z - cm.max.z * scale).abs() < 0.02 * scale, "{name}");
        }
        export_design(
            &d,
            "part",
            &dir.path().join("a.usdz"),
            &Preferences::default(),
        )
        .unwrap();
        assert!(dir.path().join("a.usdz").metadata().unwrap().len() > 0);
        assert!(
            export_design(
                &d,
                "part",
                &dir.path().join("a.xyz"),
                &Preferences::default()
            )
            .is_err()
        );

        let local = shown(&d, ExportGeometry::Component(d.root_component_key())).unwrap();
        let sizes = requests::body_size_range(&local).unwrap();
        let mut s = MeshSettings::new(DistanceUnits::Inch, sizes);
        assert_eq!(
            (s.format, s.normal, s.aspect),
            (MeshType::ThreeMf, 15., 21.5)
        );
        assert_eq!(s.edge, sizes.1.max(1.));
        let (medium, normal) = (s.surface, s.normal);
        s.refine(MeshRefinement::High, sizes);
        assert!(s.surface < medium && s.normal < normal);
        s.format = MeshType::StlAscii;
        let root = ExportGeometry::Component(d.root_component_key());
        let path = dir.path().join("b.stl");
        save_mesh(&d, &[root.clone().into()], &s, &path).unwrap();
        assert!(std::fs::read(&path).unwrap().starts_with(b"solid"));
        let b = mesh_box(&path);
        assert!((b.max.x - cm.max.x / 2.54).abs() < 0.01, "{b:?}");
        s.file_per_body = true;
        s.format = MeshType::Obj;
        let files = save_mesh(&d, &[root.into()], &s, &dir.path().join("c.obj")).unwrap();
        assert_eq!(files.len(), 5, "{files:?}");
        assert!(files.iter().all(|f| f.is_file()));
        // One body alone.
        let pin = d.component_by_name("pin").unwrap();
        let body = d.component_bodies(pin).unwrap()[0];
        s.file_per_body = false;
        s.unit = DistanceUnits::Millimeter;
        s.format = MeshType::StlBinary;
        let path = dir.path().join("pin.stl");
        save_mesh(&d, &[ExportGeometry::Body(body).into()], &s, &path).unwrap();
        let b = mesh_box(&path);
        assert!((b.max.z - b.min.z - 20.).abs() < 1e-3, "{b:?}");
    }

    #[test]
    fn an_opened_file_is_worked_on_once_its_history_is_captured() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("plate.step");
        let mut source = Design::new_parametric();
        build(&mut source);
        export_design(&source, "plate", &path, &Preferences::default()).unwrap();
        let mut shell = Shell::new(Application::start(None));
        shell.app.open(&path).unwrap();
        let mut ask = crate::shell::DesktopPrompter;
        let design = |s: &Shell| {
            let d = s.app.documents.active().unwrap().design();
            (d.design_type(), measure(d))
        };
        let (kind, (volume, bodies, _)) = design(&shell);
        assert_eq!(kind, DesignType::Direct);
        // Capturing twice changes nothing more.
        for _ in 0..2 {
            shell.run_command(CAPTURE_HISTORY, "", &mut ask);
            let (kind, now) = design(&shell);
            assert_eq!((kind, now.1), (DesignType::Parametric, bodies));
            assert!((now.0 - volume).abs() < 1e-9);
        }
        let doc = shell.app.documents.active_mut().unwrap();
        solid(
            doc.design_mut(),
            PrimitiveShape::Box,
            &["1 cm", "1 cm", "5 cm"],
        );
        let own = doc.design().component_by_name("pin").unwrap();
        let body = doc.design().component_bodies(own).unwrap()[0];
        assert_eq!(
            body_look(doc.design(), body).unwrap().1,
            Rgba::rgb(10, 200, 30)
        );
        assert_eq!(design(&shell).1.1, bodies + 1);
        // Deleting the history waits for the answer.
        shell.run_command(DROP_HISTORY, "", &mut ask);
        assert!(shell.exchange.drop_history.is_some());
        assert_eq!(design(&shell).0, DesignType::Parametric);
        shell.set_history(false);
        let (kind, now) = design(&shell);
        assert_eq!((kind, now.1), (DesignType::Direct, bodies + 1));
        assert!((now.0 - volume - 5.).abs() < 1e-6);
    }

    #[test]
    fn a_step_file_names_the_appearance_and_states_its_colour() {
        let dir = tempfile::tempdir().unwrap();
        let mut d = Design::new_parametric();
        for _ in 0..5 {
            solid(&mut d, PrimitiveShape::Box, &["1 cm", "1 cm", "1 cm"]);
        }
        let looks = [
            "Carbon Fiber - Plain",
            "Aluminum - Anodized Glossy (Blue)",
            "Iron - Cast",
            "ABS (White)",
        ];
        let bodies = d.component_bodies(d.root_component_key()).unwrap();
        for (b, look) in bodies[1..].iter().zip(looks) {
            d.set_appearance(&AppearanceOwner::Body(b.source(), b.ordinal()), Some(look))
                .unwrap();
        }
        let path = dir.path().join("looks.step");
        export_design(&d, "looks", &path, &Preferences::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        // A body without its own appearance shows its material's.
        for line in [
            "'Steel - Satin',0.627450980392157,0.627450980392157,0.627450980392157",
            "'Carbon Fiber - Plain',0.0980392156862745,0.0980392156862745,0.0980392156862745",
            "'Aluminum - Anodized Glossy (Blue)',0.349019607843137,0.584313725490196,\
             0.854901960784314",
            "'Iron - Cast',0.749019607843137,0.741176470588235,0.733333333333333",
            "'ABS (White)',0.964705882352941,0.964705882352941,0.952941176470588",
        ] {
            let colours: Vec<_> = text.lines().filter(|l| l.contains("COLOUR_RGB")).collect();
            assert!(text.contains(line), "{line}: {colours:#?}");
        }
    }

    fn pick(shell: &mut Shell, bodies: &[usize]) {
        let doc = shell.app.documents.active_mut().unwrap();
        doc.selection.clear();
        for b in bodies {
            doc.selection.add(crate::select_tools::body_selection(*b));
        }
    }

    fn index_of(shell: &Shell, body: BodyKey) -> usize {
        let doc = shell.app.documents.active().unwrap();
        let keys = doc.design().solid_body_keys();
        *keys.iter().find(|(_, k)| **k == body).unwrap().0
    }

    #[test]
    fn every_picked_body_goes_out_where_the_design_places_it() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let doc = shell.app.documents.active_mut().unwrap();
        build(doc.design_mut());
        let d = doc.design();
        let root = d.component_bodies(d.root_component_key()).unwrap();
        let (plate, hidden) = (root[0], root[1]);
        let pin = d.component_by_name("pin").unwrap();
        let pin = d.component_bodies(pin).unwrap()[0];
        let [plate, hidden, pin] = [plate, hidden, pin].map(|b| index_of(&shell, b));
        pick(&mut shell, &[plate, pin, hidden]);
        let (picks, _) = shell.mesh_picks().unwrap();
        assert_eq!(picks.len(), 3, "{picks:?}");
        shell.run_command(PRINT, "", &mut crate::shell::DesktopPrompter);
        let form = shell.exchange.mesh.take().unwrap();
        // The hidden body stays out.
        assert_eq!(form.bodies, 2);
        let d = shell.app.documents.active().unwrap().design();
        let file = print_mesh(d, &form.picks, &form.settings, "two", Path::new("true")).unwrap();
        let b = mesh_box(&file);
        // The plate reaches x = 4 cm at most, the pin stands at 10 cm and from 5 to 7 cm up.
        assert!(b.min.x < 1. && b.max.x > 99., "{b:?}");
        assert!((b.max.z - 70.).abs() < 0.1, "{b:?}");
        std::fs::remove_dir_all(file.parent().unwrap()).unwrap();
        pick(&mut shell, &[hidden]);
        let path = dir.path().join("hidden.stl");
        shell.run_command(
            SAVE_MESH,
            path.to_str().unwrap(),
            &mut crate::shell::DesktopPrompter,
        );
        assert!(!path.exists(), "{}", shell.status());
    }

    #[test]
    fn each_picked_occurrence_is_an_instance_of_its_own() {
        let dir = tempfile::tempdir().unwrap();
        let mut d = Design::new_parametric();
        let first = d
            .add_new_component(d.root_component_key(), shift(3., 0., 0.))
            .unwrap();
        let part = d.occurrence_component(first).unwrap();
        d.activate_occurrence(first).unwrap();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["10 mm", "10 mm", "10 mm"],
            3,
        )
        .unwrap();
        d.activate_root_component().unwrap();
        let second = d
            .add_existing_component(d.root_component_key(), part, shift(3., 0., 0.))
            .unwrap();
        let pick = |o| Pick::from(ExportGeometry::Occurrence(OccurrencePath::from(o)));
        let both = [pick(first), pick(second)];
        // Two occurrences at one place are two bodies, and two files.
        assert_eq!(
            shown_picks(&d, &both).unwrap().body_occurrences(true).len(),
            2
        );
        let mut s = MeshSettings::new(DistanceUnits::Millimeter, (1., 1.));
        s.format = MeshType::StlBinary;
        s.file_per_body = true;
        let files = save_mesh(&d, &both, &s, &dir.path().join("both.stl")).unwrap();
        assert_eq!(files.len(), 2, "{files:?}");
        // One goes out in its component's own space.
        s.file_per_body = false;
        let path = dir.path().join("one.stl");
        save_mesh(&d, &both[..1], &s, &path).unwrap();
        assert!(mesh_box(&path).max.x < 11., "{:?}", mesh_box(&path));
        // A hidden one stays hidden, alone and beside another.
        d.set_occurrence_light_bulb(first, false).unwrap();
        assert!(save_mesh(&d, &both[..1], &s, &dir.path().join("hidden.stl")).is_err());
        assert!(!dir.path().join("hidden.stl").exists());
        assert_eq!(
            shown_picks(&d, &both).unwrap().body_occurrences(true).len(),
            1
        );
    }

    #[test]
    fn a_body_picked_in_a_row_goes_out_under_that_occurrence() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        let first = d
            .add_new_component(d.root_component_key(), shift(3., 0., 0.))
            .unwrap();
        let part = d.occurrence_component(first).unwrap();
        d.activate_occurrence(first).unwrap();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["10 mm", "10 mm", "10 mm"],
            3,
        )
        .unwrap();
        d.activate_root_component().unwrap();
        let second = d
            .add_existing_component(d.root_component_key(), part, shift(9., 0., 0.))
            .unwrap();
        let body = d.component_bodies(part).unwrap()[0];
        let body = crate::select_tools::body_selection(index_of(&shell, body));
        let click = |shell: &mut Shell, o, adding| {
            let doc = shell.app.documents.active_mut().unwrap();
            doc.selection
                .click_row(body.clone(), OccurrencePath::from(o), adding);
        };
        // The rows of the tree stand under their occurrences.
        let tree = shell.browser_tree().unwrap();
        let above: Vec<_> = tree
            .walk()
            .into_iter()
            .filter(|(_, n)| matches!(n.kind, NodeKind::Body(_)))
            .map(|(_, n)| tree.occurrence_above(&n.key).cloned())
            .collect();
        assert_eq!(
            above,
            [first, second].map(|o| Some(OccurrencePath::from(o)))
        );
        click(&mut shell, first, false);
        click(&mut shell, second, true);
        let (both, _) = shell.mesh_picks().unwrap();
        assert_eq!(both.len(), 2, "{both:?}");
        let mut s = MeshSettings::new(DistanceUnits::Millimeter, (1., 1.));
        s.format = MeshType::StlBinary;
        s.file_per_body = true;
        let d = shell.app.documents.active_mut().unwrap().design_mut();
        let files = save_mesh(d, &both, &s, &dir.path().join("both.stl")).unwrap();
        assert_eq!(files.len(), 2, "{files:?}");
        // Under a hidden occurrence it stays in, though the other occurrence is shown.
        d.set_occurrence_light_bulb(first, false).unwrap();
        assert!(shown_picks(d, &both[..1]).is_err());
        assert!(shown_picks(d, &both[1..]).is_ok());
        click(&mut shell, first, false);
        let path = dir.path().join("hidden.stl");
        shell.run_command(
            SAVE_MESH,
            path.to_str().unwrap(),
            &mut crate::shell::DesktopPrompter,
        );
        assert!(!path.exists(), "{}", shell.status());
    }

    #[test]
    fn a_sketch_goes_with_every_occurrence_that_is_shown() {
        let dir = tempfile::tempdir().unwrap();
        let mut d = Design::new_parametric();
        let first = d
            .add_new_component(d.root_component_key(), shift(3., 0., 0.))
            .unwrap();
        let part = d.occurrence_component(first).unwrap();
        d.activate_occurrence(first).unwrap();
        d.add_primitive(
            PrimitiveShape::Box,
            SketchPlane::XY,
            &["10 mm", "10 mm", "10 mm"],
            3,
        )
        .unwrap();
        let sketch = d
            .add_sketch_on_frame(Some("Line"), SketchPlane::XY)
            .unwrap();
        d.add_sketch_circle(sketch, [0., 0., 0.], 1.).unwrap();
        d.activate_root_component().unwrap();
        d.add_existing_component(d.root_component_key(), part, shift(9., 0., 0.))
            .unwrap();
        d.set_occurrence_light_bulb(first, false).unwrap();
        let prefs = Preferences {
            export_sketches_enabled: true,
            ..Preferences::default()
        };
        let path = dir.path().join("a.step");
        export_design(&d, "part", &path, &prefs).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("GEOMETRIC_CURVE_SET('Line'"));
        // SAT and SMT hold the curve as a wire body where the shown occurrence stands.
        for name in ["a.sat", "a.smt"] {
            let path = dir.path().join(name);
            export_design(&d, "part", &path, &Preferences::default()).unwrap();
            let text = std::fs::read_to_string(&path).unwrap();
            assert!(!text.contains("\nwire "), "{name}");
            export_design(&d, "part", &path, &prefs).unwrap();
            let text = std::fs::read_to_string(&path).unwrap();
            // The circle and its centre.
            assert_eq!(text.matches("\nwire ").count(), 2, "{name}");
            assert_eq!(text.matches("\nbody ").count(), 3, "{name}");
            assert!(
                text.contains(" 9 0 0 0 0 1 1 0 0 1 I I #"),
                "{name}: {text}"
            );
            // Reading it back tells of the wire, which a design cannot take.
            let (_, missing) = open_design(&path, DefaultUnitsPreferences::default()).unwrap();
            assert_eq!(missing.len(), 1, "{missing:?}");
        }
        d.set_light_bulb_on(&[cw_design::Entity::Feature(sketch)], false)
            .unwrap();
        export_design(&d, "part", &path, &prefs).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(!text.contains("GEOMETRIC_CURVE_SET"));
    }

    #[test]
    fn files_the_user_did_not_name_are_replaced_only_when_allowed() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let mut ask = crate::shell::DesktopPrompter;
        let doc = shell.app.documents.active_mut().unwrap();
        build(doc.design_mut());
        let document = doc.id();
        let at = |name: &str| dir.path().join(name);
        let precious = |name: &str| std::fs::write(at(name), "precious").unwrap();
        let kept = |name: &str| std::fs::read(at(name)).unwrap() == b"precious";
        // A material file beside the OBJ file: a script is refused, the dialog asks.
        precious("part.mtl");
        let obj = at("part.obj");
        shell.run_command("ExportCommand", obj.to_str().unwrap(), &mut ask);
        assert!(shell.status().contains("part.mtl"), "{}", shell.status());
        assert!(kept("part.mtl") && !obj.exists());
        let form = ExportForm {
            document,
            name: "part".into(),
            kind: ExportType::Obj,
            folder: dir.path().to_path_buf(),
        };
        shell.write(Write::Export(form, obj.clone()), Vec::new());
        let asked = shell.exchange.replace.take().unwrap();
        assert_eq!(asked.files, [at("part.mtl")]);
        assert!(kept("part.mtl") && !obj.exists());
        // A file that has appeared since was not on the list: it is asked about, too.
        precious("part.obj");
        shell.replace(asked);
        let asked = shell.exchange.replace.take().unwrap();
        assert_eq!(asked.files, std::slice::from_ref(&obj));
        assert!(kept("part.mtl") && kept("part.obj"));
        shell.replace(asked);
        assert!(shell.exchange.replace.is_none());
        assert!(!kept("part.mtl") && !kept("part.obj"));
        // One file for each body.
        shell.run_command(SAVE_MESH, "", &mut ask);
        let mut form = shell.exchange.mesh.take().unwrap();
        form.settings.file_per_body = true;
        form.settings.format = MeshType::StlBinary;
        let target = at("set.stl");
        let design = shell.app.documents.active().unwrap().design();
        let files = Write::Mesh(form.clone(), target.clone()).files(design);
        assert_eq!(files.len(), 5, "{files:?}");
        std::fs::write(&files[3], "precious").unwrap();
        // The picker's consent for the name typed says nothing of the others.
        shell.write(
            Write::Mesh(form.clone(), target.clone()),
            vec![target.clone()],
        );
        let asked = shell.exchange.replace.take().unwrap();
        assert_eq!(asked.files, files[3..4]);
        assert!(!files[0].exists() && std::fs::read(&files[3]).unwrap() == b"precious");
        std::fs::remove_file(&files[3]).unwrap();
        shell.write(Write::Mesh(form, target.clone()), vec![target]);
        assert!(shell.exchange.replace.is_none() && files.iter().all(|f| f.is_file()));
        // An extension added after the picker names a file it did not ask about.
        assert_eq!(with_extension(at("a.dxf"), "dxf"), (at("a.dxf"), true));
        assert_eq!(with_extension(at("a"), "dxf"), (at("a.dxf"), false));
        assert_eq!(with_extension(at("a.b"), "stl"), (at("a.b.stl"), false));

        // The question is drawn, and goes away with its document.
        precious("part.mtl");
        let form = ExportForm {
            document,
            name: "part".into(),
            kind: ExportType::Obj,
            folder: dir.path().to_path_buf(),
        };
        shell.write(Write::Export(form, obj), Vec::new());
        let ctx = egui::Context::default();
        let frame = |shell: &mut Shell| {
            let mut out = ctx.run_ui(egui::RawInput::default(), |ui| shell.draw(ui));
            out.textures_delta.clear();
        };
        frame(&mut shell);
        assert!(shell.exchange.replace.is_some());
        shell.app.new_design();
        frame(&mut shell);
        assert!(shell.exchange.replace.is_none() && kept("part.mtl"));
    }

    #[test]
    fn the_user_is_told_what_a_file_read_in_part_lacks() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("part.step");
        let mut source = Design::new_parametric();
        build(&mut source);
        export_design(&source, "part", &path, &Preferences::default()).unwrap();
        let text = std::fs::read_to_string(&path).unwrap();
        let shell_list = "CLOSED_SHELL('',(#";
        let at = text.rfind(shell_list).unwrap() + shell_list.len();
        let end = at + text[at..].find(',').unwrap();
        std::fs::write(&path, format!("{}999999{}", &text[..at], &text[end..])).unwrap();
        let mut shell = Shell::new(Application::start(None));
        let mut ask = crate::shell::DesktopPrompter;
        shell.run_command(INSERT, path.to_str().unwrap(), &mut ask);
        assert!(shell.status().contains("missing"), "{}", shell.status());
        assert_eq!(shell.exchange.missing.len(), 1);
        assert!(shell.exchange.missing[0].starts_with("part.step: "));
        shell.exchange.missing.clear();
        shell.open_file(&path, &mut ask);
        assert!(shell.status().contains("missing"), "{}", shell.status());
        assert_eq!(shell.exchange.missing.len(), 1);
        // A whole file says nothing.
        std::fs::write(&path, text).unwrap();
        shell.exchange.missing.clear();
        shell.open_file(&path, &mut ask);
        assert!(shell.exchange.missing.is_empty(), "{}", shell.status());
    }

    #[test]
    fn sketches_go_along_when_the_preference_says_so() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let mut ask = crate::shell::DesktopPrompter;
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        build(d);
        let hidden = d
            .add_sketch_on_frame(Some("Hidden"), SketchPlane::XY)
            .unwrap();
        d.add_sketch_circle(hidden, [0., 0., 0.], 1.).unwrap();
        d.set_light_bulb_on(&[cw_design::Entity::Feature(hidden)], false)
            .unwrap();
        let mut export = |shell: &mut Shell, name: &str| {
            let path = dir.path().join(name);
            shell.run_command("ExportCommand", path.to_str().unwrap(), &mut ask);
            std::fs::read_to_string(&path).unwrap()
        };
        assert!(!export(&mut shell, "off.step").contains("GEOMETRIC_CURVE_SET"));
        let pages = &mut shell.app.preferences.pages;
        pages.insert(EXPORT_SKETCHES.to_owned(), true.into());
        let text = export(&mut shell, "on.step");
        // The bracket's sketch, once for both placements; the hidden one stays out.
        assert_eq!(text.matches("GEOMETRIC_CURVE_SET('Sketch1'").count(), 1);
        assert!(!text.contains("'Hidden'"));
    }

    #[test]
    fn a_print_application_gets_one_binary_file_in_millimetres() {
        let dir = tempfile::tempdir().unwrap();
        let mut d = Design::new_parametric();
        build(&mut d);
        let cm = measure(&d).2;
        let mut s = MeshSettings::new(DistanceUnits::Inch, (1., 5.));
        s.file_per_body = true;
        s.prepare(Preparation::Print);
        assert_eq!(
            (s.format, s.unit),
            (MeshType::StlBinary, DistanceUnits::Millimeter)
        );
        let root = ExportGeometry::Component(d.root_component_key());
        let missing = dir.path().join("no-such-application");
        assert!(print_mesh(&d, &[root.clone().into()], &s, "part", &missing).is_err());
        let file = print_mesh(&d, &[root.into()], &s, "part", Path::new("true")).unwrap();
        assert_eq!(file.file_name().unwrap(), "part.stl");
        assert!((mesh_box(&file).max.x - cm.max.x * 10.).abs() < 0.2);
        std::fs::remove_dir_all(file.parent().unwrap()).unwrap();
    }

    #[test]
    fn a_design_without_shown_bodies_exports_nothing() {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("none.step");
        assert!(
            export_design(
                &Design::new_parametric(),
                "none",
                &path,
                &Preferences::default()
            )
            .is_err()
        );
        assert!(!path.exists());
        // Binary modeller files open too.
        let mut d = Design::new_parametric();
        solid(&mut d, PrimitiveShape::Box, &["1 cm", "2 cm", "3 cm"]);
        let bytes = cw_translators::formats::acis::sab_bytes(
            &d.solid_bodies(),
            &cw_translators::formats::acis::SaveOptions::now(SMT_VERSION),
        )
        .unwrap();
        let binary = dir.path().join("box.smb");
        std::fs::write(&binary, bytes).unwrap();
        let (d, _) = open_design(&binary, DefaultUnitsPreferences::default()).unwrap();
        assert!((measure(&d).0 - 6.).abs() < 1e-9);
        let garbage = dir.path().join("bad.step");
        std::fs::write(&garbage, "not a STEP file").unwrap();
        assert!(open_design(&garbage, DefaultUnitsPreferences::default()).is_err());
        let mut app = Application::start(None);
        let before = app.documents.count();
        assert!(app.open(&garbage).is_err());
        assert_eq!(app.documents.count(), before);
    }

    #[test]
    fn a_sketch_is_saved_as_dxf_in_the_chosen_unit() {
        let dir = tempfile::tempdir().unwrap();
        let mut d = Design::new_parametric();
        let sketch = build(&mut d);
        let mut s = DxfSettings::new(
            DistanceUnits::NauticalMile,
            d.sketch_display(sketch).unwrap(),
        );
        assert_eq!(s.unit, DistanceUnits::Millimeter);
        let path = dir.path().join("s.dxf");
        let read = |s: &DxfSettings| {
            save_dxf(&d, sketch, s, &path).unwrap();
            std::fs::read_to_string(&path).unwrap()
        };
        let text = read(&s);
        assert!(text.contains("LWPOLYLINE") && text.contains("CIRCLE"));
        assert!(text.contains("\r\n40\r\n5\r\n") || text.contains("\r\n40\r\n5.0"));
        s.unit = DistanceUnits::Centimeter;
        assert_ne!(read(&s), text);
    }

    #[test]
    fn the_dxf_dialog_starts_from_what_the_sketch_shows() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let mut ask = crate::shell::DesktopPrompter;
        let doc = shell.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [2., 2.])
            .unwrap();
        d.add_sketch_point(sketch, [5., 5., 0.]).unwrap();
        let entity =
            crate::selection::EntityRef::new("Sketches", crate::shell::timeline_entity_id(sketch));
        doc.selection
            .add(crate::selection::Selection::new(entity, None));
        let path = dir.path().join("s.dxf");
        for shown in [true, false] {
            let d = shell.app.documents.active_mut().unwrap().design_mut();
            let display = SketchDisplay {
                points: shown,
                projected: true,
                construction: !shown,
            };
            d.set_sketch_display(sketch, display).unwrap();
            shell.run_command(SAVE_DXF, "", &mut ask);
            let s = shell.exchange.dxf.take().unwrap().settings;
            assert_eq!((s.points, s.construction), (shown, !shown));
            shell.run_command(SAVE_DXF, path.to_str().unwrap(), &mut ask);
            let text = std::fs::read_to_string(&path).unwrap();
            assert_eq!(text.contains("\r\nPOINT\r\n"), shown);
        }
        // A name without the ending is another file, which the script did not name.
        std::fs::write(&path, "precious").unwrap();
        let bare = dir.path().join("s");
        shell.run_command(SAVE_DXF, bare.to_str().unwrap(), &mut ask);
        assert_eq!(std::fs::read(&path).unwrap(), b"precious");
        assert!(shell.status().contains("s.dxf"), "{}", shell.status());
        // A folder, or a name that ends as one, names no file.
        std::fs::create_dir(dir.path().join("exports")).unwrap();
        for name in ["exports/", "exports", "new/", "exports/..", "a<b"] {
            let typed = format!("{}/{name}", dir.path().display());
            shell.run_command(SAVE_DXF, &typed, &mut ask);
            assert!(shell.status().contains("does not name a file"), "{name}");
        }
        let mut names: Vec<_> = std::fs::read_dir(dir.path())
            .unwrap()
            .map(|e| e.unwrap().file_name())
            .collect();
        names.sort();
        assert_eq!(names, ["exports", "s.dxf"]);
        assert_eq!(
            std::fs::read_dir(dir.path().join("exports"))
                .unwrap()
                .count(),
            0
        );
        std::fs::remove_file(&path).unwrap();
        shell.run_command(SAVE_DXF, bare.to_str().unwrap(), &mut ask);
        assert!(path.is_file() && !bare.exists());
    }

    #[test]
    fn the_dialogs_open_on_the_selection_and_close_with_their_document() {
        let dir = tempfile::tempdir().unwrap();
        let mut shell = Shell::new(Application::start(None));
        let mut ask = crate::shell::DesktopPrompter;
        let doc = shell.app.documents.active_mut().unwrap();
        let sketch = build(doc.design_mut());
        for id in IDS.iter().chain(&["ExportCommand"]) {
            assert!(shell.is_available(id), "{id}");
        }
        shell.run_command(SAVE_DXF, "", &mut ask);
        assert!(shell.exchange.dxf.is_none(), "no sketch is picked");
        shell.run_command("ExportCommand", "", &mut ask);
        shell.run_command(SAVE_MESH, "", &mut ask);
        let form = shell.exchange.mesh.as_ref().unwrap();
        assert_eq!((form.name.as_str(), form.bodies), ("Untitled", 5));
        assert_eq!(form.settings.unit, DistanceUnits::Millimeter);
        let doc = shell.app.documents.active_mut().unwrap();
        let entity =
            crate::selection::EntityRef::new("Sketches", crate::shell::timeline_entity_id(sketch));
        doc.selection
            .add(crate::selection::Selection::new(entity, None));
        shell.run_command(SAVE_DXF, "", &mut ask);
        let form = shell.exchange.dxf.as_ref().unwrap();
        assert_eq!((form.sketch, form.name.as_str()), (sketch, "Sketch1"));
        let path = dir.path().join("picked.dxf");
        shell.run_command(SAVE_DXF, path.to_str().unwrap(), &mut ask);
        assert!(path.is_file(), "{}", shell.status());

        let ctx = egui::Context::default();
        let frame = |shell: &mut Shell| {
            let input = egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1280., 800.),
                )),
                ..Default::default()
            };
            ctx.run_ui(input, |ui| shell.draw(ui))
                .textures_delta
                .clear();
        };
        for _ in 0..2 {
            frame(&mut shell);
        }
        let open = |s: &Shell| {
            let x = &s.exchange;
            (x.export.is_some(), x.mesh.is_some(), x.dxf.is_some())
        };
        assert_eq!(open(&shell), (true, true, true));
        let mesh = shell.exchange.mesh.as_ref().unwrap();
        assert_eq!(mesh.settings.refinement, MeshRefinement::Medium);
        shell.app.new_design();
        frame(&mut shell);
        assert_eq!(open(&shell), (false, false, false));
        shell.run_command(PRINT, "", &mut ask);
        assert!(shell.exchange.mesh.is_none(), "there is nothing to print");
        let doc = shell.app.documents.active_mut().unwrap();
        build(doc.design_mut());
        shell.run_command(PRINT, "", &mut ask);
        frame(&mut shell);
        let form = shell.exchange.mesh.as_ref().unwrap();
        assert_eq!(form.settings.preparation, Preparation::Print);
    }

    #[test]
    fn export_names_and_types() {
        assert_eq!(ExportType::Step.named("a"), "a.step");
        assert_eq!(ExportType::Step.named("a.STP"), "a.STP");
        assert_eq!(ExportType::Stl.named("a.step"), "a.step.stl");
        assert_eq!(ExportType::Usd.label(), "USD Files (*.usdz)");
        for ext in OPEN_EXTENSIONS {
            assert!(
                opens(Path::new(&format!("a.{}", ext.to_uppercase()))),
                "{ext}"
            );
        }
        assert!(!opens(Path::new("a.c3d")) && !opens(Path::new("a")));
        // After the archive the list runs by caption.
        let captions: Vec<_> = EXPORT_TYPES[1..].iter().map(|t| t.caption()).collect();
        assert!(captions.is_sorted());
        assert_eq!(colour_name(Rgba::rgb(1, 2, 3)), "Opaque(1,2,3)");
        assert_eq!(
            colour_name(Rgba {
                r: 1,
                g: 2,
                b: 255,
                a: 128
            }),
            "#0102ff80"
        );
        assert_eq!(
            crate::materials::recipe_color("Opaque(255,0,0)"),
            Some(([1., 0., 0.], 255))
        );
        assert_eq!(crate::materials::recipe_color("Opaque(255,0)"), None);
    }
}
