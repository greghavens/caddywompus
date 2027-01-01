//! Sheet features on the active design and a read-only developed view.
use crate::saving::{Ask, Target};
use crate::{
    bodies::BodyMeshes,
    documents::DocId,
    edit_feature::{Inputs, curve_pick, edge_pick, entry_of, face_pick, profile_pick, vertex_pick},
    selection::Selection,
    shell::Shell,
};
use cw_design::{
    Design, EntryKey,
    sheet_metal::{
        BendMode, ContourSize, CornerTreatment, HemSize, HemStyle, LoftForm, LoftedSize, RipEnd,
        RipKind, SheetDefaults, SheetSection, SheetSide, SheetTarget,
    },
};
use cw_translators::formats::{
    flat_pattern::FlatPatternCurves,
    flat_pattern_dxf::{FlatPatternDxfOptions, export_flat_pattern_dxf},
};
use eframe::egui;
use std::rc::Rc;

const HEM: &str = "FusionSheetMetalHemFlangeCommand";
const FLANGE: &str = "FusionSheetMetalFlangeCommand";
const FLAT: &str = "FusionSheetMetalFlatPatternCmd";
pub(crate) const FINISH: &str = "FusionSheetMetalExitFlatPatternCmd";

const LOFT: &str = "FusionSheetMetalLoftCommand";
const RULES: &str = "FusionSheetMetalRulesCommand";
const RULE_LIBRARY: &str = "FusionSheetMetalRulesLibraryCommand";
const UNFOLD: &str = "FusionSheetmetalUnfoldCommand";
const REFOLD: &str = "FusionSheetmetalRefoldCommand";
const JOIN: &str = "FusionJoinByBendCommand";
const RIP: &str = "FusionSheetMetalRipCommand";
const CLOSURE: &str = "FusionSheetMetalCornerCommand";
const SHEET_FILLET: &str = "FusionSheetMetalFilletCommand";
const SHEET_CHAMFER: &str = "FusionSheetMetalChamferCommand";
const FOLD: &str = "SheetMetalFoldCmd";
const JOG: &str = "FusionSheetMetalJogCommand";

/// Whether an id is one of the sheet metal commands.
pub(crate) fn is_command(id: &str) -> bool {
    matches!(
        id,
        FLANGE
            | LOFT
            | HEM
            | FOLD
            | JOG
            | RULES
            | RULE_LIBRARY
            | SHEET_FILLET
            | SHEET_CHAMFER
            | RIP
            | JOIN
            | CLOSURE
            | FLAT
            | FINISH
            | UNFOLD
            | REFOLD
    )
}

#[derive(Clone, Copy)]
enum Operation {
    Flange,
    /// The selection of an unfold being edited (a new one applies at once).
    Unfold,
    Rip,
    Join,
    Loft(LoftForm),
    Hem(HemStyle),
    Bend(BendMode),
    Corners(CornerTreatment),
    Closure {
        overlap: bool,
    },
    Rules {
        library: bool,
    },
}
impl Operation {
    fn command(self) -> &'static str {
        match self {
            Self::Flange => FLANGE,
            Self::Unfold => UNFOLD,
            Self::Rip => RIP,
            Self::Join => JOIN,
            Self::Loft(_) => LOFT,
            Self::Rules { library: true } => RULE_LIBRARY,
            Self::Rules { library: false } => RULES,
            Self::Closure { .. } => CLOSURE,
            Self::Hem(_) => HEM,
            Self::Bend(BendMode::Jog) => JOG,
            Self::Bend(_) => FOLD,
            Self::Corners(CornerTreatment::Fillet) => SHEET_FILLET,
            Self::Corners(CornerTreatment::Chamfer) => SHEET_CHAMFER,
        }
    }
}
pub(crate) struct Flange {
    document: DocId,
    operation: Operation,
    presets: Vec<SheetDefaults>,
    library: Option<cw_design::sheet_rules::SheetMetalRules>,
    selected_rule: String,
    gap: String,
    fraction: String,
    setback: String,
    tangent: bool,
    gauge: String,
    facet: String,
    radius: String,
    side: SheetSide,
    height: String,
    angle: String,
    flip: bool,
    symmetric: bool,
}
pub(crate) struct FlatView {
    doc: DocId,
    revision: u64,
    /// The solid slot of the folded sheet.
    body: usize,
    feature: SheetTarget,
    face: Option<usize>,
    /// The component owning the saved flat pattern; `None` for an unsaved development.
    component: Option<cw_design::ComponentKey>,
    /// Whether the pattern has a centre-line body and an extent-line body.
    lines: (bool, bool),
    meshes: Rc<BodyMeshes>,
}

/// The light bulbs of a flat pattern's centre-line and extent-line bodies: on without a
/// saved pattern.
fn line_bulbs(d: &Design, component: Option<cw_design::ComponentKey>) -> (bool, bool) {
    component.map_or((true, true), |c| {
        let bulb = |extent| {
            d.flat_pattern_lines_light_bulb(c, extent)
                .ok()
                .flatten()
                .unwrap_or(true)
        };
        (bulb(false), bulb(true))
    })
}

/// The flat view's meshes: the flat body, then the centre-line body and the extent-line
/// body whose light bulbs are on.
fn flat_meshes(
    pattern: &cw_design::sheet_metal::FlatPattern,
    body: usize,
    bulbs: (bool, bool),
) -> BodyMeshes {
    let mut meshes = BodyMeshes::build(std::slice::from_ref(pattern.flat_body()));
    let centre = pattern.bend_lines_body().filter(|_| bulbs.0);
    let extent = pattern.extent_lines_body().cloned().filter(|_| bulbs.1);
    for lines in [centre, extent].into_iter().flatten() {
        let line_mesh = BodyMeshes::build(std::slice::from_ref(&lines));
        let first = meshes.edges.len();
        meshes.edges.extend(line_mesh.edges);
        meshes
            .edge_ids
            .extend(line_mesh.edge_ids.into_iter().map(|id| first + id));
    }
    for f in &mut meshes.faces {
        f.body = body;
    }
    meshes.edge_bodies = vec![body; meshes.edges.len()];
    meshes.vertex_bodies.fill(body);
    meshes
}
#[derive(Default)]
struct Picks {
    profiles: Vec<(EntryKey, usize)>,
    edges: Vec<(usize, usize)>,
    outline: Vec<RipEnd>,
    path: Vec<(EntryKey, usize)>,
    faces: Vec<(usize, usize)>,
    solids: Vec<usize>,
}
impl Picks {
    fn capture(shell: &Shell) -> Self {
        let mut picks = Self {
            profiles: shell.selected_profiles(),
            path: shell.selected_sketch_path(),
            solids: shell.selected_bodies(),
            ..Self::default()
        };
        if let Some(doc) = shell.app.documents.active() {
            for selection in doc.selection.iter() {
                let Some((kind, rest)) = selection.entity.id().split_once(':') else {
                    continue;
                };
                let Some((body, slot)) = rest.split_once(':') else {
                    continue;
                };
                let (Ok(body), Ok(slot)) = (body.parse(), slot.parse()) else {
                    continue;
                };
                match kind {
                    "edge" => {
                        picks.edges.push((body, slot));
                        picks.outline.push(RipEnd::Edge(slot));
                    }
                    "vertex" => picks.outline.push(RipEnd::Vertex(slot)),
                    "face" => picks.faces.push((body, slot)),
                    _ => {}
                }
            }
        }
        picks
    }
    fn loft_sections(&self, d: &Design) -> Result<[(EntryKey, SheetSection); 2], String> {
        match (self.profiles.as_slice(), self.path.as_slice()) {
            ([(a, i), (b, j)], []) => Ok([
                (*a, SheetSection::Profile(*i)),
                (*b, SheetSection::Profile(*j)),
            ]),
            ([], [_, ..]) => {
                let mut sections: Vec<(EntryKey, Vec<usize>)> = Vec::new();
                for &(sketch, i) in &self.path {
                    if let Some((_, chain)) = sections.iter_mut().find(|(key, _)| *key == sketch) {
                        chain.push(i);
                    } else {
                        sections.push((sketch, vec![i]));
                    }
                }
                let mut sections: [(EntryKey, Vec<usize>); 2] = sections
                    .try_into()
                    .map_err(|_| "Select open paths in two sketches")?;
                for (key, chain) in &mut sections {
                    if let [seed] = chain.as_slice() {
                        *chain = d
                            .sketch_path(*key, *seed, true)
                            .map_err(|e| e.message().to_owned())?;
                    }
                }
                Ok(sections.map(|(sketch, chain)| (sketch, SheetSection::Chain(chain))))
            }
            _ => Err("Select two closed profiles or two open paths".into()),
        }
    }

    fn apply(&self, d: &mut Design, fields: &Flange, unit: &str) -> Result<(), String> {
        if matches!(fields.operation, Operation::Rules { .. }) {
            let component = d.active_component();
            if d.component_sheet_metal_rule(component)
                .map_err(|e| e.message().to_owned())?
                .as_deref()
                != Some(&fields.selected_rule)
            {
                let library = fields.library.as_ref().ok_or("missing rule collection")?;
                d.assign_sheet_preset(component, &fields.selected_rule, library)
                    .map_err(|e| e.message().to_owned())?;
            }
            return Ok(());
        }
        if matches!(fields.operation, Operation::Unfold) {
            return self.change_bends(d, UNFOLD);
        }
        let distance = |text: &str| {
            let text = text.trim();
            if text.parse::<f64>().is_ok() {
                format!("{text} {unit}")
            } else {
                text.to_owned()
            }
        };
        if !self.path.is_empty() && (!self.profiles.is_empty() || !self.edges.is_empty()) {
            return Err("Select a profile, an open sketch path, or sheet edges".into());
        }
        let angle = fields.angle.trim();
        let degrees = if angle.parse::<f64>().is_ok() {
            format!("{angle} deg")
        } else {
            angle.to_owned()
        };
        if let Operation::Loft(forming) = fields.operation {
            let sections = self.loft_sections(d)?;
            let text = fields.facet.trim();
            let limit = match forming {
                LoftForm::Count | LoftForm::Die => text.to_owned(),
                LoftForm::Angle if text.parse::<f64>().is_ok() => format!("{text} deg"),
                LoftForm::Angle => text.to_owned(),
                LoftForm::Chord | LoftForm::Distance => distance(text),
            };
            let size = LoftedSize {
                thickness: &distance(&fields.gauge),
                radius: &distance(&fields.radius),
                side: fields.side,
                forming,
                limit: &limit,
            };
            return d
                .add_lofted_flange(sections, size)
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        if matches!(fields.operation, Operation::Join) {
            let [(one, a), (two, b)] = self.edges.as_slice() else {
                return Err("Select a free edge on each sheet".into());
            };
            let pick = |body| d.sheet_target(body).map_err(|e| e.message().to_owned());
            let first = (pick(*one)?, *a);
            let other = (pick(*two)?, *b);
            return d
                .join_sheets(first, other, &distance(&fields.radius))
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        if matches!(fields.operation, Operation::Rip) {
            let (_, source) = self.sheet(d)?;
            let cut = match (self.faces.as_slice(), self.outline.as_slice()) {
                ([(_, face)], []) => RipKind::Face(*face),
                ([], [RipEnd::Edge(edge)]) => RipKind::Along(*edge),
                ([], [a, b]) => RipKind::Between(*a, *b),
                _ => {
                    return Err(
                        "Select one face, a bend edge, or two points on the sheet boundary".into(),
                    );
                }
            };
            return d
                .add_sheet_rip(
                    source,
                    cut,
                    &distance(&fields.gap),
                    [&distance(&fields.height), &distance(&fields.setback)],
                )
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        if let Operation::Closure { overlap } = fields.operation {
            let [(_, a), (_, b)] = self.edges.as_slice() else {
                return Err("Select the leading and mating side edges of two flanges".into());
            };
            let (_, source) = self.sheet(d)?;
            let alignment = overlap.then_some((fields.fraction.trim(), fields.flip));
            return d
                .add_corner_closure(source, [*a, *b], &distance(&fields.gap), alignment)
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        if let Operation::Corners(kind) = fields.operation {
            if self.edges.is_empty() || !self.faces.is_empty() || !self.profiles.is_empty() {
                return Err("Select thickness edges on one sheet".into());
            }
            let (_, source) = self.sheet(d)?;
            let edges: Vec<_> = self.edges.iter().map(|&(_, edge)| edge).collect();
            return d
                .add_sheet_corners(source, &edges, kind, &distance(&fields.radius))
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        if let Operation::Bend(mode) = fields.operation {
            let ([(body, face)], [line]) = (self.faces.as_slice(), self.path.as_slice()) else {
                return Err("Select a stationary face and one sketch line on it".into());
            };
            let source = d.sheet_target(*body).map_err(|e| e.message().to_owned())?;
            let offset = (mode == BendMode::Jog).then(|| distance(&fields.height));
            return d
                .add_sheet_bend(source, *face, *line, &degrees, mode, offset.as_deref())
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        if let Operation::Hem(style) = fields.operation {
            let [(body, edge)] = self.edges.as_slice() else {
                return Err("Select one straight edge of a sheet".into());
            };
            let seed = d.sheet_target(*body).map_err(|e| e.message().to_owned())?;
            let size = HemSize {
                style,
                length: &distance(&fields.height),
                radius: &distance(&fields.radius),
                gap: &distance(&fields.gap),
                setback: &distance(&fields.setback),
                angle: &degrees,
                flipped: fields.flip,
                tangent: fields.tangent,
            };
            return d
                .add_hem(seed, *edge, size)
                .map(|_| ())
                .map_err(|e| e.message().to_owned());
        }
        let result = match (self.profiles.as_slice(), self.edges.as_slice()) {
            ([], []) if !self.path.is_empty() => {
                let (sketch, seed) = self.path[0];
                if !self.path.iter().all(|p| p.0 == sketch) {
                    return Err("Select a path on one sketch".into());
                }
                let chain = if self.path.len() == 1 {
                    d.sketch_path(sketch, seed, true)
                        .map_err(|e| e.message().to_owned())?
                } else {
                    self.path.iter().map(|p| p.1).collect()
                };
                let input = ContourSize {
                    height: &distance(&fields.height),
                    thickness: &distance(&fields.gauge),
                    radius: &distance(&fields.radius),
                    side: fields.side,
                    symmetric: fields.symmetric,
                };
                d.add_contour_flange(sketch, &chain, input)
            }

            ([(sketch, i)], []) => d.add_base_flange(
                *sketch,
                *i,
                &distance(&fields.gauge),
                &distance(&fields.radius),
                fields.side,
            ),
            ([], [(b, _), ..]) if self.edges.iter().all(|(body, _)| body == b) => {
                let source = d.sheet_target(*b).map_err(|e| e.message().to_owned())?;
                let slots: Vec<_> = self.edges.iter().map(|e| e.1).collect();
                d.add_edge_flange(
                    source,
                    &slots,
                    &distance(&fields.height),
                    &degrees,
                    fields.flip,
                )
            }
            _ => return Err("Select a profile, an open sketch path, or edges of one sheet".into()),
        };
        result.map(|_| ()).map_err(|e| e.message().to_owned())
    }

    fn sheet(&self, d: &Design) -> Result<(usize, SheetTarget), String> {
        let body = match self.solids.as_slice() {
            [i] => *i,
            [] => {
                let mut candidates = d
                    .solid_body_keys()
                    .into_keys()
                    .filter(|&i| d.sheet_target(i).is_ok());
                let Some(i) = candidates.next() else {
                    return Err("Select a sheet metal body".into());
                };
                if candidates.next().is_some() {
                    return Err("Select one sheet metal body".into());
                }
                i
            }
            _ => return Err("Select one sheet metal body".into()),
        };
        let source = d.sheet_target(body).map_err(|e| e.message().to_owned())?;
        Ok((body, source))
    }

    fn change_bends(&self, d: &mut Design, id: &str) -> Result<(), String> {
        let (body, source) = self.sheet(d)?;
        let result = if id == REFOLD {
            d.add_refold(source)
        } else {
            let solids = d.solid_bodies();
            let sheet = solids.get(body).ok_or("Missing sheet")?;
            let faces = sheet.faces();
            let mut stationary = None;
            let mut bends = Vec::new();
            for &(_, index) in &self.faces {
                let face = faces
                    .get(index)
                    .and_then(|&key| sheet.face(key))
                    .ok_or("Missing sheet face")?;
                if matches!(&face.surface, cw_geom::Surface::Plane(_)) {
                    if stationary.replace(index).is_some() {
                        return Err("Select one stationary face".into());
                    }
                } else {
                    bends.push(index);
                }
            }
            d.add_unfold(
                source,
                stationary.ok_or("Select a stationary face and optionally bend faces")?,
                &bends,
            )
        };
        result.map(|_| ()).map_err(|e| e.message().to_owned())
    }
    fn target(&self, d: &Design) -> Result<(usize, SheetTarget, Option<usize>), String> {
        let (body, source) = self.sheet(d)?;
        if self.faces.len() > 1 {
            return Err("Select one stationary face".into());
        }
        let face = self.faces.first().map(|f| f.1);
        Ok((body, source, face))
    }
    fn pattern_target(
        &self,
        d: &Design,
    ) -> Result<(usize, SheetTarget, Option<usize>, bool), String> {
        let saved = d
            .flat_pattern_selection(d.active_component())
            .map_err(|e| e.message().to_owned())?;
        if let Some((slot, source, face)) = saved {
            if self.solids.iter().any(|&body| body != slot) {
                return Err(
                    "This component already has a flat pattern for a different sheet".into(),
                );
            }
            return Ok((slot, source, face, true));
        }
        let (slot, source, face) = self.target(d)?;
        Ok((slot, source, face, false))
    }

    fn unfold(&self, d: &mut Design, doc: DocId) -> Result<FlatView, String> {
        let (body, source, face, saved) = self.pattern_target(d)?;
        let pattern = if saved {
            d.flange_flat_pattern(source, face)
        } else {
            let key = *d.solid_body_keys().get(&body).ok_or("Missing sheet")?;
            d.create_flat_pattern(key, face)
        }
        .map_err(|e| e.message().to_owned())?;
        // Unfolding saves the pattern in the sheet's component when it has none yet.
        let component = d.solid_body_components().get(body).copied();
        let meshes = flat_meshes(&pattern, body, line_bulbs(d, component));
        Ok(FlatView {
            doc,
            revision: d.state_revision(),
            body,
            feature: source,
            face,
            component,
            lines: (
                pattern.bend_lines_body().is_some(),
                pattern.extent_lines_body().is_some(),
            ),
            meshes: Rc::new(meshes),
        })
    }
}

fn hem_rows(
    ui: &mut egui::Ui,
    style: &mut HemStyle,
    length: &mut String,
    radius: &mut String,
    gap: &mut String,
    angle: &mut String,
    setback: &mut String,
) {
    let choices = [
        (HemStyle::Flat, "Flat"),
        (HemStyle::Open, "Open"),
        (HemStyle::Rolled, "Rolled"),
        (HemStyle::Rope, "Rope"),
        (HemStyle::Teardrop, "Teardrop"),
        (HemStyle::Double, "Double"),
    ];
    ui.label("Type");
    egui::ComboBox::from_id_salt("hem-type")
        .selected_text(format!("{style:?}"))
        .show_ui(ui, |ui| {
            for (kind, name) in choices {
                ui.selectable_value(style, kind, name);
            }
        });
    ui.end_row();
    let mut field = |name: &str, v: &mut String| {
        ui.label(name);
        ui.text_edit_singleline(v);
        ui.end_row();
    };
    if *style != HemStyle::Rolled {
        field("Length", length)
    }
    if !matches!(style, HemStyle::Flat | HemStyle::Rolled) {
        field("Gap", gap)
    }
    if matches!(
        style,
        HemStyle::Rolled | HemStyle::Teardrop | HemStyle::Rope
    ) {
        field("Radius", radius)
    }
    if *style == HemStyle::Rolled {
        field("Angle", angle)
    }
    if *style == HemStyle::Double {
        field("Setback", setback)
    }
}

/// A flat-pattern export file type, in the order the dialog offers them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum FlatFileType {
    Dxf,
    Step,
    Dwg,
}

impl FlatFileType {
    /// The text the dialog shows.
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Dxf => "DXF",
            Self::Step => "STEP",
            Self::Dwg => "DWG",
        }
    }

    /// The file-name extensions the type accepts, the first one offered by the save
    /// dialog.
    pub(crate) fn extensions(self) -> &'static [&'static str] {
        match self {
            Self::Dxf => &["dxf"],
            Self::Step => &["stp", "step"],
            Self::Dwg => &["dwg"],
        }
    }

    /// The save dialog's filter name.
    fn filter(self) -> &'static str {
        match self {
            Self::Dxf => "DXF files (*.dxf)",
            Self::Step => "STEP files (*.stp *.step)",
            Self::Dwg => "DWG files (*.dwg)",
        }
    }

    /// The message id and text of a file name whose extension is not the type's.
    pub(crate) fn extension_error(self) -> (&'static str, &'static str) {
        match self {
            Self::Dxf => (
                "FailedToExportFlatPatternDXF",
                "The flat pattern was not exported: a DXF file name must end in .dxf.",
            ),
            Self::Step => (
                "FailedToExportFlatPatternSTEP",
                "The flat pattern was not exported: a STEP file name must end in .stp or .step.",
            ),
            Self::Dwg => (
                "FailedToExportFlatPatternDWG",
                "The flat pattern was not exported: a DWG file name must end in .dwg.",
            ),
        }
    }

    /// Whether the type writes the 2D drawing (DXF or DWG) and so takes the units, spline
    /// and bend-line inputs; STEP hides them.
    pub(crate) fn is_drawing(self) -> bool {
        self != Self::Step
    }
}

/// The units the flat-pattern export offers (id, text): the design's unit systems in
/// order, the custom one replaced by the yard, micron, hectometer, mile and mil.
pub(crate) const FLAT_UNITS: [(&str, &str); 10] = [
    ("MmMKS", "Millimeter"),
    ("CmMKS", "Centimeter"),
    ("MMKS", "Meter"),
    ("InchImperial", "Inch"),
    ("Imperial", "Foot"),
    ("yard", "Yard"),
    ("micron", "Micron"),
    ("hectometer", "Hectometer"),
    ("mile", "Mile"),
    ("mil", "Mil"),
];

/// The warning (message id `nauticalMileNotSupportedWarning`) of a design whose custom
/// length unit is the nautical mile.
pub(crate) const NAUTICAL_MILE_WARNING: &str = "The design's length unit (nauticalMile) has no DXF unit, so the export unit is set to centimetres.";

/// The Export Flat Pattern dialog while open.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct FlatExport {
    pub(crate) document: DocId,
    /// The flat pattern name (read-only): the flat-pattern feature's name.
    pub(crate) name: String,
    /// The file name the save dialog starts with: the design's name.
    pub(crate) file_name: String,
    /// The file types offered: DXF and STEP, and DWG when the unified 2D export is on.
    pub(crate) types: Vec<FlatFileType>,
    pub(crate) file_type: FlatFileType,
    /// Splines to polylines (off).
    pub(crate) splines: bool,
    /// The approximation tolerance as typed; it starts as 0.01 cm in the design's length
    /// unit, written in full.
    pub(crate) tolerance: String,
    /// The tolerance's starting text: while `tolerance` still reads this, the export uses
    /// the default 0.01 cm itself, not its display.
    pub(crate) initial_tolerance: String,
    /// The design's length unit, in which a bare tolerance number is read (the input is
    /// set up with the design's length unit).
    pub(crate) length_unit: String,
    /// The selected unit's id (one of [`FLAT_UNITS`]), empty when none is selected.
    pub(crate) unit: String,
    /// Center lines.
    pub(crate) centre: bool,
    /// Extent lines.
    pub(crate) extent: bool,
    /// The warning raised when the dialog opened: a `Custom` unit system whose length
    /// unit is the nautical mile, which DXF cannot hold, starts the export in centimetres.
    pub(crate) warning: Option<String>,
}

impl FlatExport {
    /// The spline tolerance in centimetres: exactly the default 0.01 while the text is
    /// unchanged, else the typed length, which has to be above zero (the input's
    /// exclusive minimum).
    fn tolerance_value(&self, design: &Design) -> Result<f64, String> {
        if self.tolerance == self.initial_tolerance {
            return Ok(0.01);
        }
        let value = design
            .evaluate_expression(&self.tolerance, &self.length_unit)
            .map_err(|e| e.message().to_owned())?;
        if value > 0.0 {
            Ok(value)
        } else {
            Err("The tolerance must be greater than zero".to_owned())
        }
    }
}

impl Shell {
    /// The flat pattern being exported: the open flat view's, else the picked one.
    fn flat_pattern(&self) -> Result<cw_design::sheet_metal::FlatPattern, String> {
        let doc = self
            .app
            .documents
            .active()
            .ok_or("Open a sheet metal design")?;
        let (key, face) =
            if let Some(flat) = self.flat_view.as_ref().filter(|_| self.in_flat_pattern()) {
                (flat.feature, flat.face)
            } else {
                let picks = Picks::capture(self);
                let (_, key, face, _) = picks.pattern_target(doc.design())?;
                (key, face)
            };
        let flat = doc
            .design()
            .flange_flat_pattern(key, face)
            .map_err(|e| e.message().to_owned())?;
        Ok(flat)
    }

    /// The curves of the flat pattern being exported.
    fn flat_curves(&self) -> Result<FlatPatternCurves, String> {
        FlatPatternCurves::from_flat_pattern(&self.flat_pattern()?, &[]).map_err(|e| e.to_string())
    }

    /// The dialog with the command's starting values for the active design's flat
    /// pattern: DXF, no spline conversion at 0.01 cm, the design's unit (a custom
    /// system's by its length unit), and each bend-line switch on when that bend-line body
    /// exists and its light bulb is on.
    fn flat_export_defaults(&self) -> Result<FlatExport, String> {
        let pattern = self.flat_pattern()?;
        let doc = self
            .app
            .documents
            .active()
            .ok_or("Open a sheet metal design")?;
        let unit = crate::grid_dialogs::active_unit(self).unit();
        let owner = self
            .flat_view
            .as_ref()
            .filter(|_| self.in_flat_pattern())
            .map_or_else(
                || {
                    let d = doc.design();
                    d.flat_pattern_selection(d.active_component())
                        .ok()
                        .flatten()
                        .and(Some(d.active_component()))
                },
                |v| v.component,
            );
        let bulbs = line_bulbs(doc.design(), owner);
        // Shown to 15 significant digits, which drops the unit conversion's last-bit noise
        // without rounding a small value away.
        let shown: f64 = format!("{:.14e}", unit.from_internal(0.01))
            .parse()
            .unwrap_or(0.0);
        let tolerance = format!("{shown} {unit}");
        let mut types = vec![FlatFileType::Dxf, FlatFileType::Step];
        if self
            .app
            .preferences
            .feature(crate::preferences::UNIFIED_2D_EXPORT)
        {
            types.push(FlatFileType::Dwg);
        }
        let selected = cw_translators::formats::flat_pattern_dxf::unified_unit_id(
            &self.flat_options(doc.design()),
        );
        Ok(FlatExport {
            document: doc.id(),
            name: pattern.name().to_owned(),
            // The save picker starts from the flat pattern's own name, as the read-only
            // name field shows it.
            file_name: pattern.name().to_owned(),
            types,
            file_type: FlatFileType::Dxf,
            splines: false,
            initial_tolerance: tolerance.clone(),
            length_unit: unit.to_string(),
            tolerance,
            unit: FLAT_UNITS
                .iter()
                .find(|(id, _)| *id == selected)
                .map_or(String::new(), |(id, _)| (*id).to_owned()),
            centre: pattern.bend_lines_body().is_some() && bulbs.0,
            extent: pattern.extent_lines_body().is_some() && bulbs.1,
            warning: (self
                .flat_options(doc.design())
                .custom_length_unit
                .as_deref()
                == Some("nauticalMile"))
            .then(|| NAUTICAL_MILE_WARNING.to_owned()),
        })
    }

    /// The export options of `design` with the request's defaults.
    fn flat_options(&self, design: &Design) -> FlatPatternDxfOptions {
        let system = design.unit_system();
        FlatPatternDxfOptions {
            active_unit_system: system.id().to_owned(),
            custom_length_unit: (system == cw_units::UnitSystem::Custom).then(|| {
                cw_translators::design_export::length_unit_name(design.distance_display_units())
                    .to_owned()
            }),
            ..Default::default()
        }
    }

    /// Exports the active flat pattern to `path` as the dialog's `form` asks.
    fn export_flat(
        &self,
        path: &std::path::Path,
        form: &FlatExport,
    ) -> Result<Option<&'static str>, String> {
        let extension = path
            .extension()
            .and_then(|e| e.to_str())
            .map(str::to_lowercase)
            .unwrap_or_default();
        if !form.file_type.extensions().contains(&extension.as_str()) {
            return Err(form.file_type.extension_error().1.to_owned());
        }
        let doc = self
            .app
            .documents
            .active()
            .ok_or("Open a sheet metal design")?;
        if form.file_type == FlatFileType::Step {
            return self.export_flat_step(path).map(|()| None);
        }
        let curves = self.flat_curves()?;
        let tolerance = if form.splines {
            form.tolerance_value(doc.design())?
        } else {
            0.01
        };
        let options = FlatPatternDxfOptions {
            export_units: form.unit.clone(),
            spline_to_polyline: form.splines,
            spline_to_polyline_tolerance: tolerance,
            include_center_line: form.centre,
            include_extent_line: form.extent,
            ..self.flat_options(doc.design())
        };
        if self
            .app
            .preferences
            .feature(crate::preferences::UNIFIED_2D_EXPORT)
        {
            cw_translators::formats::flat_pattern_dxf::export_flat_pattern_unified(
                path, &curves, &options,
            )
        } else {
            export_flat_pattern_dxf(path, &curves, &options).map(|()| None)
        }
        .map_err(|e| e.to_string())
    }

    /// The flat pattern as STEP.
    fn export_flat_step(&self, path: &std::path::Path) -> Result<(), String> {
        let flat = self.flat_pattern()?;
        cw_translators::requests::export_flat_pattern_step(
            &flat,
            path,
            &cw_translators::requests::StepSaveOptions::default(),
            &cw_translators::requests::Preferences::default(),
        )
        .map_err(|e| e.to_string())
    }

    /// Runs the export to `path`, reporting the outcome in the status line.
    fn finish_flat_export(&mut self, target: Target, form: &FlatExport, ask: Ask<'_>) {
        let path = target.path.clone();
        let written = target.write(ask, |p| self.export_flat(p, form));
        self.status = match written.map(|(unit, _)| unit) {
            Ok(None) => format!("Exported {}", path.display()),
            Ok(Some(_)) => format!(
                "Exported {} in centimetres: DXF has no nautical-mile unit",
                path.display()
            ),
            Err(e) => e,
        };
        if let Some(warning) = &form.warning {
            self.status = format!("{} {warning}", self.status);
        }
    }

    /// Export Flat Pattern: with a path (from a script), the dialog's starting values are
    /// exported there; otherwise the dialog opens.
    pub(crate) fn export_flat_command(&mut self, argument: &str) {
        let form = match self.flat_export_defaults() {
            Ok(form) => form,
            Err(e) => {
                self.status = e;
                return;
            }
        };
        if argument.is_empty() {
            if let Some(warning) = &form.warning {
                self.status.clone_from(warning);
            }
            self.flat_export = Some(form);
        } else {
            let target = Target::from(std::path::PathBuf::from(argument));
            self.finish_flat_export(target, &form, &mut |_| false);
        }
    }

    /// The Export Flat Pattern dialog: on OK the save dialog asks for the file, offering
    /// the chosen type's extension, and the export runs.
    pub(crate) fn flat_export_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut form) = self.flat_export.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(form.document)
            || ctx.input(|i| i.key_pressed(egui::Key::Escape))
        {
            return;
        }
        let id = "ExportFlatPatternCmd";
        let mut accept = false;
        let mut cancel = false;
        egui::Window::new(egui::RichText::new("EXPORT FLAT PATTERN").size(11.))
            .id(egui::Id::unique(id))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                egui::Grid::new(id)
                    .num_columns(2)
                    .spacing([12., 6.])
                    .show(ui, |ui| {
                        ui.label("Flat pattern name");
                        ui.add_enabled(false, egui::TextEdit::singleline(&mut form.name));
                        ui.end_row();
                        ui.label("File type");
                        egui::ComboBox::from_id_salt("flat-export-type")
                            .selected_text(form.file_type.label())
                            .show_ui(ui, |ui| {
                                for t in form.types.clone() {
                                    ui.selectable_value(&mut form.file_type, t, t.label());
                                }
                            });
                        ui.end_row();
                        if form.file_type.is_drawing() {
                            ui.label("Splines to polylines");
                            ui.checkbox(&mut form.splines, "");
                            ui.end_row();
                            if form.splines {
                                ui.label("Tolerance");
                                ui.text_edit_singleline(&mut form.tolerance);
                                ui.end_row();
                            }
                            ui.label("Units");
                            let shown = FLAT_UNITS
                                .iter()
                                .find(|(u, _)| *u == form.unit)
                                .map_or("", |(_, t)| *t);
                            egui::ComboBox::from_id_salt("flat-export-units")
                                .selected_text(shown)
                                .show_ui(ui, |ui| {
                                    for (u, t) in FLAT_UNITS {
                                        ui.selectable_value(&mut form.unit, u.to_owned(), t);
                                    }
                                });
                            ui.end_row();
                        }
                    });
                if form.file_type.is_drawing() {
                    ui.collapsing("Visible geometry", |ui| {
                        ui.checkbox(&mut form.centre, "Center lines");
                        ui.checkbox(&mut form.extent, "Extent lines");
                    });
                }
                let valid = !(form.file_type.is_drawing() && form.splines)
                    || self
                        .app
                        .documents
                        .active()
                        .is_some_and(|doc| form.tolerance_value(doc.design()).is_ok());
                ui.horizontal(|ui| {
                    accept = ui.add_enabled(valid, egui::Button::new("OK")).clicked();
                    cancel = ui.button("Cancel").clicked();
                });
            });
        if cancel {
            return;
        }
        if !accept {
            self.flat_export = Some(form);
            return;
        }
        let extensions = form.file_type.extensions();
        let Some(path) = rfd::FileDialog::new()
            .set_title("Export Flat Pattern")
            .add_filter(form.file_type.filter(), extensions)
            .set_file_name(format!("{}.{}", form.file_name, extensions[0]))
            .save_file()
        else {
            return;
        };
        self.finish_flat_export(path.into(), &form, &mut crate::saving::confirm);
    }
    pub(crate) fn in_flat_pattern(&self) -> bool {
        self.flat_view.as_ref().is_some_and(|v| {
            self.app
                .documents
                .active()
                .is_some_and(|doc| doc.id() == v.doc && doc.design().state_revision() == v.revision)
        })
    }
    /// Rebuilds the open flat view after a display-only change (a light bulb) moved the
    /// design's revision, so the view stays open with the current visibility.
    pub(crate) fn refresh_flat_view(&mut self) {
        let Some(view) = self.flat_view.as_mut() else {
            return;
        };
        let Some(doc) = self.app.documents.get(view.doc) else {
            return;
        };
        let d = doc.design();
        if let Ok(pattern) = d.flange_flat_pattern(view.feature, view.face) {
            view.meshes = Rc::new(flat_meshes(
                &pattern,
                view.body,
                line_bulbs(d, view.component),
            ));
            view.revision = d.state_revision();
        }
    }

    /// The flat view's bend-line bodies for the browser: the owning component and
    /// whether each body (centre lines, extent lines) exists.
    pub(crate) fn flat_browser_lines(&self) -> Option<(cw_design::ComponentKey, (bool, bool))> {
        self.flat_view
            .as_ref()
            .filter(|_| self.in_flat_pattern())
            .and_then(|v| Some((v.component?, v.lines)))
    }

    pub(crate) fn flat_meshes(&self) -> Option<Rc<BodyMeshes>> {
        self.flat_view
            .as_ref()
            .filter(|_| self.in_flat_pattern())
            .map(|v| Rc::clone(&v.meshes))
    }
    /// Runs a sheet metal command; returns whether `id` is one.
    pub(crate) fn run_sheet_command(&mut self, id: &str) -> bool {
        if !is_command(id) {
            return false;
        }
        let Some(doc) = self.app.documents.active() else {
            return true;
        };
        match id {
            FLANGE | LOFT | HEM | FOLD | JOG | RULES | RULE_LIBRARY | SHEET_FILLET
            | SHEET_CHAMFER | CLOSURE | RIP | JOIN => {
                if self.in_flat_pattern() {
                    return true;
                }
                let defaults = match doc.design().sheet_defaults() {
                    Ok(defaults) => defaults,
                    Err(e) => {
                        self.status = e.message().to_owned();
                        return true;
                    }
                };
                let mut library = None;
                let presets = if matches!(id, RULES | RULE_LIBRARY) {
                    let source = match &self.services {
                        None => cw_design::sheet_rules::SheetMetalRules::library(),
                        Some(services) => match services.manager.borrow().sheet_library() {
                            Ok(rules) => rules,
                            Err(e) => {
                                self.status = e;
                                return true;
                            }
                        },
                    };
                    let presets = (|| {
                        let mut choices = Design::sheet_presets(&source)?;
                        if id == RULES {
                            let set = doc.design().sheet_rules()?;
                            for local in Design::sheet_presets(set.collection())? {
                                if let Some(old) = choices.iter_mut().find(|p| p.name == local.name)
                                {
                                    *old = local;
                                } else {
                                    choices.push(local);
                                }
                            }
                        }
                        Ok::<_, cw_design::DesignError>(choices)
                    })();
                    library = Some(source);
                    match presets {
                        Ok(rules) => rules,
                        Err(e) => {
                            self.status = e.message().to_owned();
                            return true;
                        }
                    }
                } else {
                    Vec::new()
                };
                let length = |v: f64| format!("{v} cm");
                self.sheet_dialog = Some(Flange {
                    library,
                    presets,
                    selected_rule: defaults.name,
                    document: doc.id(),
                    operation: match id {
                        RULES | RULE_LIBRARY => Operation::Rules {
                            library: id == RULE_LIBRARY,
                        },
                        LOFT => Operation::Loft(LoftForm::Count),
                        HEM => Operation::Hem(HemStyle::Flat),
                        FOLD => Operation::Bend(BendMode::Center),
                        JOG => Operation::Bend(BendMode::Jog),
                        SHEET_FILLET => Operation::Corners(CornerTreatment::Fillet),
                        SHEET_CHAMFER => Operation::Corners(CornerTreatment::Chamfer),
                        RIP => Operation::Rip,
                        JOIN => Operation::Join,
                        CLOSURE => Operation::Closure { overlap: false },
                        _ => Operation::Flange,
                    },
                    gap: if matches!(id, CLOSURE | RIP) {
                        length(defaults.gap)
                    } else {
                        "2 mm".into()
                    },
                    fraction: "0.5".into(),
                    setback: "0 mm".into(),
                    tangent: false,
                    gauge: length(defaults.thickness),
                    facet: "12".into(),
                    radius: match id {
                        HEM => "5 mm".into(),
                        FLANGE | JOIN => length(defaults.radius),
                        _ => "1 mm".into(),
                    },
                    side: SheetSide::Positive,
                    height: if id == RIP { "0 mm" } else { "20 mm" }.into(),
                    angle: if id == HEM { "180 deg" } else { "90 deg" }.into(),
                    flip: false,
                    symmetric: false,
                });
            }
            UNFOLD | REFOLD => {
                if self.in_flat_pattern() {
                    return true;
                }
                let picks = Picks::capture(self);
                if let Some(doc) = self.app.documents.active_mut() {
                    match picks.change_bends(doc.design_mut(), id) {
                        Ok(()) => {
                            doc.selection.clear();
                            self.sheet_dialog = None;
                            self.fit();
                        }
                        Err(message) => self.status = message,
                    }
                }
            }
            FLAT => {
                let picks = Picks::capture(self);
                let id = doc.id();
                let Some(doc) = self.app.documents.active_mut() else {
                    return true;
                };
                match picks.unfold(doc.design_mut(), id) {
                    Ok(view) => {
                        self.flat_view = Some(view);
                        self.sheet_dialog = None;
                        if let Some(doc) = self.app.documents.active_mut() {
                            doc.selection.clear();
                        }
                        self.fit();
                    }
                    Err(e) => self.status = e,
                }
            }
            FINISH => {
                if self.flat_view.take().is_some() {
                    if let Some(doc) = self.app.documents.active_mut() {
                        doc.selection.clear();
                    }
                    self.fit();
                }
            }
            _ => return false,
        }
        true
    }
    pub(crate) fn sheet_dialog_window(&mut self, ctx: &egui::Context, canvas: egui::Rect) {
        let Some(mut fields) = self.sheet_dialog.take() else {
            return;
        };
        if self.app.documents.active_id() != Some(fields.document)
            || ctx.input(|i| i.key_pressed(egui::Key::Escape))
        {
            return;
        }
        let picks = Picks::capture(self);
        let mut accept = false;
        let mut cancel = false;
        let id = fields.operation.command();
        let title = crate::labels::label(id);
        let heading = self.dialog_heading(&title);
        egui::Window::new(egui::RichText::new(heading).size(11.))
            .id(egui::Id::unique(id))
            .collapsible(false)
            .resizable(false)
            .fixed_pos(egui::pos2(canvas.right() - 324., canvas.top() + 4.))
            .default_width(320.)
            .show(ctx, |ui| {
                egui::Grid::new(id)
                    .num_columns(2)
                    .spacing([12., 6.])
                    .show(ui, |ui| {
                        if let Operation::Rules { library } = fields.operation {
                            ui.label("Rule");
                            egui::ComboBox::from_id_salt(id)
                                .selected_text(&fields.selected_rule)
                                .show_ui(ui, |ui| {
                                    for preset in &fields.presets {
                                        ui.selectable_value(
                                            &mut fields.selected_rule,
                                            preset.name.clone(),
                                            &preset.name,
                                        );
                                    }
                                });
                            ui.end_row();
                            if let Some(rule) = fields
                                .presets
                                .iter()
                                .find(|p| p.name == fields.selected_rule)
                            {
                                for (name, cm) in [
                                    ("Thickness", rule.thickness),
                                    ("Bend radius", rule.radius),
                                    ("Gap", rule.gap),
                                ] {
                                    ui.label(name);
                                    ui.label(format!("{} mm", cm * 10.));
                                    ui.end_row();
                                }
                                ui.label("K factor");
                                ui.label(rule.k_factor.to_string());
                                ui.end_row();
                            }
                            if library {
                                ui.label("Apply to");
                                ui.label("Active component");
                                ui.end_row();
                            }
                            return;
                        }
                        if let Operation::Closure { overlap } = &mut fields.operation {
                            ui.label("Wall edges");
                            ui.label(format!("{} / 2", picks.edges.len()));
                            ui.end_row();
                            ui.label("Gap");
                            ui.text_edit_singleline(&mut fields.gap);
                            ui.end_row();
                            ui.label("Alignment");
                            ui.horizontal(|ui| {
                                ui.selectable_value(overlap, false, "Symmetric");
                                ui.selectable_value(overlap, true, "Overlap");
                            });
                            ui.end_row();
                            if *overlap {
                                ui.label("Overlap fraction");
                                ui.text_edit_singleline(&mut fields.fraction);
                                ui.end_row();
                                ui.label("Flip");
                                ui.checkbox(&mut fields.flip, "");
                                ui.end_row();
                            }
                            return;
                        }
                        if matches!(fields.operation, Operation::Unfold) {
                            ui.label("Stationary face and bends");
                            ui.label(picks.faces.len().to_string());
                            ui.end_row();
                            return;
                        }
                        if matches!(fields.operation, Operation::Join) {
                            ui.label("Sheet edges");
                            ui.label(format!("{} / 2", picks.edges.len()));
                            ui.end_row();
                            ui.label("Inside radius");
                            ui.text_edit_singleline(&mut fields.radius);
                            ui.end_row();
                            return;
                        }
                        if matches!(fields.operation, Operation::Rip) {
                            ui.label("Face, bend edge or points");
                            ui.label((picks.outline.len() + picks.faces.len()).to_string());
                            ui.end_row();
                            if picks.faces.is_empty() {
                                ui.label("Gap");
                                ui.text_edit_singleline(&mut fields.gap);
                                ui.end_row();
                                if picks.outline.len() == 2 {
                                    for ((pick, caption), field) in picks
                                        .outline
                                        .iter()
                                        .zip(["Start offset", "End offset"])
                                        .zip([&mut fields.height, &mut fields.setback])
                                    {
                                        if matches!(pick, RipEnd::Edge(_)) {
                                            ui.label(caption);
                                            ui.text_edit_singleline(field);
                                            ui.end_row();
                                        }
                                    }
                                }
                            }
                            return;
                        }
                        if let Operation::Corners(kind) = fields.operation {
                            ui.label("Thickness edges");
                            ui.label(picks.edges.len().to_string());
                            ui.end_row();
                            ui.label(match kind {
                                CornerTreatment::Fillet => "Radius",
                                CornerTreatment::Chamfer => "Distance",
                            });
                            ui.text_edit_singleline(&mut fields.radius);
                            ui.end_row();
                            return;
                        }
                        if let Operation::Bend(mode) = &mut fields.operation {
                            ui.label("Stationary face");
                            ui.label(picks.faces.len().to_string());
                            ui.end_row();
                            ui.label("Bend line");
                            ui.label(picks.path.len().to_string());
                            ui.end_row();
                            ui.label("Angle");
                            ui.text_edit_singleline(&mut fields.angle);
                            ui.end_row();
                            if *mode == BendMode::Jog {
                                ui.label("Offset");
                                ui.text_edit_singleline(&mut fields.height);
                            } else {
                                ui.label("Line position");
                                ui.horizontal(|ui| {
                                    ui.selectable_value(mode, BendMode::Start, "Start");
                                    ui.selectable_value(mode, BendMode::Center, "Center");
                                    ui.selectable_value(mode, BendMode::End, "End");
                                });
                            }
                            ui.end_row();
                            return;
                        }
                        if let Operation::Hem(style) = &mut fields.operation {
                            ui.label("Edge");
                            ui.label(picks.edges.len().to_string());
                            ui.end_row();
                            hem_rows(
                                ui,
                                style,
                                &mut fields.height,
                                &mut fields.radius,
                                &mut fields.gap,
                                &mut fields.angle,
                                &mut fields.setback,
                            );
                            ui.label("Flip");
                            ui.checkbox(&mut fields.flip, "");
                            ui.end_row();
                            ui.label("Tangent to side");
                            ui.checkbox(&mut fields.tangent, "");
                            ui.end_row();
                            return;
                        }
                        ui.label(if id == LOFT {
                            "Sections"
                        } else {
                            "Profile, path or edges"
                        });
                        ui.label(
                            (picks.profiles.len() + picks.edges.len() + picks.path.len())
                                .to_string(),
                        );
                        ui.end_row();
                        if id == LOFT || picks.edges.is_empty() {
                            if let Operation::Loft(mode) = &mut fields.operation {
                                let prior = *mode;
                                let label = |kind: LoftForm| match kind {
                                    LoftForm::Die => "Die form",
                                    LoftForm::Count => "Facet count",
                                    LoftForm::Chord => "Chord tolerance",
                                    LoftForm::Angle => "Facet angle",
                                    LoftForm::Distance => "Facet distance",
                                };
                                ui.label("Forming");
                                egui::ComboBox::from_id_salt("forming")
                                    .selected_text(label(*mode))
                                    .show_ui(ui, |ui| {
                                        for choice in [
                                            LoftForm::Count,
                                            LoftForm::Angle,
                                            LoftForm::Chord,
                                            LoftForm::Distance,
                                            LoftForm::Die,
                                        ] {
                                            ui.selectable_value(mode, choice, label(choice));
                                        }
                                    });
                                ui.end_row();
                                if *mode != prior {
                                    fields.facet = match mode {
                                        LoftForm::Count => "12",
                                        LoftForm::Chord => "0.1 mm",
                                        LoftForm::Angle => "15 deg",
                                        LoftForm::Distance => "5 mm",
                                        LoftForm::Die => "",
                                    }
                                    .into();
                                }
                                if *mode != LoftForm::Die {
                                    ui.label(label(*mode));
                                    ui.text_edit_singleline(&mut fields.facet);
                                    ui.end_row();
                                }
                            } else if !picks.path.is_empty() {
                                ui.label("Distance");
                                ui.text_edit_singleline(&mut fields.height);
                                ui.end_row();
                                ui.label("Symmetric");
                                ui.checkbox(&mut fields.symmetric, "");
                                ui.end_row();
                            }
                            ui.label("Thickness");
                            ui.text_edit_singleline(&mut fields.gauge);
                            ui.end_row();
                            ui.label("Bend Radius");
                            ui.text_edit_singleline(&mut fields.radius);
                            ui.end_row();
                            ui.label("Orientation");
                            ui.horizontal(|ui| {
                                ui.selectable_value(
                                    &mut fields.side,
                                    SheetSide::Positive,
                                    "Side 1",
                                );
                                ui.selectable_value(
                                    &mut fields.side,
                                    SheetSide::Negative,
                                    "Side 2",
                                );
                                ui.selectable_value(
                                    &mut fields.side,
                                    SheetSide::Centered,
                                    "Centered",
                                );
                            });
                            ui.end_row();
                        } else {
                            ui.label("Height");
                            ui.text_edit_singleline(&mut fields.height);
                            ui.end_row();
                            ui.label("Angle");
                            ui.text_edit_singleline(&mut fields.angle);
                            ui.end_row();
                            ui.label("Flip");
                            ui.checkbox(&mut fields.flip, "");
                            ui.end_row();
                        }
                    });
                ui.separator();
                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                    cancel = ui.button("Cancel").clicked();
                    accept = ui.button("OK").clicked();
                });
            });
        if cancel {
            return;
        }
        if accept {
            match self.apply_sheet_dialog(&mut fields) {
                Ok(()) => return,
                Err(msg) => self.status = format!("{title}: {msg}"),
            }
        }
        self.sheet_dialog = Some(fields);
    }

    /// Applies a sheet dialog to the selection; the selection clears when it succeeds.
    /// While a feature is being edited the dialog changes that feature.
    pub(crate) fn apply_sheet_dialog(&mut self, fields: &mut Flange) -> Result<(), String> {
        let picks = Picks::capture(self);
        let unit = crate::grid_dialogs::active_unit(self).unit().to_string();
        let keep = self.kept_roles();
        let doc = self.app.documents.active_mut().ok_or("Open a design")?;
        doc.design_mut()
            .redefine_feature(&keep, |d| picks.apply(d, fields, &unit))?;
        doc.selection.clear();
        Ok(())
    }

    /// Opens the sheet dialog with the inputs of a sheet feature: the entities it was made
    /// from, or `None` for geometry that is not a sheet feature's.
    pub(crate) fn refill_sheet(
        &mut self,
        geometry: &cw_design::geometry::FeatureGeometry,
        inputs: &mut Inputs,
    ) -> Result<Option<Vec<Selection>>, String> {
        use cw_design::geometry::FeatureGeometry as G;
        let command = match geometry {
            G::BaseFlange { .. }
            | G::ContourFlange { .. }
            | G::EdgeFlange { .. }
            | G::DetailedFlange { .. } => FLANGE,
            G::Hem { .. } => HEM,
            G::SheetBend {
                mode: BendMode::Jog,
                ..
            } => JOG,
            G::SheetBend { .. } => FOLD,
            // The unfold's fields are the selection alone.
            G::Unfold { .. } => FOLD,
            G::SheetCorners {
                kind: CornerTreatment::Fillet,
                ..
            } => SHEET_FILLET,
            G::SheetCorners { .. } => SHEET_CHAMFER,
            G::CornerClosure { .. } => CLOSURE,
            G::LoftedFlange { .. } => LOFT,
            G::SheetRip { .. } => RIP,
            G::JoinBend { .. } => JOIN,
            G::Refold { .. } => return Err("a refold has no inputs to edit".into()),
            _ => return Ok(None),
        };
        let design = self.app.documents.active().ok_or("Open a design")?.design();
        let sketch = |index| entry_of(design, index);
        let edges = |inputs: &Inputs, body: usize, slots: &[usize]| {
            let body = inputs.body(body)?;
            Ok::<_, String>(
                slots
                    .iter()
                    .map(|e| edge_pick(body, *e))
                    .collect::<Vec<_>>(),
            )
        };
        let picks = match geometry {
            G::BaseFlange {
                sketch: k, profile, ..
            } => vec![profile_pick(sketch(*k)?, *profile)],
            G::ContourFlange {
                sketch: k, chain, ..
            } => {
                if inputs.has("HeightTwo") {
                    return Err("the dialog cannot show two different extents".into());
                }
                let k = sketch(*k)?;
                chain.iter().map(|i| curve_pick(k, *i)).collect()
            }
            G::EdgeFlange {
                body, edges: list, ..
            } => edges(inputs, *body, list)?,
            G::DetailedFlange {
                body,
                edges: list,
                modes,
                placement,
                ..
            } => {
                let plain = cw_design::sheet_metal::WallPlacement {
                    flipped: placement.flipped,
                    ..Default::default()
                };
                if *placement != plain
                    || modes
                        .iter()
                        .any(|m| *m != cw_design::sheet_metal::WidthMode::Full)
                {
                    return Err("the dialog cannot show the widths of these walls".into());
                }
                edges(inputs, *body, list)?
            }
            G::Hem { body, edge, .. } => edges(inputs, *body, &[*edge])?,
            G::SheetBend {
                body,
                face,
                sketch: k,
                line,
                ..
            } => vec![
                face_pick(inputs.body(*body)?, *face),
                curve_pick(sketch(*k)?, *line),
            ],
            G::Unfold {
                body,
                stationary,
                bends,
                ..
            } => {
                let body = inputs.body(*body)?;
                std::iter::once(stationary)
                    .chain(bends)
                    .map(|f| face_pick(body, *f))
                    .collect()
            }
            G::SheetCorners {
                body, edges: list, ..
            } => edges(inputs, *body, list)?,
            G::CornerClosure {
                body, edges: list, ..
            } => edges(inputs, *body, list)?,
            G::LoftedFlange { sections, .. } => {
                let mut picks = Vec::new();
                for (k, section) in sections {
                    let k = sketch(*k)?;
                    match section {
                        SheetSection::Profile(i) => picks.push(profile_pick(k, *i)),
                        SheetSection::Chain(chain) => {
                            picks.extend(chain.iter().map(|i| curve_pick(k, *i)));
                        }
                    }
                }
                picks
            }
            G::SheetRip { body, cut, .. } => {
                let body = inputs.body(*body)?;
                let end = |e: &RipEnd| match e {
                    RipEnd::Vertex(v) => vertex_pick(body, *v),
                    RipEnd::Edge(e) => edge_pick(body, *e),
                };
                match cut {
                    RipKind::Face(f) => vec![face_pick(body, *f)],
                    RipKind::Along(e) => vec![edge_pick(body, *e)],
                    RipKind::Between(a, b) => vec![end(a), end(b)],
                }
            }
            G::JoinBend {
                body, mate, edges, ..
            } => vec![
                edge_pick(inputs.body(*body)?, edges[0]),
                edge_pick(inputs.body(*mate)?, edges[1]),
            ],
            _ => return Ok(None),
        };
        self.run_sheet_command(command);
        let fields = self
            .sheet_dialog
            .as_mut()
            .ok_or("the sheet dialog cannot open here")?;
        match geometry {
            G::BaseFlange { side, .. } | G::ContourFlange { side, .. } => {
                fields.side = *side;
                fields.symmetric = matches!(
                    geometry,
                    G::ContourFlange {
                        symmetric: true,
                        ..
                    }
                );
                inputs.fill(&mut fields.gauge, "Thickness");
                inputs.fill(&mut fields.radius, "BendRadius");
                inputs.fill(&mut fields.height, "Height");
            }
            G::EdgeFlange { flipped, .. } => {
                fields.flip = *flipped;
                inputs.fill(&mut fields.height, "Height");
                inputs.fill(&mut fields.angle, "BendAngle");
            }
            G::DetailedFlange { placement, .. } => {
                fields.flip = placement.flipped;
                inputs.fill(&mut fields.height, "Height");
                inputs.fill(&mut fields.angle, "BendAngle");
            }
            G::Hem {
                style,
                flipped,
                tangent,
                ..
            } => {
                fields.operation = Operation::Hem(*style);
                fields.flip = *flipped;
                fields.tangent = *tangent;
                inputs.fill(&mut fields.height, "Height");
                inputs.fill(&mut fields.gap, "Gap");
                inputs.fill(&mut fields.radius, "BendRadius");
                inputs.fill(&mut fields.angle, "BendAngle");
                inputs.fill(&mut fields.setback, "Setback");
            }
            G::SheetBend { mode, .. } => {
                fields.operation = Operation::Bend(*mode);
                inputs.fill(&mut fields.angle, "BendAngle");
                inputs.fill(&mut fields.height, "Offset");
            }
            G::Unfold { .. } => fields.operation = Operation::Unfold,
            G::SheetCorners { .. } => {
                inputs.fill(&mut fields.radius, "Radius");
                inputs.fill(&mut fields.radius, "Distance");
            }
            G::CornerClosure { overlap, .. } => {
                fields.operation = Operation::Closure {
                    overlap: overlap.is_some(),
                };
                fields.flip = overlap.unwrap_or(false);
                inputs.fill(&mut fields.gap, "Gap");
                inputs.fill(&mut fields.fraction, "Overlap");
            }
            G::LoftedFlange { side, forming, .. } => {
                fields.operation = Operation::Loft(*forming);
                fields.side = *side;
                inputs.fill(&mut fields.gauge, "Thickness");
                inputs.fill(&mut fields.radius, "BendRadius");
                for role in [
                    "FacetCount",
                    "ChordTolerance",
                    "FacetAngle",
                    "FacetDistance",
                ] {
                    inputs.fill(&mut fields.facet, role);
                }
            }
            G::SheetRip { .. } => {
                inputs.fill(&mut fields.gap, "Gap");
                inputs.fill(&mut fields.height, "OffsetOne");
                inputs.fill(&mut fields.setback, "OffsetTwo");
            }
            G::JoinBend { .. } => inputs.fill(&mut fields.radius, "BendRadius"),
            _ => {}
        }
        Ok(Some(picks))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{app::Application, selection::EntityRef};
    use cw_design::geometry::SketchPlane;
    #[test]
    fn join_command_retains_the_first_of_two_selected_sheets() {
        let mut ui = Shell::new(Application::start(None));
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        for (plane, size) in [
            (
                SketchPlane {
                    origin: [0., 7., 1.],
                    ..SketchPlane::XZ
                },
                [10., -4.],
            ),
            (SketchPlane::XY, [10., 6.]),
        ] {
            let k = d.add_sketch_on_frame(None, plane).unwrap();
            d.add_sketch_two_point_rectangle(k, [0., 0.], size).unwrap();
            d.add_base_flange(k, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)
                .unwrap();
        }
        let keep = d.solid_body_keys()[&1];
        let mesh = ui.body_meshes();
        let doc = ui.app.documents.active_mut().unwrap();
        for (body, y, z) in [(1, 6., 0.), (0, 7., 1.)] {
            let index = mesh
                .edges
                .iter()
                .enumerate()
                .position(|(i, points)| {
                    mesh.edge_bodies[i] == body
                        && points
                            .iter()
                            .all(|p| (p.y - y).abs() < 1e-6 && (p.z - z).abs() < 1e-6)
                        && (points[0].x - points.last().unwrap().x).abs() > 9.
                })
                .unwrap();
            doc.selection.add(Selection::new(
                EntityRef::new("Edges", format!("edge:{body}:{}", mesh.edge_ids[index])),
                None,
            ));
        }
        assert!(ui.run_sheet_command(JOIN));
        let mut fields = ui.sheet_dialog.take().unwrap();
        fields.radius = "2.5".into();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &fields, "mm").unwrap();
        assert_eq!(doc.design().solid_body_keys()[&0], keep);
        doc.selection.clear();
        assert!(ui.run_sheet_command(FLAT));
        assert!(ui.in_flat_pattern(), "{}", ui.status);
        // The stationary face sets both the origin and the axes of the
        // drawing, so measure the two developed spans in either orientation.
        let mesh = ui.body_meshes();
        let span = |coord: fn(&cw_math::Point3) -> f64| {
            let (min, max) = mesh
                .vertices
                .iter()
                .map(coord)
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(min, max), p| {
                    (min.min(p), max.max(p))
                });
            max - min
        };
        let x = span(|p| p.x);
        let y = span(|p| p.y);
        assert!((x.min(y) - 10.).abs() < 1e-6);
        let factor = ui
            .app
            .documents
            .active()
            .unwrap()
            .design()
            .sheet_defaults()
            .unwrap()
            .k_factor;
        let expected = 6.75 + 4.5 + std::f64::consts::FRAC_PI_2 * (0.25 + 0.25 * factor);
        assert!(
            (x.max(y) - expected).abs() < 1e-5,
            "{x} by {y}, expected length {expected}"
        );
    }

    #[test]
    fn rip_picks_two_vertices_and_exports_only_the_selected_piece() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
            .unwrap();
        d.add_base_flange(sketch, 0, "2 mm", "2 mm", SheetSide::Positive)
            .unwrap();
        let blank = ui.body_meshes();
        let doc = ui.app.documents.active_mut().unwrap();
        for (x, y) in [(0., 0.), (10., 6.)] {
            let i = blank
                .vertices
                .iter()
                .position(|p| (p.x - x).abs() < 1e-7 && (p.y - y).abs() < 1e-7 && p.z.abs() < 1e-7)
                .unwrap();
            doc.selection.add(Selection::new(
                EntityRef::new("Vertices", format!("vertex:0:{}", blank.vertex_ids[i])),
                None,
            ));
        }
        assert!(ui.run_sheet_command(RIP));
        let mut fields = ui.sheet_dialog.take().unwrap();
        fields.gap = "1".into();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &fields, "mm").unwrap();
        assert_eq!(doc.design().solid_bodies().len(), 2);
        doc.selection.clear();
        doc.selection
            .add(Selection::new(EntityRef::new("Bodies", "body:1"), None));
        assert!(ui.run_sheet_command(FLAT));
        assert!(ui.in_flat_pattern(), "{}", ui.status);
        let d = ui.app.documents.active().unwrap().design();
        assert_eq!(
            d.flat_pattern_selection(d.active_component())
                .unwrap()
                .unwrap()
                .0,
            1
        );
        let flat = ui.body_meshes();
        assert!(flat.faces.iter().all(|f| f.body == 1));
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("panel.dxf");
        ui.export_flat(&path, &ui.flat_export_defaults().unwrap())
            .unwrap();
        let legacy = std::fs::read_to_string(&path).unwrap();
        assert!(legacy.contains("ENTITIES") && legacy.contains("AC1014"));
        // With the unified 2D export switched on the same export goes through the 2D
        // export document and its writer.
        ui.app
            .preferences
            .features
            .insert(crate::preferences::UNIFIED_2D_EXPORT.into(), true);
        let unified = dir.path().join("panel2d.dxf");
        ui.export_flat(&unified, &ui.flat_export_defaults().unwrap())
            .unwrap();
        let text = std::fs::read_to_string(&unified).unwrap();
        assert!(text.contains("AC1032") && text.contains("OUTER_PROFILES"));
        // The file takes the design's own unit: inches, then a nautical-mile custom
        // system, which is written in centimetres with a warning.
        let insunits = |path: &std::path::Path| {
            let text = std::fs::read_to_string(path).unwrap();
            let lines: Vec<String> = text.lines().map(|l| l.trim().to_owned()).collect();
            let at = lines.iter().position(|l| l == "$INSUNITS").unwrap();
            lines[at + 2].clone()
        };
        assert_eq!(insunits(&unified), "4", "millimetres");
        let design = ui.app.documents.active_mut().unwrap().design_mut();
        design.set_distance_display_units(3).unwrap();
        assert_eq!(
            ui.export_flat(&unified, &ui.flat_export_defaults().unwrap())
                .unwrap(),
            None
        );
        assert_eq!(insunits(&unified), "1", "inches");
        let design = ui.app.documents.active_mut().unwrap().design_mut();
        design.set_distance_display_units(10).unwrap();
        ui.export_flat_command(&unified.to_string_lossy());
        assert!(ui.status.contains("centimetres"), "{}", ui.status);
        assert_eq!(insunits(&unified), "5", "centimetres");
        let design = ui.app.documents.active_mut().unwrap().design_mut();
        design.set_distance_display_units(0).unwrap();
        ui.app.preferences.features.clear();
        assert!(ui.run_sheet_command(FINISH));
        assert_eq!(
            ui.app
                .documents
                .active()
                .unwrap()
                .design()
                .solid_bodies()
                .len(),
            2
        );
        // An empty selection reopens the same half of the split, even
        // though the component contains more than one eligible part.
        assert!(ui.run_sheet_command(FLAT));
        assert_eq!(ui.body_meshes().vertices, flat.vertices);
    }
    #[test]
    fn rule_selection_drives_the_next_flange_and_undo_restores_the_component_default() {
        let mut ui = Shell::new(Application::start(None));
        for id in [RULES, RULE_LIBRARY] {
            assert!(ui.run_sheet_command(id));
            let mut rule = ui.sheet_dialog.take().unwrap();
            let preset = rule.presets.last().unwrap().clone();
            assert_eq!(rule.operation.command(), id);
            rule.selected_rule = preset.name.clone();
            let picks = Picks::capture(&ui);
            let d = ui.app.documents.active_mut().unwrap().design_mut();
            picks.apply(d, &rule, "mm").unwrap();
            assert_eq!(
                d.component_sheet_metal_rule(d.active_component())
                    .unwrap()
                    .as_deref(),
                Some(preset.name.as_str())
            );
            assert!(ui.run_sheet_command(FLANGE));
            let fields = ui.sheet_dialog.take().unwrap();
            let d = ui.app.documents.active_mut().unwrap().design_mut();
            assert!(
                (d.evaluate_expression(&fields.gauge, "cm").unwrap() - preset.thickness).abs()
                    < 1e-8
            );
            assert!(
                (d.evaluate_expression(&fields.radius, "cm").unwrap() - preset.radius).abs() < 1e-8
            );
            d.undo().unwrap();
            assert!(
                d.component_sheet_metal_rule(d.active_component())
                    .unwrap()
                    .is_none()
            );
        }
    }

    #[test]
    fn closure_routes_ordered_wall_picks_and_converts_only_the_gap() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
            .unwrap();
        let base = d
            .add_base_flange(sketch, 0, "2.5 mm", "2.5 mm", SheetSide::Positive)
            .unwrap();
        let plate = ui.body_meshes();
        let rim = plate
            .edges
            .iter()
            .zip(&plate.edge_ids)
            .filter_map(|(points, &id)| {
                let on = |x: f64, y: f64| {
                    points
                        .iter()
                        .all(|p| (p.x - x).abs() < 1e-6 && p.z.abs() < 1e-7)
                        || points
                            .iter()
                            .all(|p| (p.y - y).abs() < 1e-6 && p.z.abs() < 1e-7)
                };
                on(10., 6.).then_some(id)
            })
            .collect::<Vec<_>>();
        let doc = ui.app.documents.active_mut().unwrap();
        doc.design_mut()
            .add_edge_flange(base, &rim, "20 mm", "90 deg", false)
            .unwrap();
        let walls = ui.body_meshes();
        let doc = ui.app.documents.active_mut().unwrap();
        for (x, y) in [(10., 6.25), (10.25, 6.)] {
            let index = walls
                .edges
                .iter()
                .position(|points| {
                    points
                        .iter()
                        .all(|p| (p.x - x).abs() < 1e-6 && (p.y - y).abs() < 1e-6)
                        && (points[0].z - points.last().unwrap().z).abs() > 1.
                })
                .unwrap();
            doc.selection.add(Selection::new(
                EntityRef::new("Edges", format!("edge:0:{}", walls.edge_ids[index])),
                None,
            ));
        }
        assert!(ui.run_sheet_command(CLOSURE));
        let mut fields = ui.sheet_dialog.take().unwrap();
        assert!(matches!(
            fields.operation,
            Operation::Closure { overlap: false }
        ));
        fields.operation = Operation::Closure { overlap: true };
        fields.gap = "1".into();
        fields.fraction = "0.25".into();
        let picks = Picks::capture(&ui);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        picks.apply(d, &fields, "mm").unwrap();
        let seam = d.sheet_metal_source(0).unwrap();
        let params = d.entry_parameters(seam);
        assert!((d.parameter_value(params[0]).unwrap() - 0.1).abs() < 1e-7);
        assert!((d.parameter_value(params[1]).unwrap() - 0.25).abs() < 1e-7);
    }

    #[test]
    fn corner_commands_use_mesh_edge_ids_and_active_length_units() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
            .unwrap();
        d.add_base_flange(sketch, 0, "2 mm", "2 mm", SheetSide::Positive)
            .unwrap();
        let plate = ui.body_meshes();
        let doc = ui.app.documents.active_mut().unwrap();
        for (points, edge) in plate.edges.iter().zip(&plate.edge_ids) {
            if points.iter().all(|p| p.y.abs() < 1e-7)
                && (points[0].z - points.last().unwrap().z).abs() > 0.19
            {
                doc.selection.add(Selection::new(
                    EntityRef::new("Edges", format!("edge:0:{edge}")),
                    None,
                ));
            }
        }
        for (id, area) in [
            (SHEET_FILLET, 1. - std::f64::consts::FRAC_PI_4),
            (SHEET_CHAMFER, 0.5),
        ] {
            assert!(ui.run_sheet_command(id));
            let mut fields = ui.sheet_dialog.take().unwrap();
            assert_eq!(fields.operation.command(), id);
            fields.radius = "10".into();
            let picks = Picks::capture(&ui);
            assert_eq!(picks.edges.len(), 2);
            let d = ui.app.documents.active_mut().unwrap().design_mut();
            picks.apply(d, &fields, "mm").unwrap();
            let volume = d.solid_bodies()[0].volume(1e-6).unwrap();
            assert!((volume - (60. - 2. * area) * 0.2).abs() < 1e-5);
            d.undo().unwrap();
        }
    }

    #[test]
    fn develop_selected_bend_in_history_without_entering_the_flat_view() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
            .unwrap();
        let seed = d
            .add_base_flange(sketch, 0, "2 mm", "2 mm", SheetSide::Negative)
            .unwrap();
        let marks = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        let line = d
            .add_sketch_line(marks, [4., -1., 0.], [4., 7., 0.])
            .unwrap();
        let fold = d
            .add_sheet_bend(seed, 0, (marks, line), "90 deg", BendMode::Start, None)
            .unwrap();
        let original = d.solid_bodies()[0].bounding_box();
        let meshes = ui.body_meshes();
        let skin = meshes
            .faces
            .iter()
            .find(|face| {
                face.plane
                    .is_some_and(|(a, b)| a.z.abs() < 1e-6 && b.z > 0.99)
            })
            .unwrap()
            .face;
        let wall = meshes
            .faces
            .iter()
            .find(|face| face.plane.is_none())
            .unwrap()
            .face;
        assert!(ui.run_sheet_command(UNFOLD));
        let doc = ui.app.documents.active_mut().unwrap();
        assert_eq!(doc.design().sheet_metal_source(0).unwrap(), fold);
        for index in [wall, skin] {
            doc.selection.add(Selection::new(
                EntityRef::new("Faces", format!("face:0:{index}")),
                None,
            ));
        }
        assert!(ui.run_sheet_command(UNFOLD));
        assert!(!ui.in_flat_pattern());
        let d = ui.app.documents.active().unwrap().design();
        assert_ne!(d.sheet_metal_source(0).unwrap(), fold);
        let developed = d.solid_bodies()[0].bounding_box();
        assert!((developed.max.z - developed.min.z - 0.2).abs() < 1e-6);
        assert!(ui.run_sheet_command(REFOLD));
        let doc = ui.app.documents.active_mut().unwrap();
        assert_eq!(doc.design().solid_bodies()[0].bounding_box(), original);
        doc.design_mut().undo().unwrap();
        assert_eq!(doc.design().solid_bodies()[0].bounding_box(), developed);
    }

    #[test]
    fn face_and_live_sketch_line_drive_fold_and_jog_commands() {
        for (command, expected) in [(FOLD, 2), (JOG, 4)] {
            let mut ui = Shell::new(Application::start(None));
            let doc = ui.app.documents.active_mut().unwrap();
            let d = doc.design_mut();
            let sketch = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            d.add_sketch_two_point_rectangle(sketch, [0., 0.], [10., 6.])
                .unwrap();
            d.add_base_flange(sketch, 0, "2 mm", "2 mm", SheetSide::Negative)
                .unwrap();
            let marks = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
            d.add_sketch_line(marks, [4., -1., 0.], [4., 7., 0.])
                .unwrap();
            let line = crate::modeling::sketch_scene(d)
                .into_iter()
                .find(|p| matches!(p.source,crate::viewport::Source::Sketch(k) if k==marks))
                .unwrap();
            let face = ui
                .body_meshes()
                .faces
                .iter()
                .find(|f| {
                    f.plane.is_some_and(|(p, _)| p.z.abs() < 1e-8)
                        && f.triangles.iter().flatten().all(|p| p.z.abs() < 1e-8)
                })
                .unwrap()
                .face;
            let doc = ui.app.documents.active_mut().unwrap();
            doc.selection
                .add(Selection::new(line.entity.unwrap(), None));
            assert!(ui.run_sheet_command(command));
            let mut fields = ui.sheet_dialog.take().unwrap();
            fields.height = "15".into();
            fields.angle = "90".into();
            assert_eq!(fields.operation.command(), command);
            let picks = Picks::capture(&ui);
            let doc = ui.app.documents.active_mut().unwrap();
            assert!(picks.apply(doc.design_mut(), &fields, "mm").is_err());
            doc.selection.add(Selection::new(
                EntityRef::new("Faces", format!("face:0:{face}")),
                None,
            ));
            let picks = Picks::capture(&ui);
            let doc = ui.app.documents.active_mut().unwrap();
            picks.apply(doc.design_mut(), &fields, "mm").unwrap();
            let d = doc.design();
            let key = d.sheet_metal_source(0).unwrap();
            assert_eq!(
                d.flange_flat_pattern(key, None)
                    .unwrap()
                    .bend_line_edges()
                    .len(),
                expected
            );
            if command == JOG {
                assert!((d.solid_bodies()[0].bounding_box().max.z - 1.5).abs() < 1e-6);
            }
        }
    }

    #[test]
    fn loft_command_consumes_sections_from_two_sketch_planes() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let mut sections = Vec::new();
        for (z, radius) in [(0., 2.), (5., 1.)] {
            let k = d
                .add_sketch_on_frame(
                    None,
                    SketchPlane {
                        origin: [0., 0., z],
                        ..SketchPlane::XY
                    },
                )
                .unwrap();
            d.add_sketch_circle(k, [0.; 3], radius).unwrap();
            sections.push(k);
        }
        let profiles = crate::modeling::sketch_scene(d);
        for k in sections {
            let profile = profiles
                .iter()
                .find(|p| matches!(p.source,crate::viewport::Source::Profile(key,0) if key==k))
                .unwrap();
            doc.selection
                .add(Selection::new(profile.entity.clone().unwrap(), None));
        }
        assert!(ui.run_sheet_command(LOFT));
        let mut fields = ui.sheet_dialog.take().unwrap();
        fields.facet = "8".into();
        fields.gauge = "1".into();
        fields.radius = "1".into();
        let picks = Picks::capture(&ui);
        let d = ui.app.documents.active_mut().unwrap().design_mut();
        picks.apply(d, &fields, "mm").unwrap();
        assert_eq!(d.solid_bodies()[0].faces().len(), 64);
        d.undo().unwrap();
        fields.operation = Operation::Loft(LoftForm::Die);
        picks.apply(d, &fields, "mm").unwrap();
        assert_eq!(d.solid_bodies()[0].faces().len(), 4);
    }

    #[test]
    fn selected_sketch_curve_chains_an_open_section() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_line(k, [0., 0., 0.], [6., 0., 0.]).unwrap();
        d.add_sketch_line(k, [6., 0., 0.], [6., 4., 0.]).unwrap();
        let line = crate::modeling::sketch_scene(doc.design())
            .into_iter()
            .find(|p| matches!(p.source, crate::viewport::Source::Sketch(_)))
            .unwrap();
        doc.selection
            .add(Selection::new(line.entity.unwrap(), None));
        assert!(ui.run_sheet_command(FLANGE));
        let mut fields = ui.sheet_dialog.take().unwrap();
        fields.height = "30 mm".into();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &fields, "mm").unwrap();
        let d = doc.design();
        assert_eq!(d.solid_bodies().len(), 1);
        let k = d.sheet_metal_source(0).unwrap();
        assert_eq!(
            d.flange_flat_pattern(k, None)
                .unwrap()
                .bend_line_edges()
                .len(),
            2
        );
        assert!((d.solid_bodies()[0].bounding_box().max.z - 3.).abs() < 1e-6);
    }
    #[test]
    fn sketch_to_fold_and_flat_pattern_uses_native_command_selections() {
        let mut ui = Shell::new(Application::start(None));
        let doc = ui.app.documents.active_mut().unwrap();
        let d = doc.design_mut();
        let k = d.add_sketch_on_frame(None, SketchPlane::XY).unwrap();
        d.add_sketch_two_point_rectangle(k, [0., 0.], [10., 6.])
            .unwrap();
        let p = crate::modeling::sketch_scene(doc.design())
            .into_iter()
            .find(|p| matches!(p.source, crate::viewport::Source::Profile(_, 0)))
            .unwrap();
        doc.selection.add(Selection::new(p.entity.unwrap(), None));
        assert!(ui.run_sheet_command(FLANGE));
        let mut f = ui.sheet_dialog.take().unwrap();
        f.gauge = "2.5".into();
        f.radius = "2.5".into();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &f, "mm").unwrap();
        let plate = ui.body_meshes();
        let edge = plate
            .edges
            .iter()
            .position(|e| {
                e.iter()
                    .all(|p| (p.y - 6.).abs() < 1e-6 && p.z.abs() < 1e-6)
            })
            .unwrap();
        let doc = ui.app.documents.active_mut().unwrap();
        doc.selection.clear();
        doc.selection.add(Selection::new(
            EntityRef::new("Edges", format!("edge:0:{}", plate.edge_ids[edge])),
            None,
        ));
        assert!(ui.run_sheet_command(HEM));
        let mut hem = ui.sheet_dialog.take().unwrap();
        hem.operation = Operation::Hem(HemStyle::Open);
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &hem, "mm").unwrap();
        assert!(doc.design().solid_bodies()[0].bounding_box().min.z < -0.44);
        doc.design_mut().undo().unwrap();
        assert!(ui.run_sheet_command(FLANGE));
        let fields = ui.sheet_dialog.take().unwrap();
        let picks = Picks::capture(&ui);
        let doc = ui.app.documents.active_mut().unwrap();
        picks.apply(doc.design_mut(), &fields, "mm").unwrap();
        doc.selection.clear();
        let owner = doc.design().active_component();
        assert!(
            doc.design()
                .component_flat_pattern(owner)
                .unwrap()
                .is_none()
        );
        let folded = ui.body_meshes();
        assert!(folded.vertices.iter().any(|p| p.z < -1.));
        assert!(ui.run_sheet_command(FLAT));
        assert!(ui.in_flat_pattern(), "{}", ui.status);
        let d = ui.app.documents.active().unwrap().design();
        let stored = d.component_flat_pattern(owner).unwrap().unwrap();
        assert_eq!(stored.bend_line_edges().len(), 2);
        let flat = ui.body_meshes();
        assert!(flat.vertices.iter().all(|v| v.z >= -0.26 && v.z < 1e-7));
        assert!(flat.vertices.iter().any(|v| v.y > 7.));
        assert!(flat.edges.len() >= 14);
        assert!(
            ui.app
                .layout
                .all_tabs()
                .iter()
                .any(|t| t.asset == "FlatPatternAssetType" && t.contextual_finish_id == FINISH)
        );
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("blank.dxf");
        let form = ui.flat_export_defaults().unwrap();
        // The dialog starts on DXF, no spline conversion, the design's millimetres and
        // both bend-line groups, which this pattern has.
        assert_eq!(form.file_type, FlatFileType::Dxf);
        assert_eq!(form.types, [FlatFileType::Dxf, FlatFileType::Step]);
        assert!(!form.splines && form.centre && form.extent && form.warning.is_none());
        assert_eq!(form.unit, "MmMKS");
        ui.export_flat(&path, &form).unwrap();
        let dxf = std::fs::read_to_string(&path).unwrap();
        assert!(dxf.contains("ENTITIES") && dxf.contains("$INSUNITS") && dxf.contains("LINE"));
        let entity_layers = |text: &str| -> Vec<String> {
            let lines: Vec<&str> = text.lines().map(str::trim).collect();
            let start = lines.iter().position(|l| *l == "ENTITIES").unwrap();
            lines[start..]
                .windows(2)
                .filter(|w| w[0] == "8")
                .map(|w| w[1].to_owned())
                .collect()
        };
        let insunits = |text: &str| -> String {
            let lines: Vec<&str> = text.lines().map(str::trim).collect();
            let at = lines.iter().position(|l| *l == "$INSUNITS").unwrap();
            lines[at + 2].to_owned()
        };
        assert_eq!(insunits(&dxf), "4");
        let layers = entity_layers(&dxf);
        assert!(layers.iter().any(|l| l == "BEND") && layers.iter().any(|l| l == "BEND_EXTENT"));
        // The millimetre design exported in inches without either bend-line group: the
        // file is in inches and holds neither group.
        let inches = dir.path().join("blank_in.dxf");
        let chosen = FlatExport {
            unit: "InchImperial".into(),
            centre: false,
            extent: false,
            ..form.clone()
        };
        ui.export_flat(&inches, &chosen).unwrap();
        let dxf = std::fs::read_to_string(&inches).unwrap();
        assert_eq!(insunits(&dxf), "1");
        let layers = entity_layers(&dxf);
        assert!(!layers.is_empty());
        assert!(
            !layers.iter().any(|l| l == "BEND" || l == "BEND_EXTENT"),
            "{layers:?}"
        );
        // A name whose extension is not the type's is refused before anything is written.
        let wrong = dir.path().join("blank.dwg");
        let e = ui.export_flat(&wrong, &form).unwrap_err();
        assert_eq!(e, FlatFileType::Dxf.extension_error().1);
        assert!(!wrong.exists());
        // The read-only name is the flat-pattern feature's, and the save dialog starts
        // from that same name, not the design's.
        assert_eq!(form.name, stored.name());
        assert_eq!(form.file_name, stored.name());
        assert_ne!(form.file_name, ui.app.documents.active().unwrap().name());
        // The spline tolerance: the untouched text is exactly 0.01 cm whatever its display
        // (a feet design shows 0.01 cm as a tiny number of feet), and the input refuses
        // zero and negative lengths.
        let d = ui.app.documents.active().unwrap().design();
        let feet = FlatExport {
            splines: true,
            tolerance: "0.000328083989501312 ft".into(),
            initial_tolerance: "0.000328083989501312 ft".into(),
            ..form.clone()
        };
        assert_eq!(feet.tolerance_value(d), Ok(0.01));
        for refused in ["0 ft", "0 mm", "-1 mm"] {
            let typed = FlatExport {
                tolerance: refused.into(),
                ..feet.clone()
            };
            assert!(typed.tolerance_value(d).is_err(), "{refused}");
        }
        let typed = FlatExport {
            tolerance: "0.5 mm".into(),
            ..feet.clone()
        };
        assert!((typed.tolerance_value(d).unwrap() - 0.05).abs() < 1e-15);
        assert_eq!(form.initial_tolerance, "0.1 mm");
        // A bare number is read in the design's length unit: 0.1 in this millimetre
        // design is 0.1 mm, 0.01 cm.
        assert_eq!(form.length_unit, "mm");
        let bare = FlatExport {
            splines: true,
            tolerance: "0.1".into(),
            ..form.clone()
        };
        assert!((bare.tolerance_value(d).unwrap() - 0.01).abs() < 1e-15);
        // The browser shows the pattern's Bend Lines group while the flat view is open.
        // Hiding the centre lines keeps the view open without them, and the dialog then
        // starts with only the extent lines.
        let tree = ui.browser_tree().unwrap();
        let group = tree
            .children
            .iter()
            .find(|n| n.kind == crate::browser::NodeKind::BendLines)
            .unwrap();
        let labels: Vec<_> = group.children.iter().map(|n| n.label.as_str()).collect();
        assert_eq!(labels, ["Center Lines", "Extent Lines"]);
        assert!(group.children.iter().all(|n| n.bulb == Some(true)));
        let shown = ui.body_meshes().edges.len();
        let centre = group.children[0].kind.clone();
        let doc = ui.app.documents.active_mut().unwrap();
        crate::browser::set_bulb(doc.design_mut(), &centre, false).unwrap();
        ui.refresh_flat_view();
        assert!(ui.in_flat_pattern());
        assert_eq!(ui.body_meshes().edges.len(), shown - 2);
        let hidden = ui.flat_export_defaults().unwrap();
        assert!(!hidden.centre && hidden.extent);
        let partial = dir.path().join("blank_hidden.dxf");
        ui.export_flat(&partial, &hidden).unwrap();
        let layers = entity_layers(&std::fs::read_to_string(&partial).unwrap());
        assert!(!layers.iter().any(|l| l == "BEND"), "{layers:?}");
        assert!(layers.iter().any(|l| l == "BEND_EXTENT"), "{layers:?}");
        // Hiding is one undo step.
        let doc = ui.app.documents.active_mut().unwrap();
        doc.design_mut().undo().unwrap();
        ui.refresh_flat_view();
        assert_eq!(ui.body_meshes().edges.len(), shown);
        assert!(ui.flat_export_defaults().unwrap().centre);
        let created = ui.app.documents.active().unwrap().design().state_revision();
        // DWG is offered once the unified 2D export is on.
        ui.app
            .preferences
            .features
            .insert(crate::preferences::UNIFIED_2D_EXPORT.into(), true);
        assert_eq!(
            ui.flat_export_defaults().unwrap().types,
            [FlatFileType::Dxf, FlatFileType::Step, FlatFileType::Dwg]
        );
        ui.app.preferences.features.clear();
        assert!(ui.run_sheet_command(FINISH));
        assert_eq!(folded.vertices, ui.body_meshes().vertices);
        assert_eq!(
            ui.app.documents.active().unwrap().design().state_revision(),
            created
        );
        assert!(ui.run_sheet_command(FLAT));
        assert_eq!(
            ui.app.documents.active().unwrap().design().state_revision(),
            created
        );
        ui.app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .undo()
            .unwrap();
        assert!(!ui.in_flat_pattern());
        let d = ui.app.documents.active().unwrap().design();
        assert!(d.component_flat_pattern(owner).unwrap().is_none());
        assert_eq!(ui.body_meshes().vertices, folded.vertices);
        ui.app
            .documents
            .active_mut()
            .unwrap()
            .design_mut()
            .undo()
            .unwrap();
        assert_eq!(ui.body_meshes().faces.len(), 6);
    }
}
