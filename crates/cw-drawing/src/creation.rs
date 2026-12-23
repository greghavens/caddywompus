//! Drawing creation from a design (drawing spec §5, §6).
//!
//! [`DrawingManager::create_drawing`] checks its input in the documented order, reads the
//! design through a [`DesignStore`] (the integration seam to the design layer: it turns a
//! design file into a [`ModelRef`]) and builds the drawing.
//!
//! Manual creation starts from a template whose sheets carry views: each sheet is typed by
//! the set of design kinds its views show (see [`TemplateSheetType`]). The design's items
//! (the main assembly or single part, then the collected components in browser order) are
//! taken in turn; each item takes every template sheet of its type, the first time as the
//! template sheet itself and after that as a copy added at the end. Typed sheets no item
//! took and mixed sheets go; sheets without views stay, those after the first typed sheet
//! moved to the end. When no sheet is left, one empty sheet with the first template sheet's
//! paper, border and title block takes the default name. Every view is then recomputed for
//! the new design.
//!
//! Automatic creation lays out sheets from the automation preferences, in this order: the
//! main assembly (isometric sheet, then orthogonal sheet), then the components in browser
//! order, depth first, each distinct component once (first-level components only unless
//! every level is asked for): a sub-assembly gets an isometric and an orthogonal sheet, a part
//! its component sheet, a sheet-metal part its folded and its flat-pattern sheet. A design
//! without components is one part. Sheets are named after the design (main assembly and a
//! single part) or the component's occurrence (see
//! [`automatic_sheet_name`](crate::drawing::automatic_sheet_name)).
//!
//! An isometric assembly sheet holds one view and runs no automatic step. An orthogonal
//! assembly sheet holds the front view and two fixed projections. Component, folded and
//! flat-pattern sheets hold the base view and its projected views with repeats removed (see
//! [`crate::layout`]), plus the isometric view when asked. Each sheet with automatic steps
//! then runs, as each switch allows: automatic breaks on its base views; auto-dimension once
//! per base view over its chain; center marks and lines from the sheet kind's view
//! preferences; nesting; automatic scale; arranging the dimensions; a second automatic scale
//! only when the views no longer fit; a final nest.
//!
//! Components whose name matches an omission keyword get no sheet of their own (their
//! children still do); linked components are left out with their subtree unless asked for;
//! mesh-only parts are left out unless asked for; detecting fasteners by geometry finds
//! nothing locally. A design with no generated sheet keeps one empty sheet.
//!
//! The drawing is returned to the caller in both modes. Documents are local files, so no
//! file handle is made here; [`DrawingCreation::returns_file`] marks the automatic mode,
//! where the public API hands back the new document's file once the caller has saved it.

use cw_math::Point2;

use crate::auto_dimension::{AutoDimensionModelType, BreakLimits};
use crate::datafile::DataFile;
use crate::drawing::{CustomSheetSize, Drawing, SheetId, SheetInput, ViewId};
use crate::enums::{
    BaseDocumentTypes, DrawingContentTypes, DrawingCreationModes, DrawingStandardTypes,
    DrawingUnitTypes, SheetCreationTypes, SheetOrientationTypes, SheetSizes, TableLocationTypes,
    ViewOrientationTypes,
};
use crate::error::{DrawingError, DrawingResult};
use crate::model::{ModelComponent, ModelRef};
use crate::preferences::{
    AssemblyPreferences, AutoDimensionPreferences, AutomationPreferences, ComponentPreferences,
    DrawingViewPreferences, GlobalPreferences,
};
use crate::view::DrawingPoint;

/// Reads designs: the seam to the design layer.
pub trait DesignStore {
    /// The design a file holds, or `None` when it cannot be read.
    fn open_design(&self, file: &DataFile) -> Option<ModelRef>;
}

impl<F: Fn(&DataFile) -> Option<ModelRef>> DesignStore for F {
    fn open_design(&self, file: &DataFile) -> Option<ModelRef> {
        self(file)
    }
}

/// Input of a drawing creation (§5.2). Setters taking raw values reject values outside the
/// enumeration.
#[derive(Clone, Debug)]
pub struct CreateDrawingInput {
    design: DataFile,
    mode: DrawingCreationModes,
    content: DrawingContentTypes,
    base_document: BaseDocumentTypes,
    standard: DrawingStandardTypes,
    template: Option<DataFile>,
    units: DrawingUnitTypes,
    sheet_size: SheetSizes,
    custom_size: Option<CustomSheetSize>,
    orientation: SheetOrientationTypes,
    sheet_creation: SheetCreationTypes,
    automation: AutomationPreferences,
    configuration: String,
}

fn rejected() -> DrawingError {
    crate::error::rejected_value()
}

impl CreateDrawingInput {
    /// The design file.
    #[must_use]
    pub fn design(&self) -> &DataFile {
        &self.design
    }

    /// The creation mode.
    #[must_use]
    pub fn creation_mode(&self) -> DrawingCreationModes {
        self.mode
    }

    /// Sets the creation mode (0 automatic, 1 manual).
    pub fn set_creation_mode(&mut self, raw: i32) -> DrawingResult<()> {
        self.mode = DrawingCreationModes::from_raw(raw).ok_or_else(rejected)?;
        Ok(())
    }

    /// What an automatic drawing shows.
    #[must_use]
    pub fn content(&self) -> DrawingContentTypes {
        self.content
    }

    /// Sets the content (0 full assembly, 1 visible only).
    pub fn set_content(&mut self, raw: i32) -> DrawingResult<()> {
        self.content = DrawingContentTypes::from_raw(raw).ok_or_else(rejected)?;
        Ok(())
    }

    /// Scratch or template.
    #[must_use]
    pub fn base_document_type(&self) -> BaseDocumentTypes {
        self.base_document
    }

    /// Sets scratch (0) or template (1).
    pub fn set_base_document_type(&mut self, raw: i32) -> DrawingResult<()> {
        self.base_document = BaseDocumentTypes::from_raw(raw).ok_or_else(rejected)?;
        Ok(())
    }

    /// The drawing standard.
    #[must_use]
    pub fn standard(&self) -> DrawingStandardTypes {
        self.standard
    }

    /// Sets the standard; a sheet size of the other standard (or a custom size) falls back
    /// to the standard's default size.
    pub fn set_standard(&mut self, raw: i32) -> DrawingResult<()> {
        let s = DrawingStandardTypes::from_raw(raw).ok_or_else(rejected)?;
        self.standard = s;
        let keep = match s {
            DrawingStandardTypes::Iso => self.sheet_size.is_iso(),
            DrawingStandardTypes::Asme => self.sheet_size.is_asme(),
        };
        if !keep {
            self.sheet_size = SheetSizes::default_for(s);
        }
        Ok(())
    }

    /// The template file.
    #[must_use]
    pub fn template_file(&self) -> Option<&DataFile> {
        self.template.as_ref()
    }

    /// Sets the template; it must be an `f2t` file.
    pub fn set_template_file(&mut self, file: Option<&DataFile>) -> DrawingResult<()> {
        let f = file.ok_or_else(|| DrawingError::bad_call("the template file is missing"))?;
        if f.file_extension() != "f2t" {
            return Err(DrawingError::bad_call("the template must be an f2t file"));
        }
        self.template = Some(f.clone());
        Ok(())
    }

    /// The document unit.
    #[must_use]
    pub fn units(&self) -> DrawingUnitTypes {
        self.units
    }

    /// Sets the unit (0 mm, 1 inch).
    pub fn set_units(&mut self, raw: i32) -> DrawingResult<()> {
        self.units = DrawingUnitTypes::from_raw(raw).ok_or_else(rejected)?;
        Ok(())
    }

    /// The sheet size.
    #[must_use]
    pub fn sheet_size(&self) -> SheetSizes {
        self.sheet_size
    }

    /// Sets a standard sheet size of the current standard; custom sizes are set through
    /// [`set_custom_size`](Self::set_custom_size).
    pub fn set_sheet_size(&mut self, size: SheetSizes) -> DrawingResult<()> {
        if size == SheetSizes::Custom {
            return Err(DrawingError::bad_call(
                "a custom sheet size is set through the custom size",
            ));
        }
        if !size.valid_for_standard(self.standard) {
            return Err(DrawingError::bad_call(
                "the sheet size does not belong to the drawing standard",
            ));
        }
        self.sheet_size = size;
        self.orientation = size.effective_orientation(self.orientation);
        Ok(())
    }

    /// A fresh custom size object (420 x 297, 2 x 2 zones); it replaces the stored one.
    pub fn custom_size(&mut self) -> CustomSheetSize {
        let c = CustomSheetSize::default();
        self.custom_size = Some(c);
        c
    }

    /// Copies a custom size in (width, height, horizontal then vertical zones, each through
    /// its checks) and selects the custom sheet size. The custom size must have been read
    /// first.
    pub fn set_custom_size(&mut self, value: Option<&CustomSheetSize>) -> DrawingResult<()> {
        let v = value.ok_or_else(|| DrawingError::bad_call("the custom size is missing"))?;
        let stored = self
            .custom_size
            .as_mut()
            .ok_or_else(|| DrawingError::bad_call("read the custom size before setting it"))?;
        let bad = || DrawingError::bad_call("the custom sheet size values are not valid");
        stored.set_width(v.width()).map_err(|_| bad())?;
        stored.set_height(v.height()).map_err(|_| bad())?;
        stored
            .set_horizontal_zones(v.horizontal_zones())
            .map_err(|_| bad())?;
        stored
            .set_vertical_zones(v.vertical_zones())
            .map_err(|_| bad())?;
        self.sheet_size = SheetSizes::Custom;
        Ok(())
    }

    /// The orientation.
    #[must_use]
    pub fn orientation_type(&self) -> SheetOrientationTypes {
        self.orientation
    }

    /// Sets the orientation (0 landscape, 1 portrait). On a custom size the value is
    /// accepted but not stored; portrait is refused on sizes that do not allow it.
    pub fn set_orientation_type(&mut self, raw: i32) -> DrawingResult<()> {
        let o = SheetOrientationTypes::from_raw(raw);
        if self.sheet_size == SheetSizes::Custom {
            o.ok_or_else(rejected)?;
            return Ok(());
        }
        if o == Some(SheetOrientationTypes::Portrait) && !self.sheet_size.portrait_allowed() {
            return Err(crate::drawing::portrait_error(self.sheet_size));
        }
        self.orientation = o.ok_or_else(rejected)?;
        Ok(())
    }

    /// First level only or all levels.
    #[must_use]
    pub fn sheet_creation_type(&self) -> SheetCreationTypes {
        self.sheet_creation
    }

    /// Sets the sheet creation type (0 first level, 1 all levels).
    pub fn set_sheet_creation_type(&mut self, raw: i32) -> DrawingResult<()> {
        self.sheet_creation = SheetCreationTypes::from_raw(raw).ok_or_else(rejected)?;
        Ok(())
    }

    /// The automation preferences (live).
    pub fn automation_preferences(&mut self) -> &mut AutomationPreferences {
        &mut self.automation
    }

    /// The configuration name (empty: the design's active configuration).
    #[must_use]
    pub fn configuration(&self) -> &str {
        &self.configuration
    }

    /// Sets the configuration name; `None` is stored as empty.
    pub fn set_configuration(&mut self, name: Option<&str>) {
        self.configuration = name.unwrap_or_default().to_string();
    }
}

/// The result of a drawing creation.
#[derive(Debug)]
pub struct DrawingCreation {
    /// The new drawing.
    pub drawing: Drawing,
    /// True in automatic mode, where the public API returns the new document's file; false
    /// in manual mode, where it returns nothing.
    pub returns_file: bool,
}

/// Creates drawings from designs (§5.1).
#[derive(Clone, Copy, Debug, Default)]
pub struct DrawingManager;

impl DrawingManager {
    /// A manager (a new, stateless object on every call).
    #[must_use]
    pub fn get() -> Self {
        Self
    }

    /// A creation input bound to a design file (exactly `f3d`) and a mode (0 or 1).
    pub fn create_drawing_input(
        &self,
        design: Option<&DataFile>,
        creation_mode: i32,
    ) -> DrawingResult<CreateDrawingInput> {
        let design = design.ok_or_else(|| DrawingError::bad_call("the design file is missing"))?;
        if design.file_extension() != "f3d" {
            return Err(DrawingError::bad_call("the design must be an f3d file"));
        }
        let mut input = CreateDrawingInput {
            design: design.clone(),
            mode: DrawingCreationModes::Automatic,
            content: DrawingContentTypes::FullAssembly,
            base_document: BaseDocumentTypes::FromScratch,
            standard: DrawingStandardTypes::Iso,
            template: None,
            units: DrawingUnitTypes::Millimeter,
            sheet_size: SheetSizes::A3Iso,
            custom_size: None,
            orientation: SheetOrientationTypes::Landscape,
            sheet_creation: SheetCreationTypes::FirstLevelOnly,
            automation: AutomationPreferences::default(),
            configuration: String::new(),
        };
        input
            .set_creation_mode(creation_mode)
            .map_err(|_| DrawingError::bad_call("the creation mode could not be set"))?;
        Ok(input)
    }

    /// Creates a drawing (§5.4): the design and template are read, the configuration is
    /// resolved, then the sheets are made.
    pub fn create_drawing(
        &self,
        input: Option<&CreateDrawingInput>,
        store: &dyn DesignStore,
    ) -> DrawingResult<DrawingCreation> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the creation input is missing"))?;
        let model = store
            .open_design(&input.design)
            .ok_or_else(|| DrawingError::bad_call("the design could not be read"))?;
        let from_template = input.base_document == BaseDocumentTypes::FromTemplate;
        let template = if from_template {
            let file = input
                .template
                .as_ref()
                .ok_or_else(|| DrawingError::bad_call("the template is missing"))?;
            Some(
                crate::persistence::open_source_file(file, "f2t")
                    .map_err(|_| DrawingError::bad_call("the template could not be read"))?,
            )
        } else {
            None
        };
        let has_placeholders = template
            .as_ref()
            .is_some_and(|t| t.sheets.iter().any(|s| !s.content.views.is_empty()));
        if input.mode == DrawingCreationModes::Manual && !(from_template && has_placeholders) {
            return Err(DrawingError::bad_call(
                "manual creation needs a template with view placeholders",
            ));
        }
        let mut drawing = match template {
            Some(t) => t,
            None => scratch_drawing(input)?,
        };
        let configuration = resolve_configuration(&model, &input.configuration)?;
        drawing.name = format!("{} Drawing", model.name());
        drawing.reference = None;
        drawing.set_model_reference(model, configuration);
        drawing.automation = input.automation.clone();
        match input.mode {
            DrawingCreationModes::Manual => {
                drawing.apply_template(input.sheet_creation == SheetCreationTypes::AllLevels)?;
            }
            DrawingCreationModes::Automatic => {
                drawing.clear_sheets_for_layout();
                drawing.automatic_layout(input)?;
            }
        }
        Ok(DrawingCreation {
            drawing,
            returns_file: input.mode == DrawingCreationModes::Automatic,
        })
    }
}

fn scratch_drawing(input: &CreateDrawingInput) -> DrawingResult<Drawing> {
    let custom = if input.sheet_size == SheetSizes::Custom {
        let c = input.custom_size.unwrap_or_default();
        let (limit, factor) = match input.units {
            DrawingUnitTypes::Inch => (200.0, 25.4),
            DrawingUnitTypes::Millimeter => (5000.0, 1.0),
        };
        for v in [c.width(), c.height()] {
            if v <= 0.0 || v > limit {
                return Err(DrawingError::bad_call(format!(
                    "the custom sheet size must be greater than 0 and at most {limit}"
                )));
            }
        }
        Some((
            c.width() * factor,
            c.height() * factor,
            c.horizontal_zones(),
            c.vertical_zones(),
        ))
    } else {
        None
    };
    let orientation = input.sheet_size.effective_orientation(input.orientation);
    Ok(Drawing::with_sheet(
        input.standard,
        input.units,
        input.sheet_size,
        orientation,
        custom,
    ))
}

/// Resolves the configuration to show (§5.4 step 12).
fn resolve_configuration(model: &ModelRef, name: &str) -> DrawingResult<Option<String>> {
    let names = model.configurations();
    if name.is_empty() {
        if names.is_empty() {
            return Ok(None);
        }
        return match model.active_configuration() {
            Some(a) if names.contains(&a) => Ok(Some(a)),
            _ => Err(DrawingError::bad_call(
                "the design's active configuration is unknown",
            )),
        };
    }
    if names.is_empty() {
        return Err(DrawingError::bad_call(
            "a configuration was given for a design without configurations",
        ));
    }
    if names.iter().any(|n| n == name) {
        Ok(Some(name.to_string()))
    } else {
        Err(DrawingError::bad_call(
            "the design has no configuration of that name",
        ))
    }
}

/// One design component that gets sheets of its own.
#[derive(Clone, Debug)]
struct SheetComponent {
    /// The component name (`None`: the whole design).
    component: Option<String>,
    /// The name its sheets are named after.
    sheet_name: String,
    /// The components an assembly's views show (itself and every deeper component); `None`
    /// for a part, and for the main assembly, whose views show the whole design.
    members: Option<Vec<String>>,
    /// Whether the component is sheet metal.
    sheet_metal: bool,
}

impl SheetComponent {
    /// The components the views of this component's sheets are limited to.
    fn view_components(&self) -> Option<Vec<String>> {
        self.members
            .clone()
            .or_else(|| self.component.clone().map(|c| vec![c]))
    }

    fn is_assembly(&self) -> bool {
        self.members.is_some()
    }
}

/// The components of a pre-ordered component list (browser order, depth first, parents
/// before their children) that get sheets, each distinct component once: with `all_levels`
/// false only first-level components. A component followed by deeper ones is a
/// sub-assembly owning that run. A linked component is left out with everything under it
/// unless the preferences include linked components. In automatic mode (`automatic`) a
/// component matching an omission keyword gets no sheet but its children are still
/// visited, and parts holding only meshes are left out unless the preferences include them.
/// Detecting fasteners by geometry finds nothing locally.
fn sheet_components(
    model: &ModelRef,
    comps: &[ModelComponent],
    all_levels: bool,
    g: &GlobalPreferences,
    automatic: bool,
) -> Vec<SheetComponent> {
    let mut seen: Vec<&str> = Vec::new();
    let mut out = Vec::new();
    // The level of a linked component whose subtree is being skipped.
    let mut skipping: Option<u32> = None;
    for (i, c) in comps.iter().enumerate() {
        if skipping.is_some_and(|l| c.level > l) {
            continue;
        }
        skipping = None;
        if !all_levels && c.level > 1 {
            continue;
        }
        if c.external && !g.is_external_components_included {
            skipping = Some(c.level);
            continue;
        }
        if seen.contains(&c.name.as_str()) {
            continue;
        }
        seen.push(&c.name);
        let run: Vec<String> = comps[i + 1..]
            .iter()
            .take_while(|d| d.level > c.level)
            .map(|d| d.name.clone())
            .collect();
        let members = (!run.is_empty()).then(|| {
            let mut m = vec![c.name.clone()];
            m.extend(run);
            m
        });
        if automatic && g.omits(&c.name) {
            continue;
        }
        if automatic && members.is_none() && c.mesh_only && !g.is_mesh_bodies_included {
            continue;
        }
        out.push(SheetComponent {
            component: Some(c.name.clone()),
            sheet_name: c.occurrence_name().to_string(),
            sheet_metal: members.is_none() && model.component_flat_pattern(&c.name).is_some(),
            members,
        });
    }
    out
}

/// What a template sheet is for, read from the set of design kinds its root views recorded.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TemplateSheetType {
    /// No views: kept as it is (moved to the end when it follows the first typed sheet).
    Untyped,
    /// Views of a mix of kinds no other type covers: not repeated, and removed.
    Mixed,
    /// Main or sub-assembly views only: repeated for the main assembly and each collected
    /// sub-assembly.
    Assembly,
    /// Component views only: repeated once per part that is not sheet metal.
    ComponentDetail,
    /// Folded-model and/or flat-pattern views only: repeated once per sheet-metal part.
    SheetMetalDetail,
}


fn view_parameters(
    d: &Drawing,
    prefs: &DrawingViewPreferences,
    orientation: ViewOrientationTypes,
) -> DrawingResult<crate::view::BaseViewInput> {
    let mut input = d.create_base_view_input();
    let p = &mut input.view_parameters;
    p.set_orientation(orientation)?;
    p.set_style(prefs.style())?;
    p.set_tangent_edges_type(prefs.tangent_edges_type())?;
    p.is_show_interference_edges = prefs.is_show_interference_edges;
    p.is_show_thread_edges = prefs.is_show_thread_edges;
    p.center_mark_options = prefs.center_mark_options;
    p.center_line_options = prefs.center_line_options;
    Ok(input)
}

impl Drawing {
    /// What a template sheet is for, from the set of design kinds of its root views: none,
    /// untyped; only main or sub-assembly, assembly; only component, component detail; only
    /// folded model and/or flat pattern, sheet-metal detail; any other mix, mixed.
    pub fn template_sheet_type(&self, sheet: SheetId) -> DrawingResult<TemplateSheetType> {
        use AutoDimensionModelType as K;
        let kinds: Vec<K> = self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .filter(|v| v.parent().is_none())
            .map(|v| self.view_model_type(v.id()))
            .collect::<DrawingResult<_>>()?;
        let only = |allowed: &[K]| !kinds.is_empty() && kinds.iter().all(|k| allowed.contains(k));
        Ok(if only(&[K::MainAssembly, K::SubAssembly]) {
            TemplateSheetType::Assembly
        } else if only(&[K::Component]) {
            TemplateSheetType::ComponentDetail
        } else if only(&[K::FoldedModel, K::FlatPattern]) {
            TemplateSheetType::SheetMetalDetail
        } else if kinds.is_empty() {
            TemplateSheetType::Untyped
        } else {
            TemplateSheetType::Mixed
        })
    }

    /// The items a template is applied to, in order, each with the sheet type it takes: the
    /// main assembly (a design with components) or the single part, then the collected
    /// components in browser order (root plus first-level components, or every level when
    /// `all_levels`; omission keywords do not apply), a component with children as an
    /// assembly, a sheet-metal part as sheet-metal detail and any other part as component
    /// detail.
    fn template_items(&self, all_levels: bool) -> Vec<(TemplateSheetType, SheetComponent)> {
        let mut items = Vec::new();
        let Some(r) = &self.reference else {
            return items;
        };
        let comps = r.model.components(r.configuration.as_deref());
        let root = SheetComponent {
            component: None,
            sheet_name: r.model.name(),
            members: None,
            sheet_metal: r.model.flat_pattern().is_some(),
        };
        let kind = |c: &SheetComponent| {
            if c.is_assembly() {
                TemplateSheetType::Assembly
            } else if c.sheet_metal {
                TemplateSheetType::SheetMetalDetail
            } else {
                TemplateSheetType::ComponentDetail
            }
        };
        if comps.is_empty() {
            items.push((kind(&root), root));
            return items;
        }
        items.push((TemplateSheetType::Assembly, root));
        let g = &self.automation.global_preferences;
        for c in sheet_components(&r.model, &comps, all_levels, g, false) {
            items.push((kind(&c), c));
        }
        items
    }

    fn root_view_ids(&self, sheet: SheetId) -> DrawingResult<Vec<ViewId>> {
        Ok(self
            .sheet(sheet)?
            .content
            .views
            .iter()
            .filter(|v| v.parent().is_none())
            .map(|v| v.id())
            .collect())
    }

    /// Applies a template to the new design (manual creation): every sheet is typed with
    /// [`template_sheet_type`](Self::template_sheet_type). The items of
    /// [`template_items`](Self::template_items) are taken in order; each takes every template
    /// sheet of its type in sheet order, the first time as that sheet itself and after that
    /// as a copy added at the end, its views showing the item and named after the design
    /// (main assembly, single part) or the component's occurrence. Typed sheets no item took
    /// and mixed sheets go. Sheets without views stay; those after the first typed sheet move
    /// to the end, in order. When no sheet would be left, a new sheet with the first template
    /// sheet's paper, border and title block and the default name is added first. Every view
    /// is then recomputed.
    fn apply_template(&mut self, all_levels: bool) -> DrawingResult<()> {
        let items = self.template_items(all_levels);
        let mut sheets = Vec::new();
        for s in self.sheet_ids() {
            sheets.push((s, self.template_sheet_type(s)?));
        }
        let mut taken: Vec<SheetId> = Vec::new();
        for (kind, item) in &items {
            for (sheet, _) in sheets.iter().filter(|(_, k)| k == kind) {
                let s = if taken.contains(sheet) {
                    let name = self.unique_automatic_sheet_name(&item.sheet_name, None);
                    let copy = self.copy_sheet(*sheet, &name, false)?;
                    let at = self.sheet_index(copy)?;
                    let moved = self.sheets.remove(at);
                    self.sheets.push(moved);
                    copy
                } else {
                    taken.push(*sheet);
                    let name = self.unique_automatic_sheet_name(&item.sheet_name, Some(*sheet));
                    self.set_sheet_name(*sheet, &name)?;
                    *sheet
                };
                for v in self.root_view_ids(s)? {
                    self.set_view_components(v, item.view_components())?;
                }
            }
        }
        let first_typed = sheets
            .iter()
            .position(|(_, k)| *k != TemplateSheetType::Untyped);
        let doomed: Vec<SheetId> = sheets
            .iter()
            .filter(|(s, k)| *k != TemplateSheetType::Untyped && !taken.contains(s))
            .map(|(s, _)| *s)
            .collect();
        if let Some(first) = first_typed {
            for (s, _) in sheets[first..]
                .iter()
                .filter(|(_, k)| *k == TemplateSheetType::Untyped)
            {
                let at = self.sheet_index(*s)?;
                let moved = self.sheets.remove(at);
                self.sheets.push(moved);
            }
        }
        if !doomed.is_empty() && doomed.len() == self.sheets.len() {
            self.activate_sheet(sheets[0].0)?;
            self.add_sheet(&SheetInput::default())?;
        }
        for s in doomed {
            self.delete_sheet(s)?;
        }
        self.update_placeholders()
    }

    /// Recomputes every view of a manual drawing for its new design.
    fn update_placeholders(&mut self) -> DrawingResult<()> {
        let roots: Vec<ViewId> = self
            .sheets
            .iter()
            .flat_map(|s| s.content.views.iter())
            .filter(|v| v.parent().is_none())
            .map(|v| v.id())
            .collect();
        for v in roots {
            self.regenerate_view(v)?;
        }
        self.refresh_dimension_values();
        Ok(())
    }

    /// Keeps one sheet (the first, emptied) as the format of the generated sheets.
    fn clear_sheets_for_layout(&mut self) {
        self.sheets.truncate(1);
        if let Some(s) = self.sheets.first_mut() {
            s.content = crate::content::SheetContent::default();
            self.active = s.id;
        }
    }

    /// A sheet for the next layout, named after a design or occurrence name: the kept first
    /// sheet when it is still unused, otherwise a new one after the last.
    fn layout_sheet(&mut self, used: &mut bool, raw_name: &str) -> DrawingResult<SheetId> {
        if !*used {
            *used = true;
            let id = self.sheets[0].id;
            let name = self.unique_automatic_sheet_name(raw_name, Some(id));
            self.set_sheet_name(id, &name)?;
            return Ok(id);
        }
        let last = self
            .sheets
            .last()
            .map(|s| s.id)
            .ok_or_else(DrawingError::deleted)?;
        self.activate_sheet(last)?;
        let name = self.unique_automatic_sheet_name(raw_name, None);
        self.add_sheet(&SheetInput { name })
    }

    /// The centre of a sheet's paper (the origin when the paper size is not known).
    fn paper_centre(&self, sheet: SheetId) -> DrawingResult<Point2> {
        let (w, h) = self.sheet(sheet)?.paper_mm;
        Ok(if w > 0.0 && h > 0.0 {
            Point2::new(w / 2.0, h / 2.0)
        } else {
            Point2::ORIGIN
        })
    }

    /// Adds a base view at the automatic scale, limited to some components.
    fn layout_base(
        &mut self,
        sheet: SheetId,
        prefs: &DrawingViewPreferences,
        orientation: ViewOrientationTypes,
        components: Option<Vec<String>>,
        at: Point2,
    ) -> DrawingResult<ViewId> {
        let mut input = view_parameters(self, prefs, orientation)?;
        input.placement_point = Some(DrawingPoint::create(self.from_paper(at)));
        let v = self.add_base_view(sheet, &input)?;
        if components.is_some() {
            self.set_view_components(v, components)?;
        }
        Ok(v)
    }

    /// The projected views of a component, folded or flat-pattern base view: the
    /// orthogonal candidates with repeats removed, then (when asked) the isometric view in
    /// its corner zone.
    fn layout_projections(
        &mut self,
        sheet: SheetId,
        base: ViewId,
        orthogonal: bool,
        isometric: bool,
    ) -> DrawingResult<()> {
        let units = self.settings.units();
        let layout = self.automation.view_layout_preferences;
        if orthogonal {
            self.add_projections(sheet, base, layout.kept_projections(units))?;
        }
        if isometric {
            self.add_corner_isometric(sheet, base, layout.isometric_corner(units))?;
        }
        Ok(())
    }

    /// The automatic steps of a generated sheet after its views are made, each run only
    /// when its switch is on: automatic breaks (drawing-wide switch) on the base views;
    /// auto-dimension once per base view over its chain (global switch and the design kind's
    /// switch); center marks and lines follow the views' options as the views are computed;
    /// nest; automatic scale; arrange the dimensions; a second automatic scale only when the
    /// views no longer fit; a final nest. Isometric base views (the folded model on a
    /// flat-pattern sheet) are neither broken nor dimensioned.
    fn finish_layout_sheet(
        &mut self,
        sheet: SheetId,
        dims: &AutoDimensionPreferences,
        model_type: AutoDimensionModelType,
    ) -> DrawingResult<()> {
        let target = self.automation.view_layout_preferences.nest_target;
        let mut roots = Vec::new();
        for v in self.root_view_ids(sheet)? {
            if !Self::is_isometric_root(self.view(v)?) {
                roots.push(v);
            }
        }
        if self.automation.global_preferences.is_auto_break_enabled && !roots.is_empty() {
            self.auto_break_with(sheet, &roots, BreakLimits::AUTOMATIC)?;
        }
        if self.automation.global_preferences.is_auto_dimension_enabled
            && dims.is_auto_dimension_enabled
        {
            for v in roots {
                let mut input = self.create_auto_dimension_input(sheet)?;
                input.set_view(Some(v))?;
                input.set_dimension_strategy(dims.dimension_strategy_type);
                input.set_model_type(Some(model_type));
                self.auto_dimension(sheet, Some(&input))?;
            }
        }
        if dims.is_auto_nest_views_enabled {
            self.nest_sheet_views(sheet, target)?;
        }
        if dims.is_auto_scale_views_enabled {
            self.auto_scale_sheet_views(sheet, dims.view_fit_type)?;
        }
        if dims.is_arrange_dimensions_enabled {
            let arrange_only = AutoDimensionPreferences {
                is_auto_scale_views_enabled: false,
                is_auto_nest_views_enabled: false,
                ..*dims
            };
            self.tidy_up_with(sheet, &arrange_only)?;
        }
        if dims.is_auto_scale_views_enabled && !self.sheet_views_fit(sheet)? {
            self.auto_scale_sheet_views(sheet, dims.view_fit_type)?;
        }
        if dims.is_auto_nest_views_enabled {
            self.nest_sheet_views(sheet, target)?;
        }
        Ok(())
    }

    /// The isometric sheet and the orthogonal sheet of the main assembly (`assembly` without
    /// members) or a sub-assembly. The isometric sheet holds the isometric view at the
    /// automatic scale at the paper centre and runs no automatic step. The orthogonal sheet
    /// holds the front view and exactly two projections (see
    /// [`add_assembly_projections`](Self::add_assembly_projections)), then runs the
    /// automatic steps.
    fn layout_assembly(
        &mut self,
        prefs: &AssemblyPreferences,
        assembly: &SheetComponent,
        input: &CreateDrawingInput,
        used: &mut bool,
    ) -> DrawingResult<()> {
        let all_levels = input.sheet_creation == SheetCreationTypes::AllLevels;
        let visible_only = input.content == DrawingContentTypes::VisibleOnly;
        let kind = if assembly.is_assembly() {
            AutoDimensionModelType::SubAssembly
        } else {
            AutoDimensionModelType::MainAssembly
        };
        for (sheet_prefs, iso) in [
            (&prefs.iso_view_sheet_preferences, true),
            (&prefs.orthogonal_view_sheet_preferences, false),
        ] {
            if !sheet_prefs.is_sheet_created {
                continue;
            }
            let sheet = self.layout_sheet(used, &assembly.sheet_name)?;
            let at = self.paper_centre(sheet)?;
            let orientation = if iso {
                ViewOrientationTypes::IsoTopRight
            } else {
                ViewOrientationTypes::Front
            };
            let base = self.layout_base(
                sheet,
                &prefs.drawing_view_preferences,
                orientation,
                assembly.members.clone(),
                at,
            )?;
            if !iso {
                let units = self.settings.units();
                let kept = self
                    .automation
                    .view_layout_preferences
                    .kept_projections(units);
                self.add_assembly_projections(sheet, base, kept)?;
            }
            if sheet_prefs.is_parts_list_included {
                self.add_parts_list(
                    sheet,
                    sheet_prefs.parts_list_location_type,
                    all_levels,
                    visible_only,
                )?;
            }
            if !iso {
                self.finish_layout_sheet(sheet, &prefs.auto_dimension_preferences, kind)?;
            }
        }
        Ok(())
    }

    /// The sheet of a part, or the folded sheet of a sheet-metal part.
    fn layout_part(
        &mut self,
        prefs: &ComponentPreferences,
        kind: AutoDimensionModelType,
        part: &SheetComponent,
        used: &mut bool,
    ) -> DrawingResult<()> {
        let sheet = self.layout_sheet(used, &part.sheet_name)?;
        let at = self.paper_centre(sheet)?;
        let base = self.layout_base(
            sheet,
            &prefs.drawing_view_preferences,
            ViewOrientationTypes::Front,
            part.view_components(),
            at,
        )?;
        let v = prefs.sheet_view_preferences;
        self.layout_projections(
            sheet,
            base,
            v.is_orthogonal_view_added,
            v.is_isometric_view_added,
        )?;
        self.finish_layout_sheet(sheet, &prefs.auto_dimension_preferences, kind)
    }

    /// The flat-pattern sheet of a sheet-metal part: the flat pattern as base view with its
    /// orthogonal projections (repeats removed) and the whole pipeline; the folded model's
    /// isometric view when asked (a base view of its own at the automatic scale, made in the
    /// top-right corner zone and nested on its own); the bend table.
    fn layout_flat_pattern(&mut self, part: &SheetComponent, used: &mut bool) -> DrawingResult<()> {
        let prefs = self.automation.flat_pattern_preferences.clone();
        let sheet = self.layout_sheet(used, &part.sheet_name)?;
        let at = self.paper_centre(sheet)?;
        let v = self.add_flat_pattern_view(
            sheet,
            at,
            0.0,
            &prefs.drawing_view_preferences,
            part.component.clone(),
        )?;
        self.layout_projections(sheet, v, true, false)?;
        let o = &prefs.orthogonal_view_sheet_preferences;
        if o.is_folded_model_isometric_view_added
            && let Some((lo, hi)) = self.view(v)?.extent_mm()
        {
            let folded = self
                .automation
                .folded_model_preferences
                .drawing_view_preferences
                .clone();
            let c = self.view(v)?.center_mm();
            let corner = Point2::new(c.x + 2.0 * (hi.x - lo.x), c.y + 2.0 * (hi.y - lo.y));
            let mut input = view_parameters(self, &folded, ViewOrientationTypes::IsoTopRight)?;
            input.placement_point = Some(DrawingPoint::create(self.from_paper(corner)));
            let iso = self.add_base_view(sheet, &input)?;
            if part.component.is_some() {
                self.set_view_components(iso, part.view_components())?;
            }
            self.keep_in_printable(sheet, iso)?;
        }
        if o.is_bend_table_included {
            let (w, h) = self.sheet(sheet)?.paper_mm;
            let mut input = self.create_bend_table_input();
            input.set_view(Some(v))?;
            let t = self.add_bend_table(sheet, Some(&input))?;
            let corner = o.bend_table_location;
            let inset = crate::table::TABLE_INSET_MM;
            let at = match corner {
                TableLocationTypes::TopLeft => Point2::new(inset, h - inset),
                TableLocationTypes::TopRight => Point2::new(w - inset, h - inset),
                TableLocationTypes::BottomLeft => Point2::new(inset, inset),
                TableLocationTypes::BottomRight => Point2::new(w - inset, inset),
            };
            self.place_table_corner(t, corner, at)?;
        }
        self.finish_layout_sheet(
            sheet,
            &prefs.auto_dimension_preferences,
            AutoDimensionModelType::FlatPattern,
        )
    }

    /// The folded sheet then the flat-pattern sheet of a sheet-metal part, each when its
    /// switch is on.
    fn layout_sheet_metal(&mut self, part: &SheetComponent, used: &mut bool) -> DrawingResult<()> {
        let g = self.automation.global_preferences.clone();
        if g.is_folded_model_sheet_generated {
            let prefs = self.automation.folded_model_preferences.clone();
            self.layout_part(&prefs, AutoDimensionModelType::FoldedModel, part, used)?;
        }
        if g.is_flat_pattern_sheet_generated {
            self.layout_flat_pattern(part, used)?;
        }
        Ok(())
    }

    /// Lays out the sheets of an automatic drawing: the main assembly first (isometric, then
    /// orthogonal sheet), then the collected components in browser order, depth first,
    /// parents before their children, each distinct component once (see
    /// [`sheet_components`]). A sub-assembly gets its isometric then orthogonal sheet, a part
    /// its component sheet, a sheet-metal part its folded then its flat-pattern sheet. A
    /// design without components is one part. Storyboard sheets need animation data, which
    /// designs read locally do not carry: with the storyboard switch on, none is made.
    fn automatic_layout(&mut self, input: &CreateDrawingInput) -> DrawingResult<()> {
        let Some(r) = self.reference.clone() else {
            return Ok(());
        };
        let g = self.automation.global_preferences.clone();
        let visible_only = input.content == DrawingContentTypes::VisibleOnly;
        let comps: Vec<ModelComponent> = r
            .model
            .components(r.configuration.as_deref())
            .into_iter()
            .filter(|c| !visible_only || c.visible)
            .collect();
        let root = SheetComponent {
            component: None,
            sheet_name: r.model.name(),
            members: None,
            sheet_metal: r.model.flat_pattern().is_some(),
        };
        let mut used = false;
        if comps.is_empty() {
            if root.sheet_metal {
                self.layout_sheet_metal(&root, &mut used)?;
            } else if g.is_component_sheet_generated {
                let prefs = self.automation.component_preferences.clone();
                self.layout_part(&prefs, AutoDimensionModelType::Component, &root, &mut used)?;
            }
        } else {
            if g.is_main_assembly_sheet_generated {
                let prefs = self.automation.main_assembly_preferences.clone();
                self.layout_assembly(&prefs, &root, input, &mut used)?;
            }
            let all_levels = input.sheet_creation == SheetCreationTypes::AllLevels;
            for c in sheet_components(&r.model, &comps, all_levels, &g, true) {
                if c.is_assembly() {
                    if g.is_sub_assembly_sheet_generated {
                        let prefs = self.automation.sub_assembly_preferences.clone();
                        self.layout_assembly(&prefs, &c, input, &mut used)?;
                    }
                } else if c.sheet_metal {
                    self.layout_sheet_metal(&c, &mut used)?;
                } else if g.is_component_sheet_generated {
                    let prefs = self.automation.component_preferences.clone();
                    self.layout_part(&prefs, AutoDimensionModelType::Component, &c, &mut used)?;
                }
            }
        }
        let first = self.sheets[0].id;
        self.activate_sheet(first)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::ViewTypes;
    use crate::model::{ModelBend, ModelBody, ModelFlatPattern, StaticModel};
    use crate::preferences::IsometricCornerTypes;
    use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};
    use std::sync::Arc;

    fn store(model: StaticModel) -> impl Fn(&DataFile) -> Option<ModelRef> {
        let m: ModelRef = Arc::new(model);
        move |_f: &DataFile| Some(m.clone())
    }

    fn design() -> DataFile {
        DataFile::new("plate.f3d")
    }

    fn part() -> StaticModel {
        StaticModel::new("Plate").with_body(ModelBody::new(
            "b",
            "Plate",
            crate::test_support::block(6.0, 4.0, 1.0),
        ))
    }

    /// An axis box `l` x `w` x `h` (cm) from the corner `(x, y, z)`.
    fn bx(x: f64, y: f64, z: f64, l: f64, w: f64, h: f64) -> BRepBody {
        let obb = OrientedBoundingBox3D::create(
            Point3::new(x + l / 2.0, y + w / 2.0, z + h / 2.0),
            Vector3::X,
            Vector3::Y,
            l,
            w,
            h,
        )
        .unwrap();
        TemporaryBRepManager::get().create_box(&obb).unwrap()
    }

    fn model_of(name: &str, bodies: Vec<BRepBody>) -> StaticModel {
        bodies
            .into_iter()
            .enumerate()
            .fold(StaticModel::new(name), |m, (i, b)| {
                m.with_body(ModelBody::new(format!("b{i}"), name, b))
            })
    }

    fn comp(name: &str, occurrence: &str, level: u32) -> ModelComponent {
        ModelComponent {
            name: name.into(),
            occurrence: occurrence.into(),
            quantity: 1,
            level,
            visible: true,
            ..ModelComponent::default()
        }
    }

    fn create(model: StaticModel, set: impl FnOnce(&mut CreateDrawingInput)) -> Drawing {
        let m = DrawingManager::get();
        let mut input = m.create_drawing_input(Some(&design()), 0).unwrap();
        set(&mut input);
        m.create_drawing(Some(&input), &store(model))
            .unwrap()
            .drawing
    }

    fn names(d: &Drawing) -> Vec<String> {
        d.sheets.iter().map(|s| s.name.clone()).collect()
    }

    fn sheet_named(d: &Drawing, name: &str) -> SheetId {
        d.sheets.iter().find(|s| s.name == name).unwrap().id
    }

    fn root(d: &Drawing, s: SheetId) -> &crate::view::View {
        d.sheet(s)
            .unwrap()
            .content
            .views
            .iter()
            .find(|v| v.parent().is_none())
            .unwrap()
    }

    /// The other views' offsets from the base view in base-view widths and heights.
    fn zones(d: &Drawing, s: SheetId) -> Vec<(i64, i64)> {
        let base = root(d, s);
        let (lo, hi) = base.extent_mm().unwrap();
        let (w, h) = (hi.x - lo.x, hi.y - lo.y);
        let c = base.center_mm();
        let mut z: Vec<(i64, i64)> = d
            .sheet(s)
            .unwrap()
            .content
            .views
            .iter()
            .filter(|v| v.id() != base.id())
            .map(|v| {
                let p = v.center_mm();
                let (zx, zy) = ((p.x - c.x) / w, (p.y - c.y) / h);
                assert!((zx - zx.round()).abs() < 1e-6 && (zy - zy.round()).abs() < 1e-6);
                (zx.round() as i64, zy.round() as i64)
            })
            .collect();
        z.sort_unstable();
        z
    }

    /// The offsets, in base-view widths, of the views in line with the base view.
    fn row_zones(d: &Drawing, s: SheetId) -> Vec<i64> {
        let base = root(d, s);
        let (lo, hi) = base.extent_mm().unwrap();
        let c = base.center_mm();
        let mut z: Vec<i64> = d
            .sheet(s)
            .unwrap()
            .content
            .views
            .iter()
            .filter(|v| v.id() != base.id() && (v.center_mm().y - c.y).abs() < 1e-6)
            .map(|v| {
                let zx = (v.center_mm().x - c.x) / (hi.x - lo.x);
                assert!((zx - zx.round()).abs() < 1e-6);
                zx.round() as i64
            })
            .collect();
        z.sort_unstable();
        z
    }

    /// A plate with ten thin ribs on its front face and ten on its back face, at places no
    /// mirror image of the other face's ribs takes.
    fn two_faced() -> Vec<BRepBody> {
        let mut v = vec![bx(0.0, 0.0, 0.0, 8.0, 16.0, 1.0)];
        for k in 0..10 {
            let k = f64::from(k);
            v.push(bx(0.2 + 0.75 * k, 0.3, 1.0, 0.15, 15.4, 0.5));
            v.push(bx(0.55 + 0.75 * k, 0.3, -0.5, 0.15, 15.4, 0.5));
        }
        v
    }

    /// An 8 x 6 x 4 box with low ribs on every face. Of each pair of opposite faces one has
    /// its ribs packed in the middle of the face and the other along its rim, so however one
    /// view is mirrored its ribs never lie on the other's; each face of a pair carries about
    /// as many rib edges as the other, several times the shared outline, so no view repeats
    /// another.
    fn asymmetric() -> Vec<BRepBody> {
        let (e, t, p) = (0.05, 0.1, 0.15);
        let at = |from: f64, k: u32| from + p * f64::from(k);
        let mut v = vec![bx(0.0, 0.0, 0.0, 8.0, 6.0, 4.0)];
        for k in 0..27 {
            // Front, middle: along Y.
            v.push(bx(at(2.0, k), 1.5, 4.0, t, 3.0, e));
            // Top, middle: along Z.
            v.push(bx(at(2.0, k), 6.0, 0.8, t, e, 2.4));
        }
        for y in [
            0.15, 0.3, 0.45, 0.6, 0.75, 0.9, 4.95, 5.1, 5.25, 5.4, 5.55, 5.7,
        ] {
            // Back, rim: along X.
            v.push(bx(0.5, y, -e, 7.0, t, e));
        }
        for k in 0..14 {
            // Right, middle: along Y.
            v.push(bx(8.0, 1.0, at(1.0, k), e, 4.0, t));
        }
        for y in [0.2, 0.4, 0.6, 5.2, 5.4, 5.6] {
            // Left, rim: along Z.
            v.push(bx(-e, y, 0.3, e, t, 3.4));
        }
        for z in [0.15, 0.3, 0.45, 0.6, 3.25, 3.4, 3.55, 3.7] {
            // Left, rim: along Y.
            v.push(bx(-e, 1.0, z, e, 4.0, t));
            // Bottom, rim: along X.
            v.push(bx(0.5, -e, z, 7.0, e, t));
        }
        for x in [0.2, 0.4, 0.6, 7.2, 7.4, 7.6] {
            // Bottom, rim: along Z.
            v.push(bx(x, -e, 1.0, t, e, 2.0));
        }
        v
    }

    fn flat(length: f64, bends: usize) -> ModelFlatPattern {
        ModelFlatPattern {
            body: ModelBody::new("f", "c", crate::test_support::block(length, 4.0, 0.1)),
            bends: (0..bends)
                .map(|i| ModelBend {
                    id: format!("B{}", i + 1),
                    up: true,
                    angle: 1.0,
                    radius: 0.1,
                })
                .collect(),
        }
    }

    #[test]
    fn inputs_check_their_values() {
        let m = DrawingManager::get();
        assert!(m.create_drawing_input(None, 0).is_err());
        assert!(
            m.create_drawing_input(Some(&DataFile::new("a.F3D")), 0)
                .is_err()
        );
        assert!(m.create_drawing_input(Some(&design()), 2).is_err());
        let mut i = m.create_drawing_input(Some(&design()), 1).unwrap();
        assert_eq!(i.creation_mode(), DrawingCreationModes::Manual);
        assert_eq!(i.sheet_size(), SheetSizes::A3Iso);
        i.set_standard(1).unwrap();
        assert_eq!(i.sheet_size(), SheetSizes::BAsme);
        assert!(i.set_sheet_size(SheetSizes::A2Iso).is_err());
        i.set_sheet_size(SheetSizes::EAsme).unwrap();
        assert!(i.set_orientation_type(1).is_err());
        assert!(
            i.set_custom_size(Some(&CustomSheetSize::default()))
                .is_err()
        );
        let mut c = i.custom_size();
        c.set_width(30.0).unwrap();
        i.set_custom_size(Some(&c)).unwrap();
        assert_eq!(i.sheet_size(), SheetSizes::Custom);
        // Orientation is accepted but not stored on a custom size.
        i.set_orientation_type(1).unwrap();
        assert_eq!(i.orientation_type(), SheetOrientationTypes::Landscape);
        assert!(i.set_orientation_type(3).is_err());
        assert!(i.set_template_file(Some(&DataFile::new("t.F2T"))).is_err());
        assert!(i.set_template_file(None).is_err());
        i.set_configuration(None);
        assert_eq!(i.configuration(), "");
    }

    #[test]
    fn automatic_part_drawing() {
        let m = DrawingManager::get();
        let input = m.create_drawing_input(Some(&design()), 0).unwrap();
        let out = m.create_drawing(Some(&input), &store(part())).unwrap();
        assert!(out.returns_file);
        let d = out.drawing;
        // One sheet, named after the design, with the front view and the right and top
        // views two view sizes away (the other projections repeat these), dimensioned.
        assert_eq!(names(&d), ["Plate"]);
        let s = d.sheet_ids()[0];
        assert_eq!(zones(&d, s), [(0, 2), (2, 0)]);
        assert!(d.dimension_count(s).unwrap() >= 2);
        // Manual creation without a template is refused.
        let manual = m.create_drawing_input(Some(&design()), 1).unwrap();
        assert!(m.create_drawing(Some(&manual), &store(part())).is_err());
        let none = |_: &DataFile| -> Option<ModelRef> { None };
        assert!(m.create_drawing(Some(&input), &none).is_err());
    }

    #[test]
    fn configurations_resolve_exactly() {
        let body = || ModelBody::new("b", "c", crate::test_support::block(2.0, 2.0, 2.0));
        let model = StaticModel::new("P")
            .with_configuration("Small", vec![body()])
            .with_configuration("Large", vec![body()])
            .with_active_configuration("Large");
        let m: ModelRef = Arc::new(model);
        assert_eq!(
            resolve_configuration(&m, "").unwrap(),
            Some("Large".to_string())
        );
        assert_eq!(
            resolve_configuration(&m, "Small").unwrap(),
            Some("Small".to_string())
        );
        assert!(resolve_configuration(&m, "small").is_err());
        let plain: ModelRef = Arc::new(part());
        assert!(resolve_configuration(&plain, "Small").is_err());
        assert_eq!(resolve_configuration(&plain, "").unwrap(), None);
    }

    #[test]
    fn the_measurement_system_picks_the_kept_projections() {
        // A plate repeats itself on every pair: metric drawings keep the right and top views,
        // imperial drawings the left and bottom views.
        let d = create(part(), |_| {});
        assert_eq!(zones(&d, d.sheet_ids()[0]), [(0, 2), (2, 0)]);
        let d = create(part(), |i| i.set_units(0).unwrap());
        assert_eq!(zones(&d, d.sheet_ids()[0]), [(-2, 0), (0, -2)]);
        // A 10 x 6 x 2 block: front, right and top.
        let d = create(
            model_of("Block", vec![bx(0.0, 0.0, 0.0, 10.0, 6.0, 2.0)]),
            |_| {},
        );
        assert_eq!(zones(&d, d.sheet_ids()[0]), [(0, 2), (2, 0)]);
    }

    #[test]
    fn a_cube_keeps_its_front_alone() {
        let cube = || model_of("Cube", vec![bx(0.0, 0.0, 0.0, 4.0, 4.0, 4.0)]);
        for units in [0, 1] {
            let d = create(cube(), |i| i.set_units(units).unwrap());
            assert_eq!(d.view_count(d.sheet_ids()[0]).unwrap(), 1);
        }
        // With the isometric view on: the front and the isometric view.
        let d = create(cube(), |i| {
            i.automation_preferences()
                .component_preferences
                .sheet_view_preferences
                .is_isometric_view_added = true;
        });
        assert_eq!(d.view_count(d.sheet_ids()[0]).unwrap(), 2);
    }

    #[test]
    fn a_back_that_differs_from_the_front_stays() {
        // The back differs from the front by more than the threshold and the sides mirror
        // each other: front, right, back (projected from the right view, four widths right)
        // and top; the left view goes.
        let d = create(model_of("Ribs", two_faced()), |_| {});
        let s = d.sheet_ids()[0];
        assert_eq!(d.view_count(s).unwrap(), 4);
        assert_eq!(row_zones(&d, s), [2, 4]);
        let views = &d.sheet(s).unwrap().content.views;
        let base = root(&d, s);
        let (lo, hi) = base.extent_mm().unwrap();
        let w = hi.x - lo.x;
        let find = |k: f64| {
            views
                .iter()
                .find(|v| {
                    v.id() != base.id()
                        && (v.center_mm().x - (base.center_mm().x + k * w)).abs() < 1e-6
                })
                .unwrap()
        };
        assert_eq!(find(4.0).parent(), Some(find(2.0).id()));
    }

    #[test]
    fn an_asymmetric_part_keeps_every_view() {
        // Six different faces and the isometric view: seven views.
        let d = create(model_of("Odd", asymmetric()), |i| {
            i.automation_preferences()
                .component_preferences
                .sheet_view_preferences
                .is_isometric_view_added = true;
        });
        assert_eq!(d.view_count(d.sheet_ids()[0]).unwrap(), 7);
    }

    fn browser_model() -> StaticModel {
        // Root: SubA (with P1), SubB (with P1 again), then P2.
        StaticModel::new("Root")
            .with_body(ModelBody::new("p1", "P1", bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0)))
            .with_body(ModelBody::new("p2", "P2", bx(8.0, 0.0, 0.0, 3.0, 3.0, 3.0)))
            .with_component(comp("SubA", "SubA:1", 1))
            .with_component(comp("P1", "P1:1", 2))
            .with_component(comp("SubB", "SubB:1", 1))
            .with_component(comp("P1", "P1:2", 2))
            .with_component(comp("P2", "P2:1", 1))
    }

    #[test]
    fn sheets_follow_the_browser_order() {
        let d = create(browser_model(), |i| i.set_sheet_creation_type(1).unwrap());
        assert_eq!(
            names(&d),
            [
                "Root", "Root_2", "SubA", "SubA_2", "P1", "SubB", "SubB_2", "P2"
            ]
        );
        // Assembly sheets: isometric (one view, no automatic step, parts list on the main
        // assembly), then orthogonal (dimensioned).
        let iso = sheet_named(&d, "Root");
        assert_eq!(root(&d, iso).orientation, ViewOrientationTypes::IsoTopRight);
        assert_eq!(d.view_count(iso).unwrap(), 1);
        assert_eq!(d.dimension_count(iso).unwrap(), 0);
        assert_eq!(
            d.table_count(iso, crate::table::TableType::PartsList)
                .unwrap(),
            1
        );
        let ortho = sheet_named(&d, "Root_2");
        assert_eq!(root(&d, ortho).orientation, ViewOrientationTypes::Front);
        assert!(d.dimension_count(ortho).unwrap() > 0);
        assert_eq!(d.dimension_count(sheet_named(&d, "SubA")).unwrap(), 0);
        // A sub-assembly's views show it and its children; a part's sheet shows the part.
        assert_eq!(
            root(&d, sheet_named(&d, "SubA_2")).components.as_deref(),
            Some(&["SubA".to_string(), "P1".to_string()][..])
        );
        assert_eq!(
            root(&d, sheet_named(&d, "P2")).components.as_deref(),
            Some(&["P2".to_string()][..])
        );
        assert_eq!(
            d.view_model_type(root(&d, sheet_named(&d, "SubB")).id())
                .unwrap(),
            AutoDimensionModelType::SubAssembly
        );
        // First level only: P1 (second level) gets no sheet.
        let d = create(browser_model(), |_| {});
        assert_eq!(
            names(&d),
            ["Root", "Root_2", "SubA", "SubA_2", "SubB", "SubB_2", "P2"]
        );
        // The same with storyboards asked for: the design carries no animation, so no
        // instruction sheet is made and the call succeeds.
        let d = create(browser_model(), |i| {
            i.automation_preferences()
                .global_preferences
                .is_animation_sheet_generated = true;
        });
        assert_eq!(
            names(&d),
            ["Root", "Root_2", "SubA", "SubA_2", "SubB", "SubB_2", "P2"]
        );
    }

    #[test]
    fn assembly_orthogonal_sheets_hold_three_fixed_views() {
        let asm = || {
            StaticModel::new("Asm")
                .with_body(ModelBody::new("a", "A", bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0)))
                .with_body(ModelBody::new("b", "B", bx(7.0, 0.0, 0.0, 2.0, 2.0, 2.0)))
                .with_component(comp("A", "A:1", 1))
                .with_component(comp("B", "B:1", 1))
        };
        // Metric: top and right; inch: bottom and left.
        for (units, expected) in [(1, [(0, 2), (2, 0)]), (0, [(-2, 0), (0, -2)])] {
            let d = create(asm(), |i| i.set_units(units).unwrap());
            let s = sheet_named(&d, "Asm_2");
            assert_eq!(d.view_count(s).unwrap(), 3);
            assert_eq!(zones(&d, s), expected);
            assert_eq!(d.view_count(sheet_named(&d, "Asm")).unwrap(), 1);
        }
    }

    #[test]
    fn omitted_components_still_have_their_children_drawn() {
        let model = StaticModel::new("Root")
            .with_body(ModelBody::new("p", "Pin", bx(0.0, 0.0, 0.0, 1.0, 1.0, 4.0)))
            .with_body(ModelBody::new(
                "q",
                "Plate",
                bx(3.0, 0.0, 0.0, 6.0, 4.0, 1.0),
            ))
            .with_component(comp("Kit A", "Kit A:1", 1))
            .with_component(comp("Pin", "Pin:1", 2))
            .with_component(comp("Plate", "Plate:1", 1));
        let d = create(model, |i| {
            i.set_sheet_creation_type(1).unwrap();
            let g = &mut i.automation_preferences().global_preferences;
            g.set_omit_components_with_keywords("kit").unwrap();
            // Detecting fasteners by geometry finds nothing locally.
            g.is_detect_and_omit_fasteners = true;
        });
        assert_eq!(names(&d), ["Root", "Root_2", "Pin", "Plate"]);
    }

    #[test]
    fn linked_components_are_left_out_with_their_subtree() {
        let model = || {
            let linked = ModelComponent {
                external: true,
                ..comp("MotorKit", "MotorKit:1", 1)
            };
            StaticModel::new("Root")
                .with_body(ModelBody::new(
                    "a",
                    "Plate",
                    bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0),
                ))
                .with_body(ModelBody::new(
                    "b",
                    "Housing",
                    bx(7.0, 0.0, 0.0, 3.0, 3.0, 3.0),
                ))
                .with_body(ModelBody::new(
                    "c",
                    "Shaft",
                    bx(11.0, 0.0, 0.0, 1.0, 1.0, 5.0),
                ))
                .with_body(ModelBody::new(
                    "d",
                    "Spacer",
                    bx(13.0, 0.0, 0.0, 2.0, 2.0, 0.5),
                ))
                .with_component(comp("Plate", "Plate:1", 1))
                .with_component(linked)
                .with_component(comp("Housing", "Housing:1", 2))
                .with_component(comp("Shaft", "Shaft:1", 2))
                .with_component(comp("Bolt kit", "Bolt kit:1", 1))
                .with_component(comp("Spacer", "Spacer:1", 2))
        };
        let d = create(model(), |i| i.set_sheet_creation_type(1).unwrap());
        assert_eq!(names(&d), ["Root", "Root_2", "Plate", "Spacer"]);
        let d = create(model(), |i| {
            i.set_sheet_creation_type(1).unwrap();
            i.automation_preferences()
                .global_preferences
                .is_external_components_included = true;
        });
        assert_eq!(
            names(&d),
            [
                "Root",
                "Root_2",
                "Plate",
                "MotorKit",
                "MotorKit_2",
                "Housing",
                "Shaft",
                "Spacer"
            ]
        );
        // Mesh-only parts are left out unless asked for.
        let meshy = || {
            let mesh = ModelComponent {
                mesh_only: true,
                ..comp("Scan", "Scan:1", 1)
            };
            StaticModel::new("Root")
                .with_body(ModelBody::new(
                    "a",
                    "Plate",
                    bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0),
                ))
                .with_body(ModelBody::new(
                    "s",
                    "Scan",
                    bx(7.0, 0.0, 0.0, 2.0, 2.0, 2.0),
                ))
                .with_component(comp("Plate", "Plate:1", 1))
                .with_component(mesh)
        };
        assert_eq!(names(&create(meshy(), |_| {})), ["Root", "Root_2", "Plate"]);
        let d = create(meshy(), |i| {
            i.automation_preferences()
                .global_preferences
                .is_mesh_bodies_included = true;
        });
        assert_eq!(names(&d), ["Root", "Root_2", "Plate", "Scan"]);
    }

    #[test]
    fn sheet_names_are_cleaned_and_numbered() {
        let model = StaticModel::new("Root")
            .with_body(ModelBody::new("a", "A/B", bx(0.0, 0.0, 0.0, 2.0, 2.0, 2.0)))
            .with_body(ModelBody::new(
                "r",
                "Root",
                bx(4.0, 0.0, 0.0, 2.0, 2.0, 2.0),
            ))
            .with_component(comp("A/B", "A/B:1", 1))
            .with_component(comp("Root", "Root:1", 1));
        let d = create(model, |_| {});
        assert_eq!(names(&d), ["Root", "Root_2", "A_B", "Root_3"]);
    }

    #[test]
    fn long_views_are_broken_when_asked() {
        let bar = || model_of("Bar", vec![bx(0.0, 0.0, 0.0, 40.0, 4.0, 2.0)]);
        let d = create(bar(), |_| {});
        assert!(!root(&d, d.sheet_ids()[0]).breaks().is_empty());
        let d = create(bar(), |i| {
            i.automation_preferences()
                .global_preferences
                .is_auto_break_enabled = false;
        });
        assert!(root(&d, d.sheet_ids()[0]).breaks().is_empty());
        // The main assembly's isometric sheet runs no automatic step: never broken.
        let asm = StaticModel::new("Asm")
            .with_body(ModelBody::new(
                "b",
                "Bar",
                bx(0.0, 0.0, 0.0, 40.0, 4.0, 2.0),
            ))
            .with_component(comp("Bar", "Bar:1", 1));
        let d = create(asm, |_| {});
        assert!(root(&d, sheet_named(&d, "Asm")).breaks().is_empty());
        assert!(!root(&d, sheet_named(&d, "Bar")).breaks().is_empty());
    }

    #[test]
    fn sheet_metal_parts_get_folded_then_flat_sheets() {
        // A sheet-metal design: folded sheet then flat-pattern sheet, both named after it.
        let d = create(part().with_flat_pattern(flat(8.0, 1)), |_| {});
        assert_eq!(names(&d), ["Plate", "Plate_2"]);
        let fp = sheet_named(&d, "Plate_2");
        assert_eq!(root(&d, fp).view_type(), ViewTypes::FlatPattern);
        let plain_count = d.view_count(fp).unwrap();
        // A sheet-metal component in an assembly.
        let model = StaticModel::new("Root")
            .with_body(ModelBody::new(
                "b",
                "Bracket",
                bx(0.0, 0.0, 0.0, 6.0, 4.0, 0.2),
            ))
            .with_body(ModelBody::new(
                "c",
                "Cover",
                bx(8.0, 0.0, 0.0, 3.0, 3.0, 1.0),
            ))
            .with_component(comp("Bracket", "Bracket:1", 1))
            .with_component(comp("Cover", "Cover:1", 1))
            .with_component_flat_pattern("Bracket", flat(9.0, 2));
        let d = create(model, |_| {});
        assert_eq!(
            names(&d),
            ["Root", "Root_2", "Bracket", "Bracket_2", "Cover"]
        );
        let folded = root(&d, sheet_named(&d, "Bracket"));
        assert_eq!(
            d.view_model_type(folded.id()).unwrap(),
            AutoDimensionModelType::FoldedModel
        );
        let s = sheet_named(&d, "Bracket_2");
        let fv = root(&d, s);
        assert_eq!(fv.view_type(), ViewTypes::FlatPattern);
        assert_eq!(fv.components.as_deref(), Some(&["Bracket".to_string()][..]));
        // The flat pattern (9 x 4 cm) is drawn, with its orthogonal projections.
        let (lo, hi) = fv.extent_mm().unwrap();
        let k = 10.0 * fv.effective_scale();
        assert!(((hi.x - lo.x) - 9.0 * k).abs() < 1e-6);
        assert!(d.view_count(s).unwrap() > 1);
        assert!(
            d.sheet(s)
                .unwrap()
                .content
                .views
                .iter()
                .filter(|v| v.parent().is_some())
                .all(|v| v.parent() == Some(fv.id()))
        );
        // The bend table lists the component's bends, top-right on the sheet.
        let t = d
            .sheet(s)
            .unwrap()
            .content
            .tables
            .iter()
            .find(|t| t.table_type() == crate::table::TableType::Bend)
            .unwrap()
            .id();
        assert_eq!(d.bend_table_rows(t).unwrap().len(), 2);
        let (_, thi) = d.table_box_mm(t).unwrap().unwrap();
        assert!((thi.x - 410.0).abs() < 1e-9 && (thi.y - 287.0).abs() < 1e-9);
        // The folded model's isometric view on the flat-pattern sheet when asked: one more
        // view, at the automatic scale, toward the upper-right corner, with no dimensions.
        let d = create(part().with_flat_pattern(flat(8.0, 1)), |i| {
            i.automation_preferences()
                .flat_pattern_preferences
                .orthogonal_view_sheet_preferences
                .is_folded_model_isometric_view_added = true;
        });
        let fp = sheet_named(&d, "Plate_2");
        assert_eq!(d.view_count(fp).unwrap(), plain_count + 1);
        let sheet = d.sheet(fp).unwrap();
        let iso = sheet
            .content
            .views
            .iter()
            .find(|v| v.orientation == ViewOrientationTypes::IsoTopRight)
            .unwrap();
        assert!(iso.parent().is_none() && iso.breaks().is_empty());
        assert!(sheet.content.dimensions.iter().all(|x| x.view != iso.id()));
        assert!(
            sheet
                .content
                .dimensions
                .iter()
                .any(|x| x.view == root(&d, fp).id())
        );
        assert!(iso.center_mm().x > root(&d, fp).center_mm().x);
        assert!(iso.center_mm().y > root(&d, fp).center_mm().y);
    }

    #[test]
    fn the_isometric_view_goes_to_its_corner() {
        let iso_on = |i: &mut CreateDrawingInput| {
            i.automation_preferences()
                .component_preferences
                .sheet_view_preferences
                .is_isometric_view_added = true;
        };
        let iso_of = |d: &Drawing| {
            let s = d.sheet_ids()[0];
            let v = d
                .sheet(s)
                .unwrap()
                .content
                .views
                .iter()
                .find(|v| v.orientation == ViewOrientationTypes::Unknown)
                .unwrap()
                .center_mm();
            (v, root(d, s).center_mm(), d.sheet(s).unwrap().paper_mm)
        };
        // The top-right zone: nested on its own toward the upper-right corner.
        let d = create(part(), iso_on);
        assert_eq!(d.view_count(d.sheet_ids()[0]).unwrap(), 4);
        let (iso, base, (w, h)) = iso_of(&d);
        assert!(iso.x > base.x && iso.y > base.y);
        assert!(iso.x > w / 2.0 && iso.y > h / 2.0);
        // The top-left zone: toward the upper-left corner.
        let d = create(part(), |i| {
            iso_on(i);
            i.automation_preferences()
                .view_layout_preferences
                .metric_isometric_corner = IsometricCornerTypes::TopLeft;
        });
        let (iso, base, (w, h)) = iso_of(&d);
        assert!(iso.x < base.x && iso.x < w / 2.0 && iso.y > h / 2.0);
        // A forced corner wins over the zone.
        let d = create(part(), |i| {
            iso_on(i);
            i.automation_preferences()
                .view_layout_preferences
                .forced_isometric_corner = Some(crate::preferences::NestTargetTypes::LowerLeft);
        });
        let (iso, _, (w, h)) = iso_of(&d);
        assert!(iso.x < w / 2.0 && iso.y < h / 2.0);
    }

    #[test]
    fn a_small_part_is_drawn_at_the_largest_scale_that_fits() {
        let d = create(
            model_of("Pin", vec![bx(0.0, 0.0, 0.0, 2.0, 1.0, 1.0)]),
            |_| {},
        );
        let s = d.sheet_ids()[0];
        let v = root(&d, s);
        // The automatic scale of the part, then stepped up along the list.
        let (size, orientation, paper) = {
            let sh = d.sheet(s).unwrap();
            (sh.size, sh.orientation, sh.paper_mm)
        };
        let diag = Point3::ORIGIN.distance_to(Point3::new(2.0, 1.0, 1.0));
        let first = crate::view::auto_scale(
            diag,
            crate::view::auto_scale_reach(size, orientation, paper),
            false,
        );
        assert!(v.effective_scale() > first);
        assert!(crate::view::ISO_SCALES.contains(&v.effective_scale()));
        assert!(d.sheet_views_fit(s).unwrap());
        // With automatic scaling off the views keep the automatic scale.
        let d = create(
            model_of("Pin", vec![bx(0.0, 0.0, 0.0, 2.0, 1.0, 1.0)]),
            |i| {
                i.automation_preferences()
                    .component_preferences
                    .auto_dimension_preferences
                    .is_auto_scale_views_enabled = false;
            },
        );
        let s = d.sheet_ids()[0];
        assert!((root(&d, s).effective_scale() - first).abs() < 1e-12);
    }

    #[test]
    fn an_oversized_group_is_scaled_down_and_centred() {
        // On A4 a 10 x 6 x 2 block at the automatic scale (1:2; front, right view two widths
        // away, top view two heights away) has no place: the first nest leaves it, the scale
        // steps down and the final nest centres it. Breaks are off so the views keep their
        // size.
        let d = create(
            model_of("Block", vec![bx(0.0, 0.0, 0.0, 10.0, 6.0, 2.0)]),
            |i| {
                i.set_sheet_size(SheetSizes::A4Iso).unwrap();
                i.automation_preferences()
                    .global_preferences
                    .is_auto_break_enabled = false;
            },
        );
        let s = d.sheet_ids()[0];
        let sh = d.sheet(s).unwrap();
        let diag = Point3::ORIGIN.distance_to(Point3::new(10.0, 6.0, 2.0));
        let first = crate::view::auto_scale(
            diag,
            crate::view::auto_scale_reach(sh.size, sh.orientation, sh.paper_mm),
            false,
        );
        let base = root(&d, s);
        assert!(
            base.effective_scale() < first,
            "{} {first}",
            base.effective_scale()
        );
        assert!(d.sheet_views_fit(s).unwrap());
        let boxes: Vec<(Point2, Point2)> = sh
            .content
            .views
            .iter()
            .filter_map(crate::view::View::extent_mm)
            .collect();
        let lo = boxes.iter().fold(boxes[0].0, |a, b| {
            Point2::new(a.x.min(b.0.x), a.y.min(b.0.y))
        });
        let hi = boxes.iter().fold(boxes[0].1, |a, b| {
            Point2::new(a.x.max(b.1.x), a.y.max(b.1.y))
        });
        // The final nest found a place: the group is clear of the title block.
        let def = d.sheet_title_block(s).unwrap().unwrap();
        let o = d.title_block_origin(s, def).unwrap();
        let (tw, th) = def.size_mm();
        assert!(hi.x <= o.x || lo.x >= o.x + tw || hi.y <= o.y || lo.y >= o.y + th);
    }

    #[test]
    fn automatic_assembly_drawings() {
        let asm = StaticModel::new("Asm")
            .with_body(ModelBody::new(
                "a",
                "Base",
                crate::test_support::block(6.0, 4.0, 1.0),
            ))
            .with_body(ModelBody::new(
                "b",
                "Hex Bolt",
                crate::test_support::block(1.0, 1.0, 3.0),
            ))
            .with_component(comp("Base", "", 1))
            .with_component(comp("Hex Bolt", "", 1));
        let d = create(asm, |_| {});
        // Iso sheet, orthogonal sheet, and one part sheet (the bolt is omitted).
        assert_eq!(names(&d), ["Asm", "Asm_2", "Base"]);
        let first = d.sheet_ids()[0];
        assert_eq!(
            d.table_count(first, crate::table::TableType::PartsList)
                .unwrap(),
            1
        );
        let part_sheet = d.sheet_ids()[2];
        let v = d.sheet(part_sheet).unwrap().content.views()[0].id();
        assert_eq!(
            d.view(v).unwrap().components.as_deref(),
            Some(&["Base".to_string()][..])
        );
    }

    fn template_from(d: &mut Drawing, tag: &str) -> (std::path::PathBuf, DataFile) {
        let dir =
            std::env::temp_dir().join(format!("cw-drawing-create-{}-{tag}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("layout.f2t");
        d.save(&path).unwrap();
        (dir, DataFile::new(&path))
    }

    fn manual(template: &DataFile, model: StaticModel) -> DrawingCreation {
        manual_with(template, model, |_| {})
    }

    fn manual_with(
        template: &DataFile,
        model: StaticModel,
        set: impl FnOnce(&mut CreateDrawingInput),
    ) -> DrawingCreation {
        let m = DrawingManager::get();
        let mut input = m.create_drawing_input(Some(&design()), 1).unwrap();
        input.set_base_document_type(1).unwrap();
        input.set_template_file(Some(template)).unwrap();
        set(&mut input);
        m.create_drawing(Some(&input), &store(model)).unwrap()
    }

    #[test]
    fn manual_drawings_reuse_template_views() {
        let mut t = create(part(), |_| {});
        let (dir, file) = template_from(&mut t, "reuse");
        let bigger = StaticModel::new("Plate").with_body(ModelBody::new(
            "b",
            "Plate",
            crate::test_support::block(9.0, 4.0, 1.0),
        ));
        let out = manual(&file, bigger);
        assert!(!out.returns_file);
        let s = out.drawing.sheet_ids()[0];
        assert_eq!(names(&out.drawing), ["Plate"]);
        assert_eq!(out.drawing.view_count(s).unwrap(), 3);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn component_detail_template_sheets_repeat_per_plain_part() {
        // The template: one component-detail sheet and one sheet without views.
        let mut t = create(part(), |_| {});
        let detail = t.sheet_ids()[0];
        assert_eq!(
            t.template_sheet_type(detail).unwrap(),
            TemplateSheetType::ComponentDetail
        );
        let front_at = root(&t, detail).center_mm();
        let setting = t.view_scale(root(&t, detail).id()).unwrap();
        let notes = t
            .add_sheet(&SheetInput {
                name: "Notes".into(),
            })
            .unwrap();
        assert_eq!(
            t.template_sheet_type(notes).unwrap(),
            TemplateSheetType::Untyped
        );
        let (dir, file) = template_from(&mut t, "detail");
        // Two plain parts and a sheet-metal part: two detail sheets.
        let model = StaticModel::new("Asm")
            .with_body(ModelBody::new("p1", "P1", bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0)))
            .with_body(ModelBody::new("p2", "P2", bx(8.0, 0.0, 0.0, 3.0, 2.0, 1.0)))
            .with_body(ModelBody::new(
                "sm",
                "SM",
                bx(12.0, 0.0, 0.0, 4.0, 4.0, 0.2),
            ))
            .with_component(comp("P1", "P1:1", 1))
            .with_component(comp("P2", "P2:1", 1))
            .with_component(comp("SM", "SM:1", 1))
            .with_component_flat_pattern("SM", flat(5.0, 1));
        let d = manual(&file, model).drawing;
        assert_eq!(names(&d), ["P1", "P2", "Notes"]);
        for (name, width) in [("P1", 6.0), ("P2", 3.0)] {
            let s = sheet_named(&d, name);
            let v = root(&d, s);
            // The template's front view, in its place, recomputed for the part.
            assert!((v.center_mm() - front_at).length() < 1e-9);
            assert_eq!(v.components.as_deref(), Some(&[name.to_string()][..]));
            let (lo, hi) = v.extent_mm().unwrap();
            // The template view's scale setting carries over; an automatic one is worked
            // out again for the part.
            assert_eq!(d.view_scale(v.id()).unwrap(), setting);
            assert!(((hi.x - lo.x) - width * 10.0 * v.effective_scale()).abs() < 1e-6);
            assert_eq!(d.view_count(s).unwrap(), 3);
        }
        assert_eq!(d.view_count(sheet_named(&d, "Notes")).unwrap(), 0);
        std::fs::remove_dir_all(dir).unwrap();
        // A design with no part in reach (Root > SubA > PartX, first level only): the
        // detail sheet goes and one empty sheet in its format takes the default name.
        let mut t = create(part(), |_| {});
        let (dir, file) = template_from(&mut t, "no-parts");
        let nested = StaticModel::new("Root")
            .with_body(ModelBody::new(
                "x",
                "PartX",
                bx(0.0, 0.0, 0.0, 2.0, 2.0, 2.0),
            ))
            .with_component(comp("SubA", "SubA:1", 1))
            .with_component(comp("PartX", "PartX:1", 2));
        let template_sheet = t.sheet(t.sheet_ids()[0]).unwrap();
        let d = manual(&file, nested.clone()).drawing;
        assert_eq!(names(&d), ["Sheet1"]);
        let empty = d.sheet(d.sheet_ids()[0]).unwrap();
        assert_eq!(d.view_count(empty.id).unwrap(), 0);
        assert_eq!(empty.size, template_sheet.size);
        assert_eq!(empty.title_block_name(), template_sheet.title_block_name());
        assert_eq!(empty.is_bordered(), template_sheet.is_bordered());
        // Every level: PartX is in reach.
        let d = manual_with(&file, nested, |i| i.set_sheet_creation_type(1).unwrap()).drawing;
        assert_eq!(names(&d), ["PartX"]);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn assembly_and_sheet_metal_template_sheets() {
        let target = || {
            StaticModel::new("Machine")
                .with_body(ModelBody::new(
                    "b",
                    "Bracket",
                    bx(0.0, 0.0, 0.0, 6.0, 4.0, 0.2),
                ))
                .with_body(ModelBody::new(
                    "c",
                    "Cover",
                    bx(8.0, 0.0, 0.0, 3.0, 3.0, 1.0),
                ))
                .with_body(ModelBody::new(
                    "k",
                    "Knob",
                    bx(12.0, 0.0, 0.0, 1.0, 1.0, 1.0),
                ))
                .with_component(comp("Bracket", "Bracket:1", 1))
                .with_component(comp("Cover", "Cover:1", 1))
                .with_component(comp("Lid", "Lid:1", 1))
                .with_component(comp("Knob", "Knob:1", 2))
                .with_component_flat_pattern("Bracket", flat(9.0, 2))
        };
        // Assembly sheets repeat for the main assembly and each collected sub-assembly; the
        // component sheet repeats for the plain parts only. Items go in browser order, each
        // taking the template sheets first and copies added at the end after that.
        let asm = StaticModel::new("Asm")
            .with_body(ModelBody::new(
                "a",
                "Base",
                bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0),
            ))
            .with_component(comp("Base", "Base:1", 1));
        let mut t = create(asm, |_| {});
        assert_eq!(names(&t), ["Asm", "Asm_2", "Base"]);
        assert_eq!(
            t.template_sheet_type(t.sheet_ids()[1]).unwrap(),
            TemplateSheetType::Assembly
        );
        let (dir, file) = template_from(&mut t, "assembly");
        let d = manual(&file, target()).drawing;
        assert_eq!(names(&d), ["Machine", "Machine_2", "Cover", "Lid", "Lid_2"]);
        assert_eq!(root(&d, sheet_named(&d, "Machine_2")).components, None);
        assert_eq!(
            d.view_model_type(root(&d, sheet_named(&d, "Machine_2")).id())
                .unwrap(),
            AutoDimensionModelType::MainAssembly
        );
        assert_eq!(
            root(&d, sheet_named(&d, "Lid_2")).components.as_deref(),
            Some(&["Lid".to_string(), "Knob".to_string()][..])
        );
        std::fs::remove_dir_all(dir).unwrap();
        // Folded and flat-pattern sheets repeat once per sheet-metal part.
        let mut t = create(part().with_flat_pattern(flat(8.0, 1)), |_| {});
        for s in t.sheet_ids() {
            assert_eq!(
                t.template_sheet_type(s).unwrap(),
                TemplateSheetType::SheetMetalDetail
            );
        }
        let (dir, file) = template_from(&mut t, "sheet-metal");
        let d = manual(&file, target()).drawing;
        assert_eq!(names(&d), ["Bracket", "Bracket_2"]);
        let fv = root(&d, sheet_named(&d, "Bracket_2"));
        assert_eq!(fv.view_type(), ViewTypes::FlatPattern);
        let (lo, hi) = fv.extent_mm().unwrap();
        assert!(((hi.x - lo.x) - 9.0 * 10.0 * fv.effective_scale()).abs() < 1e-6);
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn mixed_template_sheets_are_removed() {
        // A sheet with an assembly view and a component view is mixed: not repeated, removed.
        let asm = StaticModel::new("Asm")
            .with_body(ModelBody::new(
                "a",
                "Base",
                bx(0.0, 0.0, 0.0, 6.0, 4.0, 1.0),
            ))
            .with_component(comp("Base", "Base:1", 1));
        let mut t = create(asm.clone(), |_| {});
        let ortho = t.sheet_ids()[1];
        let mut input = t.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(60.0, 60.0)));
        let extra = t.add_base_view(ortho, &input).unwrap();
        t.set_view_components(extra, Some(vec!["Base".into()]))
            .unwrap();
        assert_eq!(
            t.template_sheet_type(ortho).unwrap(),
            TemplateSheetType::Mixed
        );
        let (dir, file) = template_from(&mut t, "mixed");
        let d = manual(&file, asm).drawing;
        assert_eq!(names(&d), ["Asm", "Base"]);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
