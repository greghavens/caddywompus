//! Drawing creation from a design (drawing spec §5, §6).
//!
//! [`DrawingManager::create_drawing`] checks its input in the documented order, reads the
//! design through a [`DesignStore`] (the integration seam to the design layer: it turns a
//! design file into a [`ModelRef`]) and builds the drawing.
//!
//! Manual creation starts from a template whose sheets carry views: those views are the
//! placeholders, and they are recomputed for the new design. Automatic creation lays out
//! sheets from the automation preferences, in this order:
//!
//! 1. main assembly: an isometric sheet and an orthogonal sheet (front, top, right), each
//!    with its parts list when asked;
//! 2. one sheet per sub-assembly, laid out the same way with the sub-assembly preferences;
//! 3. one sheet per part (first-level parts, or every level), each unique part once, with
//!    front, top and right views and optionally an isometric view; a sheet-metal design
//!    uses the folded-model preferences for its part sheet;
//! 4. the flat pattern with its bend table.
//!
//! Components whose name matches an omission keyword (and, when asked, fasteners) get no
//! sheet and no parts-list row. Every sheet is auto-dimensioned when the preferences ask for
//! it and then tidied up. A design with no generated sheet keeps one empty sheet.
//!
//! The drawing is returned to the caller in both modes. Documents are local files, so no
//! file handle is made here; [`DrawingCreation::returns_file`] marks the automatic mode,
//! where the public API hands back the new document's file once the caller has saved it.

use cw_math::Point2;

use crate::auto_dimension::AutoDimensionModelType;
use crate::datafile::DataFile;
use crate::drawing::{CustomSheetSize, Drawing, SheetId, SheetInput, ViewId};
use crate::enums::{
    BaseDocumentTypes, DrawingContentTypes, DrawingCreationModes, DrawingStandardTypes,
    DrawingUnitTypes, ProjectionAngleTypes, SheetCreationTypes, SheetOrientationTypes, SheetSizes,
    TableLocationTypes, ViewOrientationTypes,
};
use crate::error::{DrawingError, DrawingResult};
use crate::model::{ModelComponent, ModelRef};
use crate::preferences::{
    AssemblyPreferences, AutoDimensionPreferences, AutomationPreferences, ComponentPreferences,
    DrawingViewPreferences,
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
                drawing.update_placeholders()?;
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

/// A group of design components that gets one sheet.
struct ComponentGroup {
    name: String,
    members: Vec<String>,
}

/// Sub-assemblies and parts of a pre-ordered component list: a component followed by a
/// deeper one is a sub-assembly owning the deeper run.
fn component_groups(comps: &[ModelComponent]) -> (Vec<ComponentGroup>, Vec<&ModelComponent>) {
    let mut subs = Vec::new();
    let mut parts = Vec::new();
    for (i, c) in comps.iter().enumerate() {
        let run: Vec<String> = comps[i + 1..]
            .iter()
            .take_while(|d| d.level > c.level)
            .map(|d| d.name.clone())
            .collect();
        if run.is_empty() {
            parts.push(c);
        } else {
            let mut members = vec![c.name.clone()];
            members.extend(run);
            subs.push(ComponentGroup {
                name: c.name.clone(),
                members,
            });
        }
    }
    (subs, parts)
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

    /// A sheet for the next layout: the kept first sheet when it is still empty, otherwise
    /// a new one after it.
    fn layout_sheet(&mut self, used: &mut bool) -> DrawingResult<SheetId> {
        if !*used {
            *used = true;
            return Ok(self.sheets[0].id);
        }
        let last = self
            .sheets
            .last()
            .map(|s| s.id)
            .ok_or_else(DrawingError::deleted)?;
        self.activate_sheet(last)?;
        self.add_sheet(&SheetInput::default())
    }

    /// Adds a base view at the sheet's drawing-area centre, limited to some components.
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

    /// Front, top and right views (top and right placed per the projection angle).
    fn layout_orthographic(
        &mut self,
        sheet: SheetId,
        prefs: &DrawingViewPreferences,
        components: Option<Vec<String>>,
        iso: bool,
    ) -> DrawingResult<ViewId> {
        let (w, h) = self.sheet(sheet)?.paper_mm;
        let front = self.layout_base(
            sheet,
            prefs,
            ViewOrientationTypes::Front,
            components,
            Point2::new(w * 0.35, h * 0.45),
        )?;
        let Some((lo, hi)) = self.view(front)?.extent_mm() else {
            return Ok(front);
        };
        let gap = 0.5 * (hi.x - lo.x).max(hi.y - lo.y).max(20.0);
        let third = self.settings.projection_angle() == ProjectionAngleTypes::ThirdAngle;
        let c = lo.midpoint(hi);
        let (top_at, right_at) = if third {
            (Point2::new(c.x, hi.y + gap), Point2::new(hi.x + gap, c.y))
        } else {
            (Point2::new(c.x, lo.y - gap), Point2::new(lo.x - gap, c.y))
        };
        for at in [top_at, right_at] {
            let mut p = self.create_projected_view_input(front)?;
            p.placement_point = Some(DrawingPoint::create(self.from_paper(at)));
            self.add_projected_view(sheet, &p)?;
        }
        if iso {
            let at = if third {
                Point2::new(hi.x + gap, hi.y + gap)
            } else {
                Point2::new(lo.x - gap, lo.y - gap)
            };
            let mut p = self.create_projected_view_input(front)?;
            p.placement_point = Some(DrawingPoint::create(self.from_paper(at)));
            self.add_projected_view(sheet, &p)?;
        }
        Ok(front)
    }

    /// Auto-dimensions a generated sheet's base view with the preferences of its design
    /// kind, then tidies the sheet up with that kind's tidy-up switches.
    fn finish_layout_sheet(
        &mut self,
        sheet: SheetId,
        base: Option<ViewId>,
        dims: &AutoDimensionPreferences,
        model_type: AutoDimensionModelType,
    ) -> DrawingResult<()> {
        if let Some(v) = base
            && self.automation.global_preferences.is_auto_dimension_enabled
            && dims.is_auto_dimension_enabled
        {
            let mut input = self.create_auto_dimension_input(sheet)?;
            input.set_view(Some(v))?;
            input.set_dimension_strategy(dims.dimension_strategy_type);
            input.set_model_type(Some(model_type));
            self.auto_dimension(sheet, Some(&input))?;
        }
        self.tidy_up_with(sheet, dims)
    }

    fn layout_assembly(
        &mut self,
        prefs: &AssemblyPreferences,
        components: Option<Vec<String>>,
        input: &CreateDrawingInput,
        used: &mut bool,
    ) -> DrawingResult<()> {
        let all_levels = input.sheet_creation == SheetCreationTypes::AllLevels;
        let visible_only = input.content == DrawingContentTypes::VisibleOnly;
        for (sheet_prefs, iso) in [
            (&prefs.iso_view_sheet_preferences, true),
            (&prefs.orthogonal_view_sheet_preferences, false),
        ] {
            if !sheet_prefs.is_sheet_created {
                continue;
            }
            let sheet = self.layout_sheet(used)?;
            let base = if iso {
                let (w, h) = self.sheet(sheet)?.paper_mm;
                self.layout_base(
                    sheet,
                    &prefs.drawing_view_preferences,
                    ViewOrientationTypes::IsoTopRight,
                    components.clone(),
                    Point2::new(w * 0.45, h * 0.5),
                )?
            } else {
                self.layout_orthographic(
                    sheet,
                    &prefs.drawing_view_preferences,
                    components.clone(),
                    false,
                )?
            };
            if sheet_prefs.is_parts_list_included {
                self.add_parts_list(
                    sheet,
                    sheet_prefs.parts_list_location_type,
                    all_levels,
                    visible_only,
                )?;
            }
            // Isometric sheets carry no dimensions.
            let dims = if iso {
                AutoDimensionPreferences {
                    is_auto_dimension_enabled: false,
                    ..prefs.auto_dimension_preferences
                }
            } else {
                prefs.auto_dimension_preferences
            };
            let kind = if components.is_none() {
                AutoDimensionModelType::MainAssembly
            } else {
                AutoDimensionModelType::SubAssembly
            };
            self.finish_layout_sheet(sheet, Some(base), &dims, kind)?;
        }
        Ok(())
    }

    fn layout_part(
        &mut self,
        prefs: &ComponentPreferences,
        kind: AutoDimensionModelType,
        components: Option<Vec<String>>,
        used: &mut bool,
    ) -> DrawingResult<()> {
        let sheet = self.layout_sheet(used)?;
        let base = if prefs.sheet_view_preferences.is_orthogonal_view_added {
            self.layout_orthographic(
                sheet,
                &prefs.drawing_view_preferences,
                components,
                prefs.sheet_view_preferences.is_isometric_view_added,
            )?
        } else {
            let (w, h) = self.sheet(sheet)?.paper_mm;
            self.layout_base(
                sheet,
                &prefs.drawing_view_preferences,
                ViewOrientationTypes::Front,
                components,
                Point2::new(w * 0.45, h * 0.5),
            )?
        };
        let dims = prefs.auto_dimension_preferences;
        self.finish_layout_sheet(sheet, Some(base), &dims, kind)
    }

    fn layout_flat_pattern(&mut self, used: &mut bool) -> DrawingResult<()> {
        let prefs = self.automation.flat_pattern_preferences.clone();
        let sheet = self.layout_sheet(used)?;
        let (w, h) = self.sheet(sheet)?.paper_mm;
        let vp = &prefs.drawing_view_preferences;
        let v = self.add_flat_pattern_view(
            sheet,
            Point2::new(w * 0.45, h * 0.5),
            0.0,
            vp.style(),
            vp.tangent_edges_type(),
        )?;
        let o = &prefs.orthogonal_view_sheet_preferences;
        if o.is_folded_model_isometric_view_added {
            let folded = self
                .automation
                .folded_model_preferences
                .drawing_view_preferences
                .clone();
            self.layout_base(
                sheet,
                &folded,
                ViewOrientationTypes::IsoTopRight,
                None,
                Point2::new(w * 0.8, h * 0.75),
            )?;
        }
        if o.is_bend_table_included {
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
            Some(v),
            &prefs.auto_dimension_preferences,
            AutoDimensionModelType::FlatPattern,
        )
    }

    /// Lays out the sheets of an automatic drawing.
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
        let flat = r.model.flat_pattern();
        let mut used = false;
        if comps.is_empty() {
            // A single part.
            let generated = if flat.is_some() {
                g.is_folded_model_sheet_generated
            } else {
                g.is_component_sheet_generated
            };
            if generated {
                let (prefs, kind) = if flat.is_some() {
                    (
                        self.automation.folded_model_preferences.clone(),
                        AutoDimensionModelType::FoldedModel,
                    )
                } else {
                    (
                        self.automation.component_preferences.clone(),
                        AutoDimensionModelType::Component,
                    )
                };
                self.layout_part(&prefs, kind, None, &mut used)?;
            }
        } else {
            if g.is_main_assembly_sheet_generated {
                let prefs = self.automation.main_assembly_preferences.clone();
                self.layout_assembly(&prefs, None, input, &mut used)?;
            }
            let all_levels = input.sheet_creation == SheetCreationTypes::AllLevels;
            let omitted = |c: &str| g.omits(c);
            let (subs, parts) = component_groups(&comps);
            if g.is_sub_assembly_sheet_generated {
                let prefs = self.automation.sub_assembly_preferences.clone();
                for s in subs.iter().filter(|s| !omitted(&s.name)).filter(|s| {
                    all_levels || comps.iter().any(|c| c.name == s.name && c.level <= 1)
                }) {
                    self.layout_assembly(&prefs, Some(s.members.clone()), input, &mut used)?;
                }
            }
            if g.is_component_sheet_generated {
                let prefs = self.automation.component_preferences.clone();
                let mut done: Vec<&str> = Vec::new();
                for p in parts {
                    if (!all_levels && p.level > 1)
                        || omitted(&p.name)
                        || done.contains(&p.name.as_str())
                    {
                        continue;
                    }
                    done.push(&p.name);
                    self.layout_part(
                        &prefs,
                        AutoDimensionModelType::Component,
                        Some(vec![p.name.clone()]),
                        &mut used,
                    )?;
                }
            }
        }
        if flat.is_some() && g.is_flat_pattern_sheet_generated {
            self.layout_flat_pattern(&mut used)?;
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
        assert_eq!(d.sheet_count(), 1);
        let s = d.sheet_ids()[0];
        // Front, top and right views, dimensioned.
        assert_eq!(d.view_count(s).unwrap(), 3);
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
    fn automatic_assembly_and_sheet_metal_drawings() {
        let comp = |name: &str, level: u32| ModelComponent {
            name: name.into(),
            quantity: 1,
            level,
            visible: true,
            ..ModelComponent::default()
        };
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
            .with_component(comp("Base", 1))
            .with_component(comp("Hex Bolt", 1));
        let m = DrawingManager::get();
        let input = m.create_drawing_input(Some(&design()), 0).unwrap();
        let d = m.create_drawing(Some(&input), &store(asm)).unwrap().drawing;
        // Iso sheet, orthogonal sheet, and one part sheet (the bolt is omitted).
        assert_eq!(d.sheet_count(), 3);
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
        // Sheet metal: folded part sheet and flat pattern sheet with a bend table.
        let flat = ModelFlatPattern {
            body: ModelBody::new("f", "c", crate::test_support::block(8.0, 4.0, 0.1)),
            bends: vec![ModelBend {
                id: "B1".into(),
                up: true,
                angle: 1.0,
                radius: 0.1,
            }],
        };
        let sm = part().with_flat_pattern(flat);
        let d = m.create_drawing(Some(&input), &store(sm)).unwrap().drawing;
        assert_eq!(d.sheet_count(), 2);
        let s = d.sheet_ids()[1];
        assert_eq!(
            d.view_type(d.sheet(s).unwrap().content.views()[0].id())
                .unwrap(),
            ViewTypes::FlatPattern
        );
        assert_eq!(d.table_count(s, crate::table::TableType::Bend).unwrap(), 1);
    }

    #[test]
    fn manual_drawings_reuse_template_views() {
        let dir = std::env::temp_dir().join(format!("cw-drawing-create-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let m = DrawingManager::get();
        let input = m.create_drawing_input(Some(&design()), 0).unwrap();
        let mut t = m
            .create_drawing(Some(&input), &store(part()))
            .unwrap()
            .drawing;
        let path = dir.join("layout.f2t");
        t.save(&path).unwrap();
        let mut manual = m.create_drawing_input(Some(&design()), 1).unwrap();
        manual.set_base_document_type(1).unwrap();
        manual
            .set_template_file(Some(&DataFile::new(&path)))
            .unwrap();
        let bigger = StaticModel::new("Plate").with_body(ModelBody::new(
            "b",
            "Plate",
            crate::test_support::block(9.0, 4.0, 1.0),
        ));
        let out = m.create_drawing(Some(&manual), &store(bigger)).unwrap();
        assert!(!out.returns_file);
        let s = out.drawing.sheet_ids()[0];
        assert_eq!(out.drawing.view_count(s).unwrap(), 3);
        std::fs::remove_dir_all(dir).unwrap();
    }
}
