//! The drawing document and its sheets (drawing spec §7, §10).
//!
//! A [`Drawing`] owns everything: settings, sheets with their content, title-block and
//! sketch-symbol definitions, and the reference to the design it documents. Objects are
//! addressed by typed ids; an id whose object is gone gives the deleted-object error
//! (code 4). Sheet-space values cross the API in the document dimension unit (§2.3) and are
//! kept internally in paper millimetres.

use cw_math::Point2;

use crate::enums::{
    CUSTOM_SHEET_LIMIT_MM, DrawingStandardTypes, DrawingUnitTypes, SheetOrientationTypes,
    SheetSizes,
};
use crate::error::{DrawingError, DrawingResult, rejected_index, rejected_value};
use crate::model::{ModelBody, ModelRef};
use crate::settings::DocumentSettings;
use crate::units::UnitContext;

macro_rules! id_type {
    ($(#[$m:meta])* $name:ident) => {
        $(#[$m])*
        #[derive(
            Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, serde::Serialize,
            serde::Deserialize,
        )]
        pub struct $name(pub u64);
    };
}

id_type!(
    /// A sheet.
    SheetId
);
id_type!(
    /// A drawing view.
    ViewId
);
id_type!(
    /// An annotation entity on a sheet (dimension, center mark, text, symbol, table, sketch,
    /// image, sketch-symbol instance).
    EntityId
);

/// A sheet of the drawing.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Sheet {
    pub(crate) id: SheetId,
    pub(crate) name: String,
    pub(crate) size: SheetSizes,
    pub(crate) orientation: SheetOrientationTypes,
    /// Paper width and height (mm).
    pub(crate) paper_mm: (f64, f64),
    pub(crate) zones: (i32, i32),
    pub(crate) title_block: String,
    /// Whether the sheet draws its border frame and zones. Only the bare layout that replaces
    /// a deleted last sheet has none.
    #[serde(default = "bordered_default")]
    pub(crate) bordered: bool,
    pub(crate) content: crate::content::SheetContent,
}

fn bordered_default() -> bool {
    true
}

impl Sheet {
    /// The id.
    #[must_use]
    pub fn id(&self) -> SheetId {
        self.id
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The paper size.
    #[must_use]
    pub fn sheet_size(&self) -> SheetSizes {
        self.size
    }

    /// The orientation (always landscape for a custom size).
    #[must_use]
    pub fn orientation(&self) -> SheetOrientationTypes {
        self.orientation
    }

    /// Paper width (mm).
    #[must_use]
    pub fn width_mm(&self) -> f64 {
        self.paper_mm.0
    }

    /// Paper height (mm).
    #[must_use]
    pub fn height_mm(&self) -> f64 {
        self.paper_mm.1
    }

    /// Horizontal and vertical border zone counts.
    #[must_use]
    pub fn zones(&self) -> (i32, i32) {
        self.zones
    }

    /// The name of the title block definition used by the sheet.
    #[must_use]
    pub fn title_block_name(&self) -> &str {
        &self.title_block
    }

    /// Whether the sheet draws a border frame.
    #[must_use]
    pub fn is_bordered(&self) -> bool {
        self.bordered
    }

    /// The sheet's annotations and views.
    #[must_use]
    pub fn content(&self) -> &crate::content::SheetContent {
        &self.content
    }
}

/// Paper width and height (mm) of a standard size in an orientation.
#[must_use]
pub fn standard_paper_mm(size: SheetSizes, orientation: SheetOrientationTypes) -> (f64, f64) {
    let (short, long) = size.dimensions_mm().unwrap_or((297.0, 420.0));
    match orientation {
        SheetOrientationTypes::Landscape => (long, short),
        SheetOrientationTypes::Portrait => (short, long),
    }
}

/// The border zone counts (horizontal, vertical) of a standard size in an orientation.
/// Custom sizes carry their own counts (2 x 2 here).
#[must_use]
pub fn standard_zones(size: SheetSizes, orientation: SheetOrientationTypes) -> (i32, i32) {
    let landscape = match size {
        SheetSizes::A4Iso | SheetSizes::AAsme | SheetSizes::BAsme | SheetSizes::Custom => (2, 2),
        SheetSizes::A3Iso => (8, 6),
        SheetSizes::A2Iso => (12, 8),
        SheetSizes::A1Iso => (16, 12),
        SheetSizes::A0Iso => (24, 16),
        SheetSizes::CAsme => (4, 4),
        SheetSizes::DAsme => (8, 4),
        SheetSizes::EAsme => (8, 8),
    };
    match orientation {
        SheetOrientationTypes::Landscape => landscape,
        SheetOrientationTypes::Portrait => (landscape.1, landscape.0),
    }
}

/// A value object holding a custom sheet size (§5.3). Width and height are in the unit of the
/// consumer (the document dimension unit on an open drawing).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CustomSheetSize {
    width: f64,
    height: f64,
    horizontal_zones: i32,
    vertical_zones: i32,
}

impl Default for CustomSheetSize {
    fn default() -> Self {
        Self {
            width: 420.0,
            height: 297.0,
            horizontal_zones: 2,
            vertical_zones: 2,
        }
    }
}

fn check_zones(value: i32, axis: &str) -> DrawingResult<()> {
    if value < 2 {
        return Err(DrawingError::bad_call(format!(
            "the {axis} zone count must be at least 2"
        )));
    }
    if value % 2 != 0 {
        return Err(DrawingError::bad_call(format!(
            "the {axis} zone count must be even"
        )));
    }
    if value > crate::enums::MAX_ZONES {
        return Err(DrawingError::bad_call(format!(
            "the {axis} zone count must not exceed 1000"
        )));
    }
    Ok(())
}

impl CustomSheetSize {
    /// Width.
    #[must_use]
    pub fn width(&self) -> f64 {
        self.width
    }

    /// Sets the width; zero, negative and NaN are rejected.
    pub fn set_width(&mut self, value: f64) -> DrawingResult<()> {
        if value.is_nan() || value <= 0.0 {
            return Err(DrawingError::bad_call(
                "the sheet width must be greater than zero",
            ));
        }
        self.width = value;
        Ok(())
    }

    /// Height.
    #[must_use]
    pub fn height(&self) -> f64 {
        self.height
    }

    /// Sets the height; zero, negative and NaN are rejected.
    pub fn set_height(&mut self, value: f64) -> DrawingResult<()> {
        if value.is_nan() || value <= 0.0 {
            return Err(DrawingError::bad_call(
                "the sheet height must be greater than zero",
            ));
        }
        self.height = value;
        Ok(())
    }

    /// Horizontal zone count.
    #[must_use]
    pub fn horizontal_zones(&self) -> i32 {
        self.horizontal_zones
    }

    /// Sets the horizontal zone count: at least 2, even, at most 1000 (checked in that
    /// order).
    pub fn set_horizontal_zones(&mut self, value: i32) -> DrawingResult<()> {
        check_zones(value, "horizontal")?;
        self.horizontal_zones = value;
        Ok(())
    }

    /// Vertical zone count.
    #[must_use]
    pub fn vertical_zones(&self) -> i32 {
        self.vertical_zones
    }

    /// Sets the vertical zone count (same checks as horizontal).
    pub fn set_vertical_zones(&mut self, value: i32) -> DrawingResult<()> {
        check_zones(value, "vertical")?;
        self.vertical_zones = value;
        Ok(())
    }

    /// A size with the given fields, bypassing the setters (sheet read-back, where zone counts
    /// may be 0).
    pub(crate) fn raw(width: f64, height: f64, zones: (i32, i32)) -> Self {
        Self {
            width,
            height,
            horizontal_zones: zones.0,
            vertical_zones: zones.1,
        }
    }
}

/// The input of [`Drawing::add_sheet`].
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct SheetInput {
    /// The new sheet's name; empty gives the default name.
    pub name: String,
}

/// Where a drawing's model geometry comes from.
#[derive(Clone, Debug)]
pub struct ModelReference {
    /// The design.
    pub model: ModelRef,
    /// The configuration in use (`None` for a design without configurations).
    pub configuration: Option<String>,
    /// The design revision the drawing content was last computed from.
    pub(crate) revision: u64,
}

impl ModelReference {
    /// The design revision the drawing content was last computed from.
    #[must_use]
    pub fn revision(&self) -> u64 {
        self.revision
    }
}

/// A host document identity and opaque location components. A design
/// copy keeps its creation ID, so the ID alone cannot distinguish files.
#[derive(Clone, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct ModelSourceKey {
    /// Persistent design ID, also available before the first save.
    pub creation_id: String,
    /// Fingerprint of the last confirmed absolute source path.
    pub design: Option<String>,
    /// Parent levels followed by opaque project-relative path components.
    pub relative: Option<(usize, Vec<String>)>,
    /// In-memory source components until the first drawing save supplies
    /// a base directory. Never write the absolute components to a file.
    #[serde(skip)]
    pub pending_location: Option<Vec<String>>,
}

/// A drawing document.
#[derive(Clone, Debug)]
pub struct Drawing {
    pub(crate) name: String,
    pub(crate) settings: DocumentSettings,
    pub(crate) sheets: Vec<Sheet>,
    pub(crate) active: SheetId,
    pub(crate) title_blocks: Vec<crate::title_block::TitleBlockDefinition>,
    pub(crate) reference: Option<ModelReference>,
    pub(crate) presentation: Vec<crate::model::PresentationPose>,
    pub(crate) export_restricted: bool,
    pub(crate) next_id: u64,
    /// Design name, configuration and revision recorded in an opened file.
    pub(crate) stored_model: Option<(String, Option<String>, u64)>,
    /// Persistent source key and display name, independent of the projected snapshot.
    pub(crate) model_link: Option<(ModelSourceKey, String)>,
    /// Sketch symbol definitions.
    pub(crate) sketch_symbols: Vec<crate::sketch::SketchSymbol>,
    /// Counter behind default sketch names; it only grows, so numbers are never reused.
    pub(crate) sketch_counter: u64,
    /// Author shown in the drawn-by field (the local user name at creation).
    pub(crate) author: String,
    /// Creation time, seconds since 1970 (UTC).
    pub(crate) created: Option<i64>,
    /// Time of the last save, seconds since 1970 (UTC).
    pub(crate) modified: Option<i64>,
    /// Preferences of automatic drawing creation and automatic dimensioning.
    pub(crate) automation: crate::preferences::AutomationPreferences,
    /// Named scales added to the drawing after its template's, in the order they were added:
    /// a name and its scale.
    pub(crate) added_scales: Vec<(String, f64)>,
}

/// The current time in seconds since 1970 (UTC), if the clock is readable.
pub(crate) fn now_seconds() -> Option<i64> {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()
        .and_then(|d| i64::try_from(d.as_secs()).ok())
}

impl Drawing {
    /// A new drawing with one sheet of the standard's default size.
    #[must_use]
    pub fn new(standard: DrawingStandardTypes, units: DrawingUnitTypes) -> Self {
        let size = SheetSizes::default_for(standard);
        Self::with_sheet(
            standard,
            units,
            size,
            SheetOrientationTypes::Landscape,
            None,
        )
    }

    /// A new drawing whose first sheet has the given size (`custom_mm` for a custom size:
    /// width, height and zones).
    #[must_use]
    pub fn with_sheet(
        standard: DrawingStandardTypes,
        units: DrawingUnitTypes,
        size: SheetSizes,
        orientation: SheetOrientationTypes,
        custom_mm: Option<(f64, f64, i32, i32)>,
    ) -> Self {
        let settings = DocumentSettings::new(standard, units);
        let title_blocks = crate::title_block::TitleBlockDefinition::defaults_for(standard);
        let mut d = Self {
            name: "Drawing".to_string(),
            settings,
            sheets: Vec::new(),
            active: SheetId(0),
            title_blocks,
            reference: None,
            presentation: Vec::new(),
            export_restricted: false,
            next_id: 1,
            stored_model: None,
            model_link: None,
            sketch_symbols: Vec::new(),
            sketch_counter: 0,
            added_scales: Vec::new(),
            automation: crate::preferences::AutomationPreferences::default(),
            author: std::env::var("USER").unwrap_or_default(),
            created: now_seconds(),
            modified: None,
        };
        let (paper, zones, size, orientation) = match custom_mm {
            Some((w, h, zh, zv)) if size == SheetSizes::Custom => (
                (w, h),
                (zh, zv),
                SheetSizes::Custom,
                SheetOrientationTypes::Landscape,
            ),
            _ => {
                let o = size.effective_orientation(orientation);
                let p = standard_paper_mm(size, o);
                (p, standard_zones(size, o), size, o)
            }
        };
        let id = SheetId(d.next());
        d.sheets.push(Sheet {
            id,
            name: "Sheet1".to_string(),
            size,
            orientation,
            paper_mm: paper,
            zones,
            title_block: crate::title_block::default_title_block_name(standard).to_string(),
            bordered: true,
            content: crate::content::SheetContent::default(),
        });
        d.active = id;
        d
    }

    pub(crate) fn next(&mut self) -> u64 {
        let id = self.next_id;
        self.next_id += 1;
        id
    }

    /// The document name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The author shown in the drawn-by field.
    #[must_use]
    pub fn author(&self) -> &str {
        &self.author
    }

    /// Sets the author shown in the drawn-by field.
    pub fn set_author(&mut self, author: &str) {
        self.author = author.to_string();
    }

    /// Renames the document.
    pub fn set_name(&mut self, name: impl Into<String>) {
        self.name = name.into();
    }

    /// The document settings.
    #[must_use]
    pub fn document_settings(&self) -> &DocumentSettings {
        &self.settings
    }

    /// The document settings for writing; every write applies to the whole document.
    pub fn document_settings_mut(&mut self) -> &mut DocumentSettings {
        &mut self.settings
    }

    /// The preferences used by automatic drawing creation and automatic dimensioning.
    #[must_use]
    pub fn automation_preferences(&self) -> &crate::preferences::AutomationPreferences {
        &self.automation
    }

    /// The automation preferences for writing.
    pub fn automation_preferences_mut(&mut self) -> &mut crate::preferences::AutomationPreferences {
        &mut self.automation
    }

    /// Conversion between paper millimetres and the document dimension unit.
    #[must_use]
    pub fn units(&self) -> UnitContext {
        self.settings.unit_context()
    }

    /// The drawing standard.
    #[must_use]
    pub fn standard(&self) -> DrawingStandardTypes {
        self.settings.standard()
    }

    /// Marks export as restricted by document permissions (exports then fail).
    pub fn set_export_restricted(&mut self, restricted: bool) {
        self.export_restricted = restricted;
    }

    // -----------------------------------------------------------------------------------
    // Model reference
    // -----------------------------------------------------------------------------------

    /// Binds the design this drawing documents.
    pub fn set_model_reference(&mut self, model: ModelRef, configuration: Option<String>) {
        self.model_link = None;
        self.stored_model = None;
        let revision = model.revision();
        self.reference = Some(ModelReference {
            model,
            configuration,
            revision,
        });
    }

    /// Presentation placements recorded for the associated assembly.
    #[must_use]
    pub fn presentation(&self) -> &[crate::model::PresentationPose] {
        &self.presentation
    }

    /// Record the occurrence offsets used to generate the drawing from animation.
    pub fn set_presentation(&mut self, frame: Vec<crate::model::PresentationPose>) {
        self.presentation = frame;
    }
    /// The active model reference.
    #[must_use]
    pub fn model_reference(&self) -> Option<&ModelReference> {
        self.reference.as_ref()
    }

    /// The visible bodies of the referenced design.
    pub(crate) fn model_bodies(&self) -> Vec<ModelBody> {
        match &self.reference {
            Some(r) => r
                .model
                .bodies(r.configuration.as_deref())
                .into_iter()
                .filter(|b| b.visible)
                .collect(),
            None => Vec::new(),
        }
    }

    /// Re-reads the referenced design and regenerates every view (and what depends on view
    /// geometry). Fails when there is no design or it has not changed since the last update.
    pub fn update_all_references(&mut self) -> DrawingResult<()> {
        let Some(reference) = &self.reference else {
            return Err(DrawingError::bad_call("the drawing is not ready"));
        };
        let revision = reference.model.revision();
        if revision == reference.revision {
            return Err(DrawingError::bad_call(
                "the drawing already shows the current design",
            ));
        }
        if !reference.model.is_available() {
            return Err(DrawingError::bad_call(
                "the referenced design could not be read",
            ));
        }
        if let Some(r) = &mut self.reference {
            r.revision = revision;
        }
        let ids: Vec<ViewId> = self
            .sheets
            .iter()
            .flat_map(|s| s.content.views.iter().map(|v| v.id))
            .collect();
        for id in ids {
            self.regenerate_view(id)?;
        }
        self.refresh_dimension_values();
        Ok(())
    }

    // -----------------------------------------------------------------------------------
    // Sheets
    // -----------------------------------------------------------------------------------

    /// Number of sheets.
    #[must_use]
    pub fn sheet_count(&self) -> usize {
        self.sheets.len()
    }

    /// The sheet at a zero-based position.
    pub fn sheet_item(&self, index: usize) -> DrawingResult<SheetId> {
        self.sheets
            .get(index)
            .map(|s| s.id)
            .ok_or_else(rejected_index)
    }

    /// The first sheet whose name matches without regard to letter case.
    pub fn sheet_by_name(&self, name: &str) -> DrawingResult<Option<SheetId>> {
        if name.is_empty() {
            return Err(DrawingError::bad_call("the sheet name must not be empty"));
        }
        Ok(self.find_sheet_by_name(name))
    }

    fn find_sheet_by_name(&self, name: &str) -> Option<SheetId> {
        self.sheets
            .iter()
            .find(|s| names_equal_ignoring_case(&s.name, name))
            .map(|s| s.id)
    }

    /// All sheet ids in order.
    #[must_use]
    pub fn sheet_ids(&self) -> Vec<SheetId> {
        self.sheets.iter().map(|s| s.id).collect()
    }

    /// The active sheet.
    #[must_use]
    pub fn active_sheet(&self) -> SheetId {
        self.active
    }

    /// Makes a sheet active.
    pub fn activate_sheet(&mut self, id: SheetId) -> DrawingResult<()> {
        self.sheet(id)?;
        self.active = id;
        Ok(())
    }

    /// A sheet.
    pub fn sheet(&self, id: SheetId) -> DrawingResult<&Sheet> {
        self.sheets
            .iter()
            .find(|s| s.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    pub(crate) fn sheet_mut(&mut self, id: SheetId) -> DrawingResult<&mut Sheet> {
        self.sheets
            .iter_mut()
            .find(|s| s.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    /// The zero-based position of a sheet.
    pub fn sheet_index(&self, id: SheetId) -> DrawingResult<usize> {
        self.sheets
            .iter()
            .position(|s| s.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    /// `Sheet<n>` with the smallest unused `n >= 1`.
    /// `Sheet<N>` with the smallest positive N no sheet takes. A name takes N when it starts
    /// with `Sheet` in any letter case and the rest reads as the integer N (so `sheet02`
    /// takes 2).
    fn default_sheet_name(&self) -> String {
        let taken: std::collections::BTreeSet<u64> = self
            .sheets
            .iter()
            .filter_map(|s| sheet_number(&s.name))
            .collect();
        let n = (1..).find(|n| !taken.contains(n)).unwrap_or(1);
        format!("Sheet{n}")
    }

    /// Adds a sheet right after the active sheet, with the active sheet's size, orientation
    /// and title block. The new sheet becomes active.
    pub fn add_sheet(&mut self, input: &SheetInput) -> DrawingResult<SheetId> {
        self.check_sheet_room()?;
        if !input.name.is_empty() && self.find_sheet_by_name(&input.name).is_some() {
            return Err(DrawingError::bad_call(
                "a sheet with this name already exists",
            ));
        }
        let active_index = self
            .sheet_index(self.active)
            .unwrap_or(self.sheets.len() - 1);
        let template = &self.sheets[active_index];
        let name = if input.name.is_empty() {
            self.default_sheet_name()
        } else {
            input.name.clone()
        };
        let sheet = Sheet {
            id: SheetId(0),
            name,
            size: template.size,
            orientation: template.orientation,
            paper_mm: template.paper_mm,
            zones: template.zones,
            title_block: template.title_block.clone(),
            bordered: template.bordered,
            content: crate::content::SheetContent::default(),
        };
        let id = SheetId(self.next());
        self.sheets.insert(active_index + 1, Sheet { id, ..sheet });
        self.active = id;
        Ok(id)
    }

    /// Renames a sheet. A name used by another sheet (compared without letter case) is
    /// refused without error (`Ok(false)`); a pure change of letter case always proceeds.
    pub fn set_sheet_name(&mut self, id: SheetId, name: &str) -> DrawingResult<bool> {
        if name.is_empty() {
            return Err(DrawingError::bad_call(
                "the argument value must not be empty",
            ));
        }
        let current = self.sheet(id)?.name.clone();
        if current == name {
            return Ok(true);
        }
        if !names_equal_ignoring_case(&current, name) && self.find_sheet_by_name(name).is_some() {
            return Ok(false);
        }
        self.sheet_mut(id)?.name = name.to_string();
        Ok(true)
    }

    /// Fails when the drawing already holds [`MAX_SHEETS`] sheets.
    fn check_sheet_room(&self) -> DrawingResult<()> {
        if self.sheets.len() >= MAX_SHEETS {
            return Err(DrawingError::bad_call(
                "the drawing cannot hold more sheets",
            ));
        }
        Ok(())
    }

    /// Duplicates a sheet with its content. The copy is always made under the name
    /// [`COPY_SHEET_NAME`] right after the source, so a copy is refused while a sheet of that
    /// name (in any letter case) exists. A non-empty `name` other than the copy's own renames
    /// the copy; when that name is taken (in any letter case) the call fails and the copy
    /// stays under its first name, right after the source. Otherwise `before` moves the copy
    /// before the source, whether or not it was renamed. Copying never changes the active
    /// sheet.
    pub fn copy_sheet(&mut self, id: SheetId, name: &str, before: bool) -> DrawingResult<SheetId> {
        let index = self.sheet_index(id)?;
        self.check_sheet_room()?;
        if name.encode_utf16().count() >= MAX_SHEET_NAME_UNITS {
            return Err(DrawingError::bad_call("the sheet name is too long"));
        }
        if self.find_sheet_by_name(COPY_SHEET_NAME).is_some() {
            return Err(DrawingError::bad_call(
                "a sheet with the name a copy is made under already exists",
            ));
        }
        let source = self.sheets[index].clone();
        let new_id = SheetId(self.next());
        let mut copy = Sheet {
            id: new_id,
            name: COPY_SHEET_NAME.to_string(),
            ..source
        };
        self.renumber_content(&mut copy);
        self.sheets.insert(index + 1, copy);
        // The rename is skipped when the name is exactly the one the copy already has.
        if !name.is_empty() && name != COPY_SHEET_NAME {
            if self.find_sheet_by_name(name).is_some() {
                return Err(DrawingError::bad_call(
                    "a sheet with this name already exists",
                ));
            }
            self.sheets[index + 1].name = name.to_string();
        }
        if before {
            let copy = self.sheets.remove(index + 1);
            self.sheets.insert(index, copy);
        }
        Ok(new_id)
    }

    /// Removes a sheet (not undoable) and returns true. When the active sheet is removed the
    /// next sheet in order becomes active, or the previous one when it was the last.
    /// Removing the only sheet leaves one bare, empty sheet named [`BARE_SHEET_NAME`] with no
    /// border and no title block, which becomes active.
    pub fn delete_sheet(&mut self, id: SheetId) -> DrawingResult<bool> {
        let index = self.sheet_index(id)?;
        self.sheets.remove(index);
        if self.sheets.is_empty() {
            let standard = self.standard();
            let size = SheetSizes::default_for(standard);
            let orientation = SheetOrientationTypes::Landscape;
            let fresh = SheetId(self.next());
            self.sheets.push(Sheet {
                id: fresh,
                name: BARE_SHEET_NAME.to_string(),
                size,
                orientation,
                paper_mm: standard_paper_mm(size, orientation),
                zones: standard_zones(size, orientation),
                title_block: String::new(),
                bordered: false,
                content: crate::content::SheetContent::default(),
            });
            self.active = fresh;
        } else if self.active == id {
            self.active = self.sheets[index.min(self.sheets.len() - 1)].id;
        }
        Ok(true)
    }

    /// Sheet width in the document dimension unit.
    pub fn sheet_width(&self, id: SheetId) -> DrawingResult<f64> {
        Ok(self.units().paper_to_document(self.sheet(id)?.paper_mm.0))
    }

    /// Sheet height in the document dimension unit.
    pub fn sheet_height(&self, id: SheetId) -> DrawingResult<f64> {
        Ok(self.units().paper_to_document(self.sheet(id)?.paper_mm.1))
    }

    /// Changes a sheet's standard size, keeping its orientation where the size allows it.
    /// The sheet becomes active.
    pub fn set_sheet_size(&mut self, id: SheetId, size: SheetSizes) -> DrawingResult<()> {
        self.sheet(id)?;
        if size == SheetSizes::Custom {
            return Err(DrawingError::bad_call(
                "a custom sheet size is applied through the custom size",
            ));
        }
        if !size.valid_for_standard(self.standard()) {
            return Err(DrawingError::bad_call(
                "the sheet size does not belong to the drawing standard",
            ));
        }
        let current = self.sheet(id)?.orientation;
        let orientation = size.effective_orientation(current);
        self.apply_standard_size(id, size, orientation)
    }

    fn apply_standard_size(
        &mut self,
        id: SheetId,
        size: SheetSizes,
        orientation: SheetOrientationTypes,
    ) -> DrawingResult<()> {
        let paper = standard_paper_mm(size, orientation);
        let s = self.sheet_mut(id)?;
        s.size = size;
        s.orientation = orientation;
        s.paper_mm = paper;
        s.zones = standard_zones(size, orientation);
        self.active = id;
        Ok(())
    }

    /// Changes a sheet's orientation. Custom sheets cannot change orientation; A0 and E
    /// sheets cannot be portrait. The sheet becomes active.
    pub fn set_sheet_orientation(
        &mut self,
        id: SheetId,
        orientation: SheetOrientationTypes,
    ) -> DrawingResult<()> {
        let size = self.sheet(id)?.size;
        if size == SheetSizes::Custom {
            return Err(DrawingError::bad_call(
                "the orientation of a custom size sheet cannot be changed",
            ));
        }
        if orientation == SheetOrientationTypes::Portrait && !size.portrait_allowed() {
            return Err(portrait_error(size));
        }
        self.apply_standard_size(id, size, orientation)
    }

    /// A sheet's size as a custom-size value (document unit).
    pub fn sheet_custom_size(&self, id: SheetId) -> DrawingResult<CustomSheetSize> {
        let s = self.sheet(id)?;
        let u = self.units();
        Ok(CustomSheetSize::raw(
            u.paper_to_document(s.paper_mm.0),
            u.paper_to_document(s.paper_mm.1),
            s.zones,
        ))
    }

    /// Applies a custom size (document unit). Both zone counts 0 keep the sheet's zones;
    /// zone counts are otherwise not range-checked here. The sheet becomes active.
    pub fn set_sheet_custom_size(
        &mut self,
        id: SheetId,
        size: &CustomSheetSize,
    ) -> DrawingResult<()> {
        let current_zones = self.sheet(id)?.zones;
        let u = self.units();
        let w = u.document_to_paper(size.width);
        let h = u.document_to_paper(size.height);
        let ok = size.width > 0.0
            && size.height > 0.0
            && w <= CUSTOM_SHEET_LIMIT_MM
            && h <= CUSTOM_SHEET_LIMIT_MM;
        if !ok {
            return Err(DrawingError::bad_call(
                "the sheet width and height must be greater than 0 and at most 5000 mm",
            ));
        }
        let zones = if size.horizontal_zones == 0 && size.vertical_zones == 0 {
            current_zones
        } else {
            (size.horizontal_zones, size.vertical_zones)
        };
        let s = self.sheet_mut(id)?;
        s.size = SheetSizes::Custom;
        s.orientation = SheetOrientationTypes::Landscape;
        s.paper_mm = (w, h);
        s.zones = zones;
        self.active = id;
        Ok(())
    }

    /// Converts a sheet-space point in the document unit to paper millimetres.
    #[must_use]
    pub fn to_paper(&self, p: Point2) -> Point2 {
        let u = self.units();
        Point2::new(u.document_to_paper(p.x), u.document_to_paper(p.y))
    }

    /// Converts a paper point (mm) to the document unit.
    #[must_use]
    pub fn from_paper(&self, p: Point2) -> Point2 {
        let u = self.units();
        Point2::new(u.paper_to_document(p.x), u.paper_to_document(p.y))
    }
}

/// The error for a portrait request on a size that only allows landscape.
pub(crate) fn portrait_error(size: SheetSizes) -> DrawingError {
    if size == SheetSizes::A0Iso {
        DrawingError::bad_call("an A0 sheet cannot be portrait")
    } else {
        DrawingError::bad_call("an E sheet cannot be portrait")
    }
}

/// Case-insensitive name comparison: same length in UTF-16 units and equal after upper-casing
/// each unit.
#[must_use]
pub fn names_equal_ignoring_case(a: &str, b: &str) -> bool {
    let up = |s: &str| -> Vec<u16> {
        s.encode_utf16()
            .map(|u| {
                char::from_u32(u32::from(u))
                    .map(|c| {
                        let mut it = c.to_uppercase();
                        match (it.next(), it.next()) {
                            (Some(x), None) if (x as u32) <= 0xFFFF => x as u32 as u16,
                            _ => u,
                        }
                    })
                    .unwrap_or(u)
            })
            .collect()
    };
    let (x, y) = (up(a), up(b));
    x.len() == y.len() && x == y
}

/// Converts a raw enum value or gives the rejected-value error.
pub fn require_enum<T>(value: Option<T>) -> DrawingResult<T> {
    value.ok_or_else(rejected_value)
}

/// Characters automatic sheet names replace with `_`.
pub const SHEET_NAME_REPLACED: &[char] = &[
    '<', '>', '/', '\\', '"', ':', ';', '?', '*', '|', ',', '=', '\'',
];

/// The name a generated sheet starts from, made of a design or occurrence name: everything
/// before the first colon, each of [`SHEET_NAME_REPLACED`] turned into `_`, surrounding
/// whitespace trimmed; nothing left gives `____`.
#[must_use]
pub fn automatic_sheet_name(raw: &str) -> String {
    let head = raw.split(':').next().unwrap_or_default();
    let replaced: String = head
        .chars()
        .map(|c| {
            if SHEET_NAME_REPLACED.contains(&c) {
                '_'
            } else {
                c
            }
        })
        .collect();
    let trimmed = replaced.trim();
    if trimmed.is_empty() {
        "____".to_string()
    } else {
        trimmed.to_string()
    }
}

impl Drawing {
    /// [`automatic_sheet_name`] made unique among the other sheets (`except` is the sheet
    /// being named): a taken name (any letter case) gets `_2`, `_3`, ... appended.
    #[must_use]
    pub fn unique_automatic_sheet_name(&self, raw: &str, except: Option<SheetId>) -> String {
        let base = automatic_sheet_name(raw);
        let taken = |n: &str| {
            self.sheets
                .iter()
                .any(|s| Some(s.id) != except && names_equal_ignoring_case(&s.name, n))
        };
        if !taken(&base) {
            return base;
        }
        (2u64..)
            .map(|k| format!("{base}_{k}"))
            .find(|n| !taken(n))
            .unwrap_or(base)
    }
}

/// The number a sheet name takes among default names: `Sheet` (any letter case) followed by
/// an integer.
fn sheet_number(name: &str) -> Option<u64> {
    let head = name.get(..5)?;
    if !head.eq_ignore_ascii_case("sheet") {
        return None;
    }
    let rest = &name[5..];
    if rest.is_empty() || !rest.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    rest.parse().ok()
}

/// The most sheets a drawing holds.
pub const MAX_SHEETS: usize = 255;

/// Sheet names must be shorter than this many UTF-16 units.
pub const MAX_SHEET_NAME_UNITS: usize = 256;

/// The name every sheet copy is first made under.
pub const COPY_SHEET_NAME: &str = "Duplicated_Sheet";

/// The name of the bare sheet left when the only sheet is deleted.
pub const BARE_SHEET_NAME: &str = "Layout1";

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn automatic_sheet_names_are_cleaned_and_made_unique() {
        assert_eq!(automatic_sheet_name("A/B:1"), "A_B");
        assert_eq!(automatic_sheet_name("Bracket:12"), "Bracket");
        assert_eq!(
            automatic_sheet_name("a<b>c\\d\"e;f?g*h|i,j=k'l"),
            "a_b_c_d_e_f_g_h_i_j_k_l"
        );
        assert_eq!(automatic_sheet_name("  Plate  "), "Plate");
        assert_eq!(automatic_sheet_name(":1"), "____");
        assert_eq!(automatic_sheet_name("   "), "____");
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let first = d.active_sheet();
        // The sheet being named does not count as taken.
        assert_eq!(
            d.unique_automatic_sheet_name("Sheet1", Some(first)),
            "Sheet1"
        );
        d.set_sheet_name(first, "Root").unwrap();
        assert_eq!(d.unique_automatic_sheet_name("Root", None), "Root_2");
        assert_eq!(d.unique_automatic_sheet_name("ROOT:2", None), "ROOT_2");
        let second = d
            .add_sheet(&SheetInput {
                name: "root_2".into(),
            })
            .unwrap();
        assert_eq!(d.unique_automatic_sheet_name("Root", None), "Root_3");
        assert_eq!(
            d.unique_automatic_sheet_name("Root", Some(second)),
            "Root_2"
        );
    }

    #[test]
    fn new_drawings_follow_the_standard() {
        let iso = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = iso.sheet(iso.active_sheet()).unwrap();
        assert_eq!(s.sheet_size(), SheetSizes::A3Iso);
        assert_eq!((s.width_mm(), s.height_mm()), (420.0, 297.0));
        assert_eq!(s.zones(), (8, 6));
        assert_eq!(s.title_block_name(), "ISO_TITLEBLOCK");
        for (size, o, zones) in [
            (SheetSizes::A4Iso, SheetOrientationTypes::Portrait, (2, 2)),
            (SheetSizes::A3Iso, SheetOrientationTypes::Portrait, (6, 8)),
            (SheetSizes::A2Iso, SheetOrientationTypes::Landscape, (12, 8)),
            (SheetSizes::A1Iso, SheetOrientationTypes::Portrait, (12, 16)),
            (
                SheetSizes::A0Iso,
                SheetOrientationTypes::Landscape,
                (24, 16),
            ),
            (SheetSizes::BAsme, SheetOrientationTypes::Landscape, (2, 2)),
            (SheetSizes::CAsme, SheetOrientationTypes::Portrait, (4, 4)),
            (SheetSizes::DAsme, SheetOrientationTypes::Portrait, (4, 8)),
            (SheetSizes::EAsme, SheetOrientationTypes::Landscape, (8, 8)),
        ] {
            assert_eq!(standard_zones(size, o), zones, "{size:?}");
        }
        let asme = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let s = asme.sheet(asme.active_sheet()).unwrap();
        assert_eq!(s.sheet_size(), SheetSizes::BAsme);
        assert!((asme.sheet_width(s.id()).unwrap() - 17.0).abs() < 1e-9);
        assert!((asme.sheet_height(s.id()).unwrap() - 11.0).abs() < 1e-9);
    }

    #[test]
    fn sheets_insert_after_the_active_sheet() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let first = d.active_sheet();
        let second = d.add_sheet(&SheetInput::default()).unwrap();
        assert_eq!(d.sheet(second).unwrap().name(), "Sheet2");
        // Default names take the first free number.
        d.set_sheet_name(first, "Front").unwrap();
        let third = d.add_sheet(&SheetInput::default()).unwrap();
        assert_eq!(d.sheet(third).unwrap().name(), "Sheet1");
        assert!(d.delete_sheet(third).unwrap());
        d.set_sheet_name(first, "Sheet1").unwrap();
        d.activate_sheet(second).unwrap();
        assert_eq!(d.active_sheet(), second);
        d.activate_sheet(first).unwrap();
        let named = d
            .add_sheet(&SheetInput {
                name: "Details".into(),
            })
            .unwrap();
        assert_eq!(d.sheet_ids(), vec![first, named, second]);
        assert!(
            d.add_sheet(&SheetInput {
                name: "details".into()
            })
            .is_err()
        );
        assert_eq!(d.sheet_by_name("DETAILS").unwrap(), Some(named));
        assert!(d.sheet_by_name("").is_err());
        assert!(d.sheet_item(3).is_err());
    }

    #[test]
    fn rename_rules() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let a = d.active_sheet();
        let b = d.add_sheet(&SheetInput::default()).unwrap();
        assert!(d.set_sheet_name(a, "").is_err());
        assert!(!d.set_sheet_name(a, "SHEET2").unwrap());
        assert!(d.set_sheet_name(b, "SHEET2").unwrap());
        assert_eq!(d.sheet(b).unwrap().name(), "SHEET2");
    }

    #[test]
    fn copy_and_delete() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let a = d.active_sheet();
        let c = d.copy_sheet(a, "", true).unwrap();
        // An unnamed copy keeps its first name and still moves before the source when asked.
        assert_eq!(d.sheet(c).unwrap().name(), COPY_SHEET_NAME);
        assert_eq!(d.sheet_ids(), vec![c, a]);
        // Copying does not change the active sheet.
        assert_eq!(d.active_sheet(), a);
        // A second unnamed copy is refused while the first keeps its name.
        let e = d.copy_sheet(a, "", false).unwrap_err();
        assert_eq!(e.code(), cw_geom::ErrorCode::BadApiCallError);
        assert_eq!(d.sheet_count(), 2);
        d.set_sheet_name(c, "X").unwrap();
        // A named copy moves before the source when asked.
        let n = d.copy_sheet(a, "Front", true).unwrap();
        assert_eq!(d.sheet_ids(), vec![c, n, a]);
        assert_eq!(d.sheet(n).unwrap().name(), "Front");
        // Asking for the copy's own name exactly skips the rename but still reorders.
        let same = d.copy_sheet(n, COPY_SHEET_NAME, true).unwrap();
        assert_eq!(d.sheet_ids(), vec![c, same, n, a]);
        assert_eq!(d.sheet(same).unwrap().name(), COPY_SHEET_NAME);
        d.delete_sheet(same).unwrap();
        // A taken name fails, and the stray copy stays after the source.
        assert!(d.copy_sheet(a, "x", false).is_err());
        assert_eq!(d.sheet_count(), 4);
        let stray = d.sheet_ids()[3];
        assert_eq!(d.sheet(stray).unwrap().name(), COPY_SHEET_NAME);
        assert_eq!(d.sheet_ids(), vec![c, n, a, stray]);
        assert_eq!(d.active_sheet(), a);
        // Deleting the active sheet activates the next one, or the previous at the end.
        assert!(d.delete_sheet(a).unwrap());
        assert_eq!(d.active_sheet(), stray);
        d.activate_sheet(c).unwrap();
        assert!(d.delete_sheet(c).unwrap());
        assert_eq!(d.active_sheet(), n);
        // Deleting an inactive sheet keeps the active one.
        assert!(d.delete_sheet(stray).unwrap());
        assert_eq!(d.active_sheet(), n);
        for id in d.sheet_ids() {
            assert!(d.delete_sheet(id).unwrap());
        }
        // Deleting the last sheet leaves a bare, empty, active Layout1.
        assert_eq!(d.sheet_count(), 1);
        let fresh = d.active_sheet();
        let s = d.sheet(fresh).unwrap();
        assert_eq!(s.name(), BARE_SHEET_NAME);
        assert!(s.content().views().is_empty());
        assert!(!s.is_bordered() && s.title_block_name().is_empty());
        assert_eq!(
            d.sheet(a).unwrap_err().code(),
            cw_geom::ErrorCode::UnderlyingObjectDeletedError
        );
    }

    #[test]
    fn sheet_limits() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let a = d.active_sheet();
        assert!(d.copy_sheet(a, &"n".repeat(256), false).is_err());
        assert_eq!(d.sheet_count(), 1);
        while d.sheet_count() < MAX_SHEETS {
            d.add_sheet(&SheetInput::default()).unwrap();
        }
        assert!(d.add_sheet(&SheetInput::default()).is_err());
        assert!(d.copy_sheet(a, "", false).is_err());
    }

    #[test]
    fn default_names_read_numbers_after_sheet() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let a = d.active_sheet();
        d.set_sheet_name(a, "sheet02").unwrap();
        let b = d.add_sheet(&SheetInput::default()).unwrap();
        assert_eq!(d.sheet(b).unwrap().name(), "Sheet1");
        let c = d.add_sheet(&SheetInput::default()).unwrap();
        assert_eq!(d.sheet(c).unwrap().name(), "Sheet3");
        assert_eq!(sheet_number("Sheet 4"), None);
        assert_eq!(sheet_number("SHEET7"), Some(7));
    }

    #[test]
    fn size_orientation_and_custom_size() {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let a = d.active_sheet();
        let b = d.add_sheet(&SheetInput::default()).unwrap();
        d.activate_sheet(a).unwrap();
        assert!(d.set_sheet_size(b, SheetSizes::Custom).is_err());
        assert!(d.set_sheet_size(b, SheetSizes::BAsme).is_err());
        d.set_sheet_orientation(b, SheetOrientationTypes::Portrait)
            .unwrap();
        assert_eq!(d.active_sheet(), b);
        d.set_sheet_size(b, SheetSizes::A0Iso).unwrap();
        assert_eq!(
            d.sheet(b).unwrap().orientation(),
            SheetOrientationTypes::Landscape
        );
        assert!(
            d.set_sheet_orientation(b, SheetOrientationTypes::Portrait)
                .is_err()
        );
        let mut c = CustomSheetSize::default();
        c.set_width(600.0).unwrap();
        c.set_height(400.0).unwrap();
        c.set_horizontal_zones(10).unwrap();
        d.set_sheet_custom_size(a, &c).unwrap();
        let s = d.sheet(a).unwrap();
        assert_eq!(s.sheet_size(), SheetSizes::Custom);
        assert_eq!(s.zones(), (10, 2));
        assert!(
            d.set_sheet_orientation(a, SheetOrientationTypes::Landscape)
                .is_err()
        );
        let back = d.sheet_custom_size(a).unwrap();
        assert_eq!(back.width(), 600.0);
        // Zero zones keep the current ones.
        let raw = CustomSheetSize::raw(500.0, 300.0, (0, 0));
        d.set_sheet_custom_size(a, &raw).unwrap();
        assert_eq!(d.sheet(a).unwrap().zones(), (10, 2));
        let too_big = CustomSheetSize::raw(5001.0, 300.0, (2, 2));
        assert!(d.set_sheet_custom_size(a, &too_big).is_err());
    }

    #[test]
    fn custom_size_setters_check_in_order() {
        let mut c = CustomSheetSize::default();
        assert!(c.set_width(0.0).is_err());
        assert!(c.set_height(f64::NAN).is_err());
        assert!(
            c.set_horizontal_zones(1)
                .unwrap_err()
                .message()
                .contains("at least")
        );
        assert!(
            c.set_horizontal_zones(1001)
                .unwrap_err()
                .message()
                .contains("even")
        );
        assert!(
            c.set_vertical_zones(1002)
                .unwrap_err()
                .message()
                .contains("exceed")
        );
    }

    #[test]
    fn inch_documents_limit_custom_sheets_in_millimetres() {
        let mut d = Drawing::new(DrawingStandardTypes::Asme, DrawingUnitTypes::Inch);
        let a = d.active_sheet();
        let ok = CustomSheetSize::raw(196.0, 10.0, (2, 2));
        d.set_sheet_custom_size(a, &ok).unwrap();
        let bad = CustomSheetSize::raw(197.0, 10.0, (2, 2));
        assert!(d.set_sheet_custom_size(a, &bad).is_err());
    }

    #[test]
    fn case_insensitive_names() {
        assert!(names_equal_ignoring_case("Sheet1", "SHEET1"));
        assert!(!names_equal_ignoring_case("Sheet1", "Sheet 1"));
        assert!(names_equal_ignoring_case("straße", "STRAßE"));
    }
}
