//! Sheet tables (drawing spec §15): bend, custom, configuration, hole and revision tables.
//!
//! A table is placed by its insertion point, the same way for every kind: right of the middle
//! of the paper the table's right side is on the point (it reaches left), otherwise its left
//! side. Below the middle the table grows upward from the point with direction `Up`; on or
//! above it the table hangs down from the point, and asking for `Up` then moves the point
//! down to the table's bottom corner, keeping the table where it is. With no placement point
//! given, bend, custom, hole and revision tables are placed 10 mm in from the sheet's
//! top-right paper corner, configuration tables at the paper origin. The direction orders
//! the rows: `Down` puts the title and header on top with rows below them, `Up` puts them at
//! the bottom with the rows stacked above.
//!
//! Bend, configuration and hole tables are computed from the design each time they are read
//! or drawn, so they follow design changes. Custom and revision tables hold their own text.

use std::collections::BTreeMap;

use cw_math::{Point2, Vector2};
use serde::{Deserialize, Serialize};

use crate::drawing::{Drawing, EntityId, SheetId, ViewId};
use crate::enums::{TableDirectionTypes, TableLocationTypes, ViewTypes};
use crate::error::{DrawingError, DrawingResult, EngineStatus, check_status, rejected_index};
use crate::geometry2d::ViewGeometry;
use crate::render::{Painter, SheetPicture, TextAnchor, layers, line};
use crate::view::{CurveRef, DrawingPoint, RoundKind};

/// Inset (mm) of the default table anchor from the sheet's top-right paper corner.
pub const TABLE_INSET_MM: f64 = 10.0;
/// Default title of a configuration table.
pub const CONFIGURATION_TABLE_TITLE: &str = "Configuration Table";
/// Default title of a hole table.
pub const HOLE_TABLE_TITLE: &str = "Hole Table";
/// Cell padding (mm) on each side of a cell text.
const CELL_PAD_MM: f64 = 1.5;
/// Row height as a multiple of the text height.
const ROW_PITCH: f64 = 2.0;

/// One bend of a bend table, as read (§15.2). Every value is display text.
#[derive(Clone, Debug, PartialEq)]
pub struct BendTableRow {
    /// Position of the bend in the flat pattern (0 = first).
    pub index: i32,
    /// The bend identifier.
    pub id: String,
    /// `UP` or `DOWN`.
    pub direction: String,
    /// The bend angle.
    pub angle: String,
    /// The inner bend radius.
    pub radius: String,
}

/// One row of a revision table (§15.6): a plain value; writing to it changes nothing until it
/// is passed back to the table.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RevisionTableRow {
    index: i32,
    /// Zone of the change.
    pub zone: String,
    /// Sheet of the change.
    pub sht: String,
    /// Revision label.
    pub rev: String,
    /// What changed.
    pub description: String,
    /// When.
    pub date: String,
    /// Who approved it.
    pub approved: String,
    /// Whether the row is shown.
    pub is_visible: bool,
    is_revision_row: bool,
}

impl RevisionTableRow {
    /// A new detached row: empty texts, visible, a revision row, source index -1.
    #[must_use]
    pub fn create() -> Self {
        Self {
            index: -1,
            zone: String::new(),
            sht: String::new(),
            rev: String::new(),
            description: String::new(),
            date: String::new(),
            approved: String::new(),
            is_visible: true,
            is_revision_row: true,
        }
    }

    /// The source index within its table (-1 for a created row).
    #[must_use]
    pub fn index(&self) -> i32 {
        self.index
    }

    /// Whether the row is a revision row.
    #[must_use]
    pub fn is_revision_row(&self) -> bool {
        self.is_revision_row
    }

    fn cells(&self) -> [&str; 6] {
        [
            &self.zone,
            &self.rev,
            &self.description,
            &self.date,
            &self.approved,
            &self.sht,
        ]
    }
}

/// Gives each revision row its position as its index.
fn renumber(rows: &mut [RevisionTableRow]) {
    for (i, r) in rows.iter_mut().enumerate() {
        r.index = i32::try_from(i).unwrap_or(i32::MAX);
    }
}

/// What a table shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub(crate) enum TableKind {
    Bend {
        view: Option<ViewId>,
    },
    Custom {
        rows: i32,
        columns: i32,
        #[serde(with = "cell_list")]
        cells: BTreeMap<(i32, i32), String>,
    },
    Configuration {
        title: String,
    },
    Hole {
        view: ViewId,
        origin: DrawingPoint,
        title: String,
    },
    Revision {
        rows: Vec<RevisionTableRow>,
        auto_populate_sheet: bool,
        auto_update_zone: bool,
    },
    PartsList {
        all_levels: bool,
        visible_only: bool,
    },
}

/// Custom-table cells as a list of `[row, column, text]` (file keys must be text).
mod cell_list {
    use std::collections::BTreeMap;

    use serde::{Deserialize, Deserializer, Serialize, Serializer};

    pub(super) fn serialize<S: Serializer>(
        cells: &BTreeMap<(i32, i32), String>,
        s: S,
    ) -> Result<S::Ok, S::Error> {
        cells
            .iter()
            .map(|((r, c), t)| (*r, *c, t))
            .collect::<Vec<_>>()
            .serialize(s)
    }

    pub(super) fn deserialize<'de, D: Deserializer<'de>>(
        d: D,
    ) -> Result<BTreeMap<(i32, i32), String>, D::Error> {
        Ok(Vec::<(i32, i32, String)>::deserialize(d)?
            .into_iter()
            .map(|(r, c, t)| ((r, c), t))
            .collect())
    }
}

/// The kinds of table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TableType {
    /// Bend table.
    Bend,
    /// Custom table.
    Custom,
    /// Configuration table.
    Configuration,
    /// Hole table.
    Hole,
    /// Revision table.
    Revision,
    /// Parts list (made by automatic drawing creation).
    PartsList,
}

impl TableKind {
    fn table_type(&self) -> TableType {
        match self {
            TableKind::Bend { .. } => TableType::Bend,
            TableKind::Custom { .. } => TableType::Custom,
            TableKind::Configuration { .. } => TableType::Configuration,
            TableKind::Hole { .. } => TableType::Hole,
            TableKind::Revision { .. } => TableType::Revision,
            TableKind::PartsList { .. } => TableType::PartsList,
        }
    }
}

/// A table on a sheet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Table {
    pub(crate) id: EntityId,
    pub(crate) kind: TableKind,
    /// The insertion point (paper mm): the table corner named by `corner`.
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) anchor: Point2,
    pub(crate) direction: TableDirectionTypes,
    /// Which table corner the insertion point is.
    #[serde(default = "top_right")]
    pub(crate) corner: TableLocationTypes,
}

fn top_right() -> TableLocationTypes {
    TableLocationTypes::TopRight
}

impl Table {
    /// The id.
    #[must_use]
    pub fn id(&self) -> EntityId {
        self.id
    }

    /// The kind.
    #[must_use]
    pub fn table_type(&self) -> TableType {
        self.kind.table_type()
    }

    /// The insertion point (paper mm), the table corner [`corner`](Self::corner) names.
    #[must_use]
    pub fn anchor_mm(&self) -> Point2 {
        self.anchor
    }

    /// Which table corner the insertion point is.
    #[must_use]
    pub fn corner(&self) -> TableLocationTypes {
        self.corner
    }

    pub(crate) fn remap_view(&mut self, map: &dyn Fn(ViewId) -> ViewId) {
        match &mut self.kind {
            TableKind::Bend { view } => *view = view.map(map),
            TableKind::Hole { view, origin, .. } => {
                *view = map(*view);
                if let Some(c) = origin.parent_curve() {
                    *origin = DrawingPoint::on_curve(
                        origin.coordinate(),
                        CurveRef {
                            view: map(c.view),
                            handle: c.handle,
                        },
                    );
                }
            }
            _ => {}
        }
    }
}

/// Input of a bend table.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct BendTableInput {
    view: Option<ViewId>,
    placement_point: Option<DrawingPoint>,
    /// Row order.
    pub direction: TableDirectionTypes,
}

impl BendTableInput {
    /// The view the bends are read from.
    #[must_use]
    pub fn view(&self) -> Option<ViewId> {
        self.view
    }

    /// Sets the view; `None` is refused. Only a flat-pattern view is used, any other view is
    /// ignored when the table is added.
    pub fn set_view(&mut self, view: Option<ViewId>) -> DrawingResult<()> {
        self.view = Some(view.ok_or_else(crate::error::rejected_value)?);
        Ok(())
    }

    /// The placement point.
    #[must_use]
    pub fn placement_point(&self) -> Option<DrawingPoint> {
        self.placement_point
    }

    /// Sets the placement point (the table's top-right corner); `None` is refused.
    pub fn set_placement_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        self.placement_point = Some(p.ok_or_else(crate::error::rejected_value)?);
        Ok(())
    }
}

/// Input of a custom table. Both counts start at 0, so they must be set before adding.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CustomTableInput {
    /// Number of rows (stored as given).
    pub row_count: i32,
    /// Number of columns (stored as given).
    pub column_count: i32,
    placement_point: Option<DrawingPoint>,
    /// Row order.
    pub direction: TableDirectionTypes,
}

impl CustomTableInput {
    /// The placement point.
    #[must_use]
    pub fn placement_point(&self) -> Option<DrawingPoint> {
        self.placement_point
    }

    /// Sets the placement point; `None` is refused.
    pub fn set_placement_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        self.placement_point = Some(p.ok_or_else(crate::error::rejected_value)?);
        Ok(())
    }
}

/// Input of a configuration table.
#[derive(Clone, Debug, PartialEq)]
pub struct ConfigurationTableInput {
    title: String,
    placement_point: Option<DrawingPoint>,
    /// Row order.
    pub direction: TableDirectionTypes,
}

impl Default for ConfigurationTableInput {
    fn default() -> Self {
        Self {
            title: CONFIGURATION_TABLE_TITLE.to_string(),
            placement_point: None,
            direction: TableDirectionTypes::Down,
        }
    }
}

impl ConfigurationTableInput {
    /// The title.
    #[must_use]
    pub fn title(&self) -> &str {
        &self.title
    }

    /// Sets the title; `None` is stored as empty, and an empty title leaves the table
    /// with the default title.
    pub fn set_title(&mut self, title: Option<&str>) {
        self.title = title.unwrap_or_default().to_string();
    }

    /// The placement point.
    #[must_use]
    pub fn placement_point(&self) -> Option<DrawingPoint> {
        self.placement_point
    }

    /// Sets the placement point; `None` is refused.
    pub fn set_placement_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        self.placement_point = Some(p.ok_or_else(crate::error::rejected_value)?);
        Ok(())
    }
}

/// Input of a hole table.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleTableInput {
    view: Option<ViewId>,
    origin: Option<DrawingPoint>,
    title: String,
    placement_point: Option<DrawingPoint>,
    /// Row order.
    pub direction: TableDirectionTypes,
}

impl Default for HoleTableInput {
    fn default() -> Self {
        Self {
            view: None,
            origin: None,
            title: HOLE_TABLE_TITLE.to_string(),
            placement_point: None,
            direction: TableDirectionTypes::Down,
        }
    }
}

impl HoleTableInput {
    /// The view whose holes are listed.
    #[must_use]
    pub fn view(&self) -> Option<ViewId> {
        self.view
    }

    /// Sets the view; `None` is refused. An origin read from another view is cleared.
    pub fn set_view(&mut self, view: Option<ViewId>) -> DrawingResult<()> {
        let v = view.ok_or_else(crate::error::rejected_value)?;
        if self
            .origin
            .and_then(|o| o.parent_curve())
            .is_some_and(|c| c.view != v)
        {
            self.origin = None;
        }
        self.view = Some(v);
        Ok(())
    }

    /// The origin the hole positions are measured from.
    #[must_use]
    pub fn origin_point(&self) -> Option<DrawingPoint> {
        self.origin
    }

    /// Sets the origin; it must be a point read from a view curve, of the chosen view when
    /// one is set.
    pub fn set_origin_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        let p = p.ok_or_else(crate::error::rejected_value)?;
        let Some(c) = p.parent_curve() else {
            return Err(DrawingError::bad_call(
                "the hole table origin is not a point of view geometry",
            ));
        };
        if self.view.is_some_and(|v| v != c.view) {
            return Err(DrawingError::bad_call(
                "the hole table origin is not on the selected view",
            ));
        }
        self.origin = Some(p);
        Ok(())
    }

    /// The title.
    #[must_use]
    pub fn title(&self) -> &str {
        &self.title
    }

    /// Sets the title; `None` or empty restores the default.
    pub fn set_title(&mut self, title: Option<&str>) {
        self.title = match title {
            Some(t) if !t.is_empty() => t.to_string(),
            _ => HOLE_TABLE_TITLE.to_string(),
        };
    }

    /// The placement point.
    #[must_use]
    pub fn placement_point(&self) -> Option<DrawingPoint> {
        self.placement_point
    }

    /// Sets the placement point; `None` is refused.
    pub fn set_placement_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        self.placement_point = Some(p.ok_or_else(crate::error::rejected_value)?);
        Ok(())
    }
}

/// Input of a revision table.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RevisionTableInput {
    rows: Vec<RevisionTableRow>,
    /// Fill an empty sheet column with the sheet number.
    pub do_auto_populate_sheet: bool,
    /// Keep the zone column up to date.
    pub do_auto_update_zone: bool,
    placement_point: Option<DrawingPoint>,
    /// Row order.
    pub direction: TableDirectionTypes,
}

impl RevisionTableInput {
    /// Copies of the rows.
    #[must_use]
    pub fn revision_table_rows(&self) -> Vec<RevisionTableRow> {
        self.rows.clone()
    }

    /// Sets the rows (copied in); a missing element is refused.
    pub fn set_revision_table_rows(
        &mut self,
        rows: &[Option<RevisionTableRow>],
    ) -> DrawingResult<()> {
        let mut out = Vec::with_capacity(rows.len());
        for r in rows {
            out.push(
                r.clone()
                    .ok_or_else(|| DrawingError::bad_call("a revision row is missing"))?,
            );
        }
        self.rows = out;
        Ok(())
    }

    /// The placement point.
    #[must_use]
    pub fn placement_point(&self) -> Option<DrawingPoint> {
        self.placement_point
    }

    /// Sets the placement point; `None` is refused.
    pub fn set_placement_point(&mut self, p: Option<DrawingPoint>) -> DrawingResult<()> {
        self.placement_point = Some(p.ok_or_else(crate::error::rejected_value)?);
        Ok(())
    }
}

/// One listed hole: tag, position relative to the origin (model mm) and diameter (model mm).
#[derive(Clone, Debug, PartialEq)]
pub struct HoleRecord {
    /// Tag: a letter per diameter, a number per hole (`A1`, `A2`, `B1`, ...).
    pub tag: String,
    /// X from the origin (model mm).
    pub x: f64,
    /// Y from the origin (model mm).
    pub y: f64,
    /// Diameter (model mm).
    pub diameter: f64,
}

fn table_kind_name(t: TableType) -> &'static str {
    match t {
        TableType::Bend => "bend",
        TableType::Custom => "custom",
        TableType::Configuration => "configuration",
        TableType::Hole => "hole",
        TableType::Revision => "revision",
        TableType::PartsList => "parts list",
    }
}

impl Drawing {
    fn tables_of(&self, sheet: SheetId, t: TableType) -> DrawingResult<Vec<EntityId>> {
        Ok(self
            .sheet(sheet)?
            .content
            .tables
            .iter()
            .filter(|x| x.table_type() == t)
            .map(|x| x.id)
            .collect())
    }

    /// A table.
    pub fn table(&self, id: EntityId) -> DrawingResult<&Table> {
        self.sheets
            .iter()
            .flat_map(|s| s.content.tables.iter())
            .find(|t| t.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    fn table_mut(&mut self, id: EntityId) -> DrawingResult<&mut Table> {
        self.sheets
            .iter_mut()
            .flat_map(|s| s.content.tables.iter_mut())
            .find(|t| t.id == id)
            .ok_or_else(DrawingError::deleted)
    }

    fn table_sheet(&self, id: EntityId) -> DrawingResult<SheetId> {
        self.sheets
            .iter()
            .find(|s| s.content.tables.iter().any(|t| t.id == id))
            .map(|s| s.id)
            .ok_or_else(DrawingError::deleted)
    }

    /// The default anchor: 10 mm in from the sheet's top-right paper corner.
    fn default_table_anchor(&self, sheet: SheetId) -> DrawingResult<Point2> {
        let s = self.sheet(sheet)?;
        let (w, h) = s.paper_mm;
        if w <= 0.0 || h <= 0.0 {
            return Err(DrawingError::bad_call(
                "the sheet size is unknown, so the table cannot be placed",
            ));
        }
        Ok(Point2::new(w - TABLE_INSET_MM, h - TABLE_INSET_MM))
    }

    fn push_table(
        &mut self,
        sheet: SheetId,
        kind: TableKind,
        anchor: Point2,
        direction: TableDirectionTypes,
    ) -> DrawingResult<EntityId> {
        let id = EntityId(self.next());
        self.sheet_mut(sheet)?.content.tables.push(Table {
            id,
            kind,
            anchor,
            direction,
            corner: TableLocationTypes::TopRight,
        });
        Ok(id)
    }

    /// Adds a table at an insertion point (see the module notes): the corner it takes and
    /// the direction it gets follow from where the point lies on the paper.
    fn place_new_table(
        &mut self,
        sheet: SheetId,
        kind: TableKind,
        at: Point2,
        requested: TableDirectionTypes,
    ) -> DrawingResult<EntityId> {
        let (w, h) = self.sheet(sheet)?.paper_mm;
        let right = at.x > w / 2.0;
        let (top, bottom) = if right {
            (
                TableLocationTypes::TopRight,
                TableLocationTypes::BottomRight,
            )
        } else {
            (TableLocationTypes::TopLeft, TableLocationTypes::BottomLeft)
        };
        let lower = at.y < h / 2.0;
        let direction = if lower {
            TableDirectionTypes::Up
        } else {
            TableDirectionTypes::Down
        };
        let id = self.push_table(sheet, kind, at, direction)?;
        self.table_mut(id)?.corner = if lower { bottom } else { top };
        if !lower && requested == TableDirectionTypes::Up {
            let height = self.table_box_mm(id)?.map_or(0.0, |(lo, hi)| hi.y - lo.y);
            let t = self.table_mut(id)?;
            t.anchor = Point2::new(at.x, at.y - height);
            t.corner = bottom;
            t.direction = TableDirectionTypes::Up;
        }
        Ok(id)
    }

    /// Number of tables of a kind on a sheet.
    pub fn table_count(&self, sheet: SheetId, t: TableType) -> DrawingResult<usize> {
        Ok(self.tables_of(sheet, t)?.len())
    }

    /// The table of a kind at an index. Bend and custom tables answer `None` out of range;
    /// configuration and hole tables refuse the index.
    pub fn table_item(
        &self,
        sheet: SheetId,
        t: TableType,
        index: i64,
    ) -> DrawingResult<Option<EntityId>> {
        let all = self.tables_of(sheet, t)?;
        let found = usize::try_from(index)
            .ok()
            .and_then(|i| all.get(i).copied());
        match (found, t) {
            (Some(id), _) => Ok(Some(id)),
            (None, TableType::Configuration | TableType::Hole) => Err(rejected_index()),
            (None, _) => Ok(None),
        }
    }

    /// A fresh bend table input.
    #[must_use]
    pub fn create_bend_table_input(&self) -> BendTableInput {
        BendTableInput::default()
    }

    /// Adds a bend table (§15.2). A flat-pattern view in the input names the source; any
    /// other view is ignored and the design's flat pattern is used. A design without bends
    /// is refused.
    pub fn add_bend_table(
        &mut self,
        sheet: SheetId,
        input: Option<&BendTableInput>,
    ) -> DrawingResult<EntityId> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the table input is missing"))?;
        self.sheet(sheet)?;
        let view = input.view.filter(|v| {
            self.view_type(*v)
                .is_ok_and(|t| t == ViewTypes::FlatPattern)
        });
        let anchor = match input.placement_point {
            Some(p) => self.to_paper(p.coordinate()),
            None => self.default_table_anchor(sheet)?,
        };
        let has_bends = self.bend_source(view).is_some_and(|f| !f.bends.is_empty());
        if !has_bends {
            check_status(EngineStatus::NoBendData, "bend table creation")?;
        }
        self.place_new_table(sheet, TableKind::Bend { view }, anchor, input.direction)
    }

    /// The flat pattern a bend table lists: that of its flat-pattern view (which may show a
    /// sheet-metal component), otherwise the design's.
    fn bend_source(&self, view: Option<ViewId>) -> Option<crate::model::ModelFlatPattern> {
        match view.and_then(|v| self.view(v).ok()) {
            Some(v) => self.view_flat_pattern(v),
            None => self.reference.as_ref().and_then(|r| r.model.flat_pattern()),
        }
    }

    /// The bends listed by a bend table, read from the design now.
    pub fn bend_table_rows(&self, table: EntityId) -> DrawingResult<Vec<BendTableRow>> {
        let t = self.table(table)?;
        let TableKind::Bend { view } = t.kind else {
            return Err(DrawingError::bad_call("the table is not a bend table"));
        };
        let flat = self
            .bend_source(view)
            .ok_or_else(|| DrawingError::bad_call("the bend table rows could not be read"))?;
        Ok(flat
            .bends
            .iter()
            .enumerate()
            .map(|(i, b)| BendTableRow {
                index: i32::try_from(i).unwrap_or(i32::MAX),
                id: b.id.clone(),
                direction: if b.up { "UP" } else { "DOWN" }.to_string(),
                angle: self.settings.format_angle(b.angle),
                radius: self.settings.format_paper_length(b.radius * 10.0),
            })
            .collect())
    }

    /// A fresh custom table input.
    #[must_use]
    pub fn create_custom_table_input(&self) -> CustomTableInput {
        CustomTableInput::default()
    }

    /// Adds a custom table (§15.3). A row or column count below one is refused and no table
    /// is added.
    pub fn add_custom_table(
        &mut self,
        sheet: SheetId,
        input: Option<&CustomTableInput>,
    ) -> DrawingResult<EntityId> {
        let input =
            input.ok_or_else(|| DrawingError::bad_call("the custom table input is missing"))?;
        if input.row_count == 0 {
            return Err(DrawingError::bad_call("a custom table needs rows"));
        }
        if input.column_count == 0 {
            return Err(DrawingError::bad_call("a custom table needs columns"));
        }
        if self.sheet(sheet)?.name.is_empty() {
            return Err(DrawingError::bad_call("the table's sheet has no name"));
        }
        let anchor = match input.placement_point {
            Some(p) => self.to_paper(p.coordinate()),
            None => self.default_table_anchor(sheet)?,
        };
        if input.row_count < 0 || input.column_count < 0 {
            check_status(EngineStatus::InvalidInput, "custom table creation")?;
        }
        self.place_new_table(
            sheet,
            TableKind::Custom {
                rows: input.row_count,
                columns: input.column_count,
                cells: BTreeMap::new(),
            },
            anchor,
            input.direction,
        )
    }

    /// Writes one cell of a custom table. A negative index fails; a cell past the end is
    /// accepted and nothing is written.
    pub fn set_custom_table_cell(
        &mut self,
        table: EntityId,
        row: i32,
        column: i32,
        data: &str,
    ) -> DrawingResult<bool> {
        let t = self.table_mut(table)?;
        let TableKind::Custom {
            rows,
            columns,
            cells,
        } = &mut t.kind
        else {
            return Err(DrawingError::bad_call("the table is not a custom table"));
        };
        if row < 0 || column < 0 {
            return Err(DrawingError::bad_call("the cell data could not be written"));
        }
        // A cell past the end is accepted and nothing is written.
        if row >= *rows || column >= *columns {
            return Ok(true);
        }
        if data.is_empty() {
            cells.remove(&(row, column));
        } else {
            cells.insert((row, column), data.to_string());
        }
        Ok(true)
    }

    /// Reads one cell of a custom table; a cell outside the table reads as empty.
    pub fn custom_table_cell(&self, table: EntityId, row: i32, column: i32) -> String {
        match self.table(table).map(|t| &t.kind) {
            Ok(TableKind::Custom { cells, .. }) => {
                cells.get(&(row, column)).cloned().unwrap_or_default()
            }
            _ => String::new(),
        }
    }

    /// Row count of a table: data rows for custom tables, bends for bend tables, rows for
    /// revision tables, configurations or holes for the others.
    pub fn table_row_count(&self, table: EntityId) -> DrawingResult<i32> {
        let t = self.table(table)?;
        let n = match &t.kind {
            TableKind::Custom { rows, .. } => return Ok(*rows),
            TableKind::Bend { .. } => self.bend_table_rows(table)?.len(),
            TableKind::Revision { rows, .. } => rows.len(),
            TableKind::Configuration { .. } => self.configuration_names().len(),
            TableKind::PartsList { .. } => self.parts_list_rows(table)?.len(),
            TableKind::Hole { .. } => self.hole_table_holes(table)?.len(),
        };
        Ok(i32::try_from(n).unwrap_or(i32::MAX))
    }

    /// Column count of a table.
    pub fn table_column_count(&self, table: EntityId) -> DrawingResult<i32> {
        Ok(match &self.table(table)?.kind {
            TableKind::Custom { columns, .. } => *columns,
            TableKind::Bend { .. } | TableKind::Hole { .. } => 4,
            TableKind::Revision { .. } => 6,
            TableKind::Configuration { .. } => 1,
            TableKind::PartsList { .. } => 5,
        })
    }

    /// The row order of a table.
    pub fn table_direction(&self, table: EntityId) -> DrawingResult<TableDirectionTypes> {
        Ok(self.table(table)?.direction)
    }

    /// Sets the row order of a table.
    pub fn set_table_direction(
        &mut self,
        table: EntityId,
        direction: TableDirectionTypes,
    ) -> DrawingResult<()> {
        self.table_mut(table)?.direction = direction;
        Ok(())
    }

    fn configuration_names(&self) -> Vec<String> {
        self.reference
            .as_ref()
            .map(|r| r.model.configurations())
            .unwrap_or_default()
    }

    /// A fresh configuration table input.
    #[must_use]
    pub fn create_configuration_table_input(&self) -> ConfigurationTableInput {
        ConfigurationTableInput::default()
    }

    /// Adds a configuration table (§15.4); the design must be configured. With no
    /// placement point the table is anchored at the paper origin.
    pub fn add_configuration_table(
        &mut self,
        sheet: SheetId,
        input: Option<&ConfigurationTableInput>,
    ) -> DrawingResult<EntityId> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the table input is missing"))?;
        self.sheet(sheet)?;
        let anchor = input
            .placement_point
            .map_or(Point2::ORIGIN, |p| self.to_paper(p.coordinate()));
        if self.configuration_names().is_empty() {
            check_status(EngineStatus::NotConfigured, "configuration table creation")?;
        }
        let title = if input.title.is_empty() {
            CONFIGURATION_TABLE_TITLE.to_string()
        } else {
            input.title.clone()
        };
        self.place_new_table(
            sheet,
            TableKind::Configuration { title },
            anchor,
            input.direction,
        )
    }

    /// The title of a configuration or hole table.
    pub fn table_title(&self, table: EntityId) -> DrawingResult<String> {
        match &self.table(table)?.kind {
            TableKind::Configuration { title } | TableKind::Hole { title, .. } => Ok(title.clone()),
            _ => Err(DrawingError::bad_call("the table has no title")),
        }
    }

    /// Sets the title of a configuration or hole table; it must not be empty.
    pub fn set_table_title(&mut self, table: EntityId, title: Option<&str>) -> DrawingResult<()> {
        let t = self.table_mut(table)?;
        let kind = table_kind_name(t.table_type());
        let value = match title {
            Some(v) if !v.is_empty() => v.to_string(),
            _ => {
                return Err(DrawingError::bad_call(format!(
                    "a {kind} table title is required"
                )));
            }
        };
        match &mut t.kind {
            TableKind::Configuration { title } | TableKind::Hole { title, .. } => {
                *title = value;
                Ok(())
            }
            _ => Err(DrawingError::bad_call("the table has no title")),
        }
    }

    /// A fresh hole table input.
    #[must_use]
    pub fn create_hole_table_input(&self) -> HoleTableInput {
        HoleTableInput::default()
    }

    /// Adds a hole table (§15.5) listing the holes seen end-on in a view, measured from an
    /// origin on that view.
    pub fn add_hole_table(
        &mut self,
        sheet: SheetId,
        input: Option<&HoleTableInput>,
    ) -> DrawingResult<EntityId> {
        let input = input.ok_or_else(|| DrawingError::bad_call("the table input is missing"))?;
        self.sheet(sheet)?;
        let view = input
            .view
            .ok_or_else(|| DrawingError::bad_call("a hole table needs a view"))?;
        let origin = input
            .origin
            .ok_or_else(|| DrawingError::bad_call("a hole table needs an origin point"))?;
        let curve = origin.parent_curve();
        if curve.is_some_and(|c| c.view != view) {
            return Err(DrawingError::bad_call(
                "the hole table origin is not on the selected view",
            ));
        }
        if curve.is_none() {
            return Err(DrawingError::bad_call(
                "the hole table origin has no curve geometry",
            ));
        }
        let anchor = match input.placement_point {
            Some(p) => self.to_paper(p.coordinate()),
            None => self.default_table_anchor(sheet)?,
        };
        if self.view_sheet(view)? != sheet {
            check_status(EngineStatus::InvalidInput, "hole table creation")?;
        }
        self.place_new_table(
            sheet,
            TableKind::Hole {
                view,
                origin,
                title: input.title.clone(),
            },
            anchor,
            input.direction,
        )
    }

    /// The holes a hole table lists: every visible end-on hole circle of its view, grouped
    /// by diameter (smallest first, one letter each) and ordered by position within a group.
    pub fn hole_table_holes(&self, table: EntityId) -> DrawingResult<Vec<HoleRecord>> {
        let TableKind::Hole { view, origin, .. } = &self.table(table)?.kind else {
            return Err(DrawingError::bad_call("the table is not a hole table"));
        };
        let v = self.view(*view)?;
        let k = v.effective_scale();
        let o = self.to_paper(origin.coordinate());
        let mut holes: Vec<(f64, Point2)> = Vec::new();
        for c in v.curves() {
            if !matches!(c.round, Some((RoundKind::Hole, _))) {
                continue;
            }
            if let ViewGeometry::Circle { center, radius } = c.geometry() {
                let d = 2.0 * radius / k;
                if !holes
                    .iter()
                    .any(|(dd, p)| p.distance_to(*center) < 1e-6 && (dd - d).abs() < 1e-6)
                {
                    holes.push((d, *center));
                }
            }
        }
        let mut sizes: Vec<f64> = Vec::new();
        for (d, _) in &holes {
            if !sizes.iter().any(|s| (s - d).abs() < 1e-6) {
                sizes.push(*d);
            }
        }
        sizes.sort_by(f64::total_cmp);
        let mut out = Vec::new();
        for (gi, s) in sizes.iter().enumerate() {
            let mut group: Vec<Point2> = holes
                .iter()
                .filter(|(d, _)| (d - s).abs() < 1e-6)
                .map(|(_, p)| *p)
                .collect();
            group.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
            for (i, p) in group.into_iter().enumerate() {
                out.push(HoleRecord {
                    tag: format!(
                        "{}{}",
                        crate::render::zone_letter(i32::try_from(gi).unwrap_or(0)),
                        i + 1
                    ),
                    x: (p.x - o.x) / k,
                    y: (p.y - o.y) / k,
                    diameter: *s,
                });
            }
        }
        Ok(out)
    }

    /// A fresh revision table input.
    #[must_use]
    pub fn create_revision_table_input(&self) -> RevisionTableInput {
        RevisionTableInput::default()
    }

    /// Adds the sheet's revision table (§15.6); a sheet holds at most one.
    pub fn add_revision_table(
        &mut self,
        sheet: SheetId,
        input: Option<&RevisionTableInput>,
    ) -> DrawingResult<EntityId> {
        let input =
            input.ok_or_else(|| DrawingError::bad_call("the revision table input is missing"))?;
        if !self.tables_of(sheet, TableType::Revision)?.is_empty() {
            return Err(DrawingError::bad_call(
                "the sheet already has a revision table",
            ));
        }
        let mut rows = input.rows.clone();
        renumber(&mut rows);
        let anchor = match input.placement_point {
            Some(p) => self.to_paper(p.coordinate()),
            None => self.default_table_anchor(sheet)?,
        };
        self.place_new_table(
            sheet,
            TableKind::Revision {
                rows,
                auto_populate_sheet: input.do_auto_populate_sheet,
                auto_update_zone: input.do_auto_update_zone,
            },
            anchor,
            input.direction,
        )
    }

    /// The sheet's revision table.
    pub fn revision_table(&self, sheet: SheetId) -> DrawingResult<Option<EntityId>> {
        Ok(self.tables_of(sheet, TableType::Revision)?.first().copied())
    }

    fn revision_parts(
        &mut self,
        table: EntityId,
    ) -> DrawingResult<(&mut Vec<RevisionTableRow>, &mut bool, &mut bool)> {
        match &mut self.table_mut(table)?.kind {
            TableKind::Revision {
                rows,
                auto_populate_sheet,
                auto_update_zone,
            } => Ok((rows, auto_populate_sheet, auto_update_zone)),
            _ => Err(DrawingError::bad_call("the table is not a revision table")),
        }
    }

    /// Copies of the revision table's rows. A row's index is its position among the table's
    /// rows, so deleting a row moves the later ones down by one.
    pub fn revision_table_rows(&self, table: EntityId) -> DrawingResult<Vec<RevisionTableRow>> {
        match &self.table(table)?.kind {
            TableKind::Revision { rows, .. } => Ok(rows.clone()),
            _ => Err(DrawingError::bad_call(
                "the revision table rows could not be read",
            )),
        }
    }

    /// Appends a revision row.
    pub fn add_revision(
        &mut self,
        table: EntityId,
        row: Option<&RevisionTableRow>,
    ) -> DrawingResult<bool> {
        let row = row.ok_or_else(|| DrawingError::bad_call("the revision row is missing"))?;
        let (rows, _, _) = self.revision_parts(table)?;
        rows.push(row.clone());
        renumber(rows);
        Ok(true)
    }

    /// Deletes the row at a position.
    pub fn delete_revision_row(&mut self, table: EntityId, row_index: i32) -> DrawingResult<bool> {
        let i = usize::try_from(row_index)
            .map_err(|_| DrawingError::bad_call("the revision row index is not valid"))?;
        let (rows, _, _) = self.revision_parts(table)?;
        if i >= rows.len() {
            check_status(EngineStatus::InvalidRowIndex, "deleteRow")?;
        }
        rows.remove(i);
        renumber(rows);
        Ok(true)
    }

    /// Shows or hides the row with a source index.
    pub fn set_revision_visibility(
        &mut self,
        table: EntityId,
        revision_index: i32,
        visible: bool,
    ) -> DrawingResult<bool> {
        if revision_index < 0 {
            return Err(DrawingError::bad_call(
                "the revision row index is not valid",
            ));
        }
        let (rows, _, _) = self.revision_parts(table)?;
        let r = rows
            .iter_mut()
            .find(|r| r.index == revision_index)
            .ok_or_else(|| DrawingError::bad_call("no revision row has that source index"))?;
        r.is_visible = visible;
        Ok(true)
    }

    /// Rewrites the row at a position; empty texts leave the stored text unchanged and the
    /// revision label is required.
    pub fn update_revision_row(
        &mut self,
        table: EntityId,
        row_index: i32,
        row: Option<&RevisionTableRow>,
    ) -> DrawingResult<bool> {
        let i = usize::try_from(row_index)
            .map_err(|_| DrawingError::bad_call("the revision row index is not valid"))?;
        let row = row.ok_or_else(|| DrawingError::bad_call("the revision row is missing"))?;
        let (rows, _, _) = self.revision_parts(table)?;
        if row.rev.is_empty() {
            return Err(DrawingError::bad_call(
                "an updated revision row needs a revision label",
            ));
        }
        if i >= rows.len() {
            check_status(EngineStatus::InvalidRowIndex, "updateRevisionRow")?;
        }
        let r = &mut rows[i];
        for (dst, src) in [
            (&mut r.zone, &row.zone),
            (&mut r.sht, &row.sht),
            (&mut r.rev, &row.rev),
            (&mut r.description, &row.description),
            (&mut r.date, &row.date),
            (&mut r.approved, &row.approved),
        ] {
            if !src.is_empty() {
                dst.clone_from(src);
            }
        }
        r.is_visible = row.is_visible;
        Ok(true)
    }

    /// Whether an empty sheet column shows the sheet number.
    pub fn revision_auto_populate_sheet(&mut self, table: EntityId) -> DrawingResult<bool> {
        Ok(*self.revision_parts(table)?.1)
    }

    /// Sets the sheet-column option.
    pub fn set_revision_auto_populate_sheet(
        &mut self,
        table: EntityId,
        value: bool,
    ) -> DrawingResult<()> {
        *self.revision_parts(table)?.1 = value;
        Ok(())
    }

    /// Whether the zone column is kept up to date.
    pub fn revision_auto_update_zone(&mut self, table: EntityId) -> DrawingResult<bool> {
        Ok(*self.revision_parts(table)?.2)
    }

    /// Sets the zone-column option.
    pub fn set_revision_auto_update_zone(
        &mut self,
        table: EntityId,
        value: bool,
    ) -> DrawingResult<()> {
        *self.revision_parts(table)?.2 = value;
        Ok(())
    }

    /// Adds a parts list (automatic creation) anchored at a sheet corner, 10 mm in from the
    /// paper edge. Every component is listed (the omit-by-keyword setting only decides which
    /// component sheets automatic creation makes); `visible_only` drops hidden components.
    pub(crate) fn add_parts_list(
        &mut self,
        sheet: SheetId,
        corner: TableLocationTypes,
        all_levels: bool,
        visible_only: bool,
    ) -> DrawingResult<EntityId> {
        let (w, h) = self.sheet(sheet)?.paper_mm;
        let anchor = match corner {
            TableLocationTypes::TopLeft => Point2::new(TABLE_INSET_MM, h - TABLE_INSET_MM),
            TableLocationTypes::TopRight => Point2::new(w - TABLE_INSET_MM, h - TABLE_INSET_MM),
            TableLocationTypes::BottomLeft => Point2::new(TABLE_INSET_MM, TABLE_INSET_MM),
            TableLocationTypes::BottomRight => Point2::new(w - TABLE_INSET_MM, TABLE_INSET_MM),
        };
        let direction = self
            .settings
            .table_settings
            .parts_list_settings
            .table_direction;
        let id = self.push_table(
            sheet,
            TableKind::PartsList {
                all_levels,
                visible_only,
            },
            anchor,
            direction,
        )?;
        self.table_mut(id)?.corner = corner;
        Ok(id)
    }

    /// Moves a table so that the given corner sits at a paper point.
    pub(crate) fn place_table_corner(
        &mut self,
        table: EntityId,
        corner: TableLocationTypes,
        at: Point2,
    ) -> DrawingResult<()> {
        let t = self.table_mut(table)?;
        t.corner = corner;
        t.anchor = at;
        Ok(())
    }

    /// The rows of a parts list: item number, quantity, part number, description, material.
    pub fn parts_list_rows(&self, table: EntityId) -> DrawingResult<Vec<Vec<String>>> {
        let TableKind::PartsList {
            all_levels,
            visible_only,
        } = &self.table(table)?.kind
        else {
            return Err(DrawingError::bad_call("the table is not a parts list"));
        };
        let Some(r) = self.reference.as_ref() else {
            return Ok(Vec::new());
        };
        let rows = r
            .model
            .components(r.configuration.as_deref())
            .into_iter()
            .filter(|c| *all_levels || c.level <= 1)
            .filter(|c| !*visible_only || c.visible)
            .enumerate()
            .map(|(i, c)| {
                vec![
                    (i + 1).to_string(),
                    c.quantity.to_string(),
                    if c.part_number.is_empty() {
                        c.name.clone()
                    } else {
                        c.part_number.clone()
                    },
                    c.description.clone(),
                    c.material.clone(),
                ]
            })
            .collect();
        Ok(rows)
    }

    /// The cells of a table as drawn: an optional title, the header and the rows.
    pub fn table_cells(
        &self,
        table: EntityId,
    ) -> DrawingResult<(Option<String>, Vec<Vec<String>>)> {
        let t = self.table(table)?;
        let sheet = self.table_sheet(table)?;
        let mm = |v: f64| self.settings.format_paper_length(v);
        Ok(match &t.kind {
            TableKind::Bend { .. } => {
                let mut rows = vec![vec![
                    "BEND ID".to_string(),
                    "DIRECTION".to_string(),
                    "ANGLE".to_string(),
                    "RADIUS".to_string(),
                ]];
                rows.extend(
                    self.bend_table_rows(table)?
                        .into_iter()
                        .map(|r| vec![r.id, r.direction, r.angle, r.radius]),
                );
                (None, rows)
            }
            TableKind::Custom {
                rows: n,
                columns,
                cells,
            } => (
                None,
                (0..(*n).max(0))
                    .map(|r| {
                        (0..(*columns).max(0))
                            .map(|c| cells.get(&(r, c)).cloned().unwrap_or_default())
                            .collect()
                    })
                    .collect(),
            ),
            TableKind::Configuration { title } => {
                let mut rows = vec![vec!["CONFIGURATION".to_string()]];
                rows.extend(self.configuration_names().into_iter().map(|n| vec![n]));
                (Some(title.clone()), rows)
            }
            TableKind::Hole { title, .. } => {
                let mut rows = vec![vec![
                    "TAG".to_string(),
                    "X".to_string(),
                    "Y".to_string(),
                    "SIZE".to_string(),
                ]];
                rows.extend(self.hole_table_holes(table)?.into_iter().map(|h| {
                    vec![
                        h.tag,
                        mm(h.x),
                        mm(h.y),
                        format!("\u{2300}{}", mm(h.diameter)),
                    ]
                }));
                (Some(title.clone()), rows)
            }
            TableKind::Revision {
                rows,
                auto_populate_sheet,
                ..
            } => {
                let sheet_no = (self.sheet_index(sheet)? + 1).to_string();
                let mut out = vec![
                    ["ZONE", "REV", "DESCRIPTION", "DATE", "APPROVED", "SHEET"]
                        .iter()
                        .map(|s| (*s).to_string())
                        .collect::<Vec<_>>(),
                ];
                for r in rows.iter().filter(|r| r.is_visible) {
                    let mut cells: Vec<String> =
                        r.cells().iter().map(|s| (*s).to_string()).collect();
                    if *auto_populate_sheet && cells[5].is_empty() {
                        cells[5].clone_from(&sheet_no);
                    }
                    out.push(cells);
                }
                (Some("REVISION HISTORY".to_string()), out)
            }
            TableKind::PartsList { .. } => {
                let mut out = vec![
                    ["ITEM", "QTY", "PART NUMBER", "DESCRIPTION", "MATERIAL"]
                        .iter()
                        .map(|s| (*s).to_string())
                        .collect::<Vec<_>>(),
                ];
                out.extend(self.parts_list_rows(table)?);
                (Some("PARTS LIST".to_string()), out)
            }
        })
    }

    /// The paper box a table is drawn in (lower-left and upper-right corners), `None` for a
    /// table without columns.
    pub(crate) fn table_box_mm(&self, table: EntityId) -> DrawingResult<Option<(Point2, Point2)>> {
        let t = self.table(table)?;
        let p = Painter::new(self);
        let th = p.text_height();
        let (title, rows) = self.table_cells(table)?;
        let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
        if columns == 0 {
            return Ok(None);
        }
        let total_w: f64 = column_widths(&rows, columns, &p.font(), th).iter().sum();
        let n = rows.len() + usize::from(title.is_some());
        let total_h = ROW_PITCH * th * n as f64;
        let (left, top) = match t.corner {
            TableLocationTypes::TopRight => (t.anchor.x - total_w, t.anchor.y),
            TableLocationTypes::TopLeft => (t.anchor.x, t.anchor.y),
            TableLocationTypes::BottomRight => (t.anchor.x - total_w, t.anchor.y + total_h),
            TableLocationTypes::BottomLeft => (t.anchor.x, t.anchor.y + total_h),
        };
        Ok(Some((
            Point2::new(left, top - total_h),
            Point2::new(left + total_w, top),
        )))
    }

    pub(crate) fn render_tables(
        &self,
        sheet: SheetId,
        p: &Painter<'_>,
        pic: &mut SheetPicture,
    ) -> DrawingResult<()> {
        let g = &self.settings.table_settings.general_table_settings;
        let th = p.text_height();
        let row_h = ROW_PITCH * th;
        let font = p.font();
        let mut out = Vec::new();
        for t in &self.sheet(sheet)?.content.tables {
            let appearance = match t.table_type() {
                TableType::Bend => &g.bend_table,
                TableType::Custom => &g.custom_table,
                TableType::Configuration => &g.configuration_table,
                TableType::Hole => &g.hole_table,
                TableType::Revision => &g.revision_history_table,
                TableType::PartsList => &g.custom_table,
            };
            let stroke = p.stroke(appearance);
            let color = appearance.color;
            let table_layer = match t.table_type() {
                TableType::Bend => layers::BEND_TABLES,
                TableType::Custom => layers::CUSTOM_TABLES,
                TableType::Configuration => layers::CONFIGURATION_TABLES,
                TableType::Hole => layers::HOLE_TABLES,
                TableType::Revision => layers::REVISION_TABLES,
                TableType::PartsList => layers::PARTS_LISTS,
            };
            let (title, mut rows) = self.table_cells(t.id)?;
            let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
            if columns == 0 {
                continue;
            }
            let widths = column_widths(&rows, columns, &font, th);
            let total_w: f64 = widths.iter().sum();
            // Lines in reading order from the anchor: title, header, rows (or reversed).
            let mut lines: Vec<Vec<String>> = Vec::new();
            if let Some(title) = &title {
                lines.push(vec![title.clone()]);
            }
            lines.append(&mut rows);
            if t.direction == TableDirectionTypes::Up {
                lines.reverse();
            }
            let n = lines.len();
            let total_h = row_h * n as f64;
            let (left, top) = match t.corner {
                TableLocationTypes::TopRight => (t.anchor.x - total_w, t.anchor.y),
                TableLocationTypes::TopLeft => (t.anchor.x, t.anchor.y),
                TableLocationTypes::BottomRight => (t.anchor.x - total_w, t.anchor.y + total_h),
                TableLocationTypes::BottomLeft => (t.anchor.x, t.anchor.y + total_h),
            };
            let right = left + total_w;
            for k in 0..=n {
                let y = top - row_h * k as f64;
                out.push(line(Point2::new(left, y), Point2::new(right, y), &stroke));
            }
            for (k, cells) in lines.iter().enumerate() {
                let y0 = top - row_h * k as f64;
                let baseline = y0 - row_h / 2.0 - th / 2.0;
                if cells.len() == 1 && columns > 1 && title.as_ref() == cells.first() {
                    out.push(p.text(
                        Point2::new(left + total_w / 2.0, baseline),
                        th,
                        0.0,
                        cells[0].clone(),
                        color,
                        TextAnchor::Center,
                    ));
                    out.push(line(
                        Point2::new(left, y0),
                        Point2::new(left, y0 - row_h),
                        &stroke,
                    ));
                    out.push(line(
                        Point2::new(right, y0),
                        Point2::new(right, y0 - row_h),
                        &stroke,
                    ));
                    continue;
                }
                let mut x = left;
                out.push(line(
                    Point2::new(x, y0),
                    Point2::new(x, y0 - row_h),
                    &stroke,
                ));
                for (c, w) in widths.iter().enumerate() {
                    if let Some(s) = cells.get(c).filter(|s| !s.is_empty()) {
                        out.push(p.text(
                            Point2::new(x + w / 2.0, baseline),
                            th,
                            0.0,
                            s.clone(),
                            color,
                            TextAnchor::Center,
                        ));
                    }
                    x += w;
                    out.push(line(
                        Point2::new(x, y0),
                        Point2::new(x, y0 - row_h),
                        &stroke,
                    ));
                }
            }
            pic.layer(table_layer).extend(std::mem::take(&mut out));
            // The hole table origin: a small cross on its own layer.
            if let TableKind::Hole { origin, .. } = &t.kind {
                let o = self.to_paper(origin.coordinate());
                let origin_stroke = p.stroke(&g.hole_table_origin);
                let half = Vector2::new(th, 0.0);
                let up = Vector2::new(0.0, th);
                out.push(line(o - half, o + half, &origin_stroke));
                out.push(line(o - up, o + up, &origin_stroke));
                pic.layer(layers::ORIGIN_MARKER)
                    .extend(std::mem::take(&mut out));
            }
        }
        Ok(())
    }
}

/// The width of each column (paper mm): its widest text, at least four text heights, plus
/// the cell padding on both sides.
fn column_widths(rows: &[Vec<String>], columns: usize, font: &str, th: f64) -> Vec<f64> {
    (0..columns)
        .map(|c| {
            rows.iter()
                .filter_map(|r| r.get(c))
                .map(|s| crate::render::text_width_mm(font, false, false, s, th))
                .fold(4.0 * th, f64::max)
                + 2.0 * CELL_PAD_MM
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::enums::{DrawingStandardTypes, DrawingUnitTypes};
    use crate::model::{ModelBend, ModelBody, ModelFlatPattern, StaticModel};

    fn plain() -> (Drawing, SheetId) {
        let d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let s = d.active_sheet();
        (d, s)
    }

    #[test]
    fn a_table_box_hangs_from_its_anchor_corner() {
        let (mut d, s) = plain();
        let mut input = d.create_custom_table_input();
        input.row_count = 2;
        input.column_count = 3;
        let t = d.add_custom_table(s, Some(&input)).unwrap();
        let th = Painter::new(&d).text_height();
        let (lo, hi) = d.table_box_mm(t).unwrap().unwrap();
        // Top-right corner on the anchor; three empty columns of four text heights plus
        // padding; two rows two text heights tall.
        assert_eq!(hi, d.table(t).unwrap().anchor_mm());
        assert!(((hi.x - lo.x) - 3.0 * (4.0 * th + 2.0 * CELL_PAD_MM)).abs() < 1e-9);
        assert!(((hi.y - lo.y) - 2.0 * ROW_PITCH * th).abs() < 1e-9);
        d.place_table_corner(t, TableLocationTypes::BottomLeft, Point2::new(30.0, 20.0))
            .unwrap();
        let (lo2, hi2) = d.table_box_mm(t).unwrap().unwrap();
        assert_eq!(lo2, Point2::new(30.0, 20.0));
        assert!(((hi2.x - lo2.x) - (hi.x - lo.x)).abs() < 1e-9);
    }

    /// Adds a one-cell custom table at `at` (paper mm) and returns its box and record.
    fn custom_at(
        d: &mut Drawing,
        s: SheetId,
        at: Option<Point2>,
        direction: TableDirectionTypes,
    ) -> (
        (Point2, Point2),
        TableLocationTypes,
        TableDirectionTypes,
        Point2,
    ) {
        let mut input = d.create_custom_table_input();
        input.row_count = 1;
        input.column_count = 1;
        input.direction = direction;
        if let Some(p) = at {
            input.placement_point = Some(DrawingPoint::create(d.from_paper(p)));
        }
        let t = d.add_custom_table(s, Some(&input)).unwrap();
        let table = d.table(t).unwrap();
        (
            d.table_box_mm(t).unwrap().unwrap(),
            table.corner(),
            table.direction,
            table.anchor_mm(),
        )
    }

    #[test]
    fn a_table_takes_the_corner_its_insertion_point_calls_for() {
        let (mut d, s) = plain();
        assert_eq!(d.sheet(s).unwrap().paper_mm, (420.0, 297.0));
        let near = |a: Point2, b: Point2| (a.x - b.x).abs() < 1e-6 && (a.y - b.y).abs() < 1e-6;
        let down = TableDirectionTypes::Down;
        let up = TableDirectionTypes::Up;

        let ((lo, hi), corner, dir, _) = custom_at(&mut d, s, Some(Point2::new(50.0, 250.0)), down);
        assert_eq!((corner, dir), (TableLocationTypes::TopLeft, down));
        assert!(near(Point2::new(lo.x, hi.y), Point2::new(50.0, 250.0)));

        let ((lo, hi), corner, dir, _) = custom_at(&mut d, s, Some(Point2::new(400.0, 50.0)), down);
        assert_eq!((corner, dir), (TableLocationTypes::BottomRight, up));
        assert!(near(Point2::new(hi.x, lo.y), Point2::new(400.0, 50.0)));

        let ((lo, _), corner, dir, _) = custom_at(&mut d, s, Some(Point2::new(50.0, 50.0)), down);
        assert_eq!((corner, dir), (TableLocationTypes::BottomLeft, up));
        assert!(near(lo, Point2::new(50.0, 50.0)));

        let ((lo, hi), corner, dir, _) =
            custom_at(&mut d, s, Some(Point2::new(210.0, 148.5)), down);
        assert_eq!((corner, dir), (TableLocationTypes::TopLeft, down));
        assert!(near(Point2::new(lo.x, hi.y), Point2::new(210.0, 148.5)));

        // Up asked for in the upper half: the table stays where Down would put it, the
        // insertion point moves to its bottom corner.
        let ((_, hi_down), ..) = custom_at(&mut d, s, None, down);
        assert!(near(hi_down, Point2::new(410.0, 287.0)));
        let ((lo, hi), corner, dir, anchor) = custom_at(&mut d, s, None, up);
        assert_eq!((corner, dir), (TableLocationTypes::BottomRight, up));
        assert!(near(hi, Point2::new(410.0, 287.0)));
        assert!(near(anchor, Point2::new(410.0, lo.y)));
    }

    #[test]
    fn a_custom_table_needs_at_least_one_row_and_column() {
        let (mut d, s) = plain();
        for (rows, columns) in [(0, 1), (1, 0), (-1, 1), (1, -2)] {
            let mut input = d.create_custom_table_input();
            input.row_count = rows;
            input.column_count = columns;
            let e = d.add_custom_table(s, Some(&input)).unwrap_err();
            assert_eq!(e.code(), crate::error::ErrorCode::BadApiCallError);
        }
        assert_eq!(d.table_count(s, TableType::Custom).unwrap(), 0);
    }

    fn with_view(model: StaticModel) -> (Drawing, SheetId, ViewId) {
        let (mut d, s) = plain();
        d.set_model_reference(model.into_ref(), None);
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(150.0, 150.0)));
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        (d, s, v)
    }

    #[test]
    fn custom_tables_check_counts_and_cells() {
        let (mut d, s) = plain();
        assert!(d.add_custom_table(s, None).is_err());
        let mut input = d.create_custom_table_input();
        assert!(d.add_custom_table(s, Some(&input)).is_err());
        input.row_count = 2;
        assert!(d.add_custom_table(s, Some(&input)).is_err());
        input.column_count = -1;
        assert!(d.add_custom_table(s, Some(&input)).is_err());
        input.column_count = 3;
        let t = d.add_custom_table(s, Some(&input)).unwrap();
        // Default anchor: 10 mm in from the top-right corner of the A3 sheet.
        assert_eq!(d.table(t).unwrap().anchor_mm(), Point2::new(410.0, 287.0));
        assert!(d.set_custom_table_cell(t, 1, 2, "x").unwrap());
        // Past the end: accepted, nothing written; a negative index fails.
        assert!(d.set_custom_table_cell(t, 2, 0, "y").unwrap());
        assert!(d.set_custom_table_cell(t, 0, 3, "y").unwrap());
        assert_eq!(
            d.set_custom_table_cell(t, -1, 0, "y").unwrap_err().code(),
            cw_geom::ErrorCode::BadApiCallError
        );
        assert_eq!(d.custom_table_cell(t, 2, 0), "");
        assert_eq!(d.custom_table_cell(t, 0, 0), "");
        assert_eq!(d.custom_table_cell(t, 1, 2), "x");
        assert_eq!(d.custom_table_cell(t, -1, 2), "");
        assert_eq!(d.table_row_count(t).unwrap(), 2);
        assert_eq!(d.table_column_count(t).unwrap(), 3);
        assert_eq!(d.table_item(s, TableType::Custom, 5).unwrap(), None);
        assert!(d.table_item(s, TableType::Hole, 0).is_err());
        let pic = d.render_sheet(s).unwrap();
        assert!(pic.layers.iter().any(|l| l.name == layers::CUSTOM_TABLES));
    }

    #[test]
    fn bend_tables_need_bends() {
        let body = crate::test_support::block(4.0, 2.0, 0.1);
        let (mut d, s, v) =
            with_view(StaticModel::new("Plate").with_body(ModelBody::new("b", "c", body.clone())));
        let mut input = d.create_bend_table_input();
        input.set_view(Some(v)).unwrap();
        assert!(d.add_bend_table(s, Some(&input)).is_err());
        let flat = ModelFlatPattern {
            body: ModelBody::new("flat", "c", body.clone()),
            bends: vec![ModelBend {
                id: "B1".into(),
                up: true,
                angle: std::f64::consts::FRAC_PI_2,
                radius: 0.1,
            }],
        };
        let (mut d, s, v) = with_view(
            StaticModel::new("Plate")
                .with_body(ModelBody::new("b", "c", body))
                .with_flat_pattern(flat),
        );
        input.set_view(Some(v)).unwrap();
        let t = d.add_bend_table(s, Some(&input)).unwrap();
        let rows = d.bend_table_rows(t).unwrap();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].direction, "UP");
        assert_eq!(rows[0].id, "B1");
        // The base view is not a flat pattern, so it is not recorded.
        assert!(matches!(
            d.table(t).unwrap().kind,
            TableKind::Bend { view: None }
        ));
    }

    #[test]
    fn configuration_tables_need_a_configured_design() {
        let body = crate::test_support::block(1.0, 1.0, 1.0);
        let (mut d, s) = plain();
        let input = d.create_configuration_table_input();
        assert_eq!(input.title(), CONFIGURATION_TABLE_TITLE);
        assert!(d.add_configuration_table(s, Some(&input)).is_err());
        d.set_model_reference(
            StaticModel::new("P")
                .with_configuration("Small", vec![ModelBody::new("b", "c", body.clone())])
                .with_configuration("Large", vec![ModelBody::new("b", "c", body)])
                .into_ref(),
            None,
        );
        let mut input = input;
        input.set_title(None);
        let t = d.add_configuration_table(s, Some(&input)).unwrap();
        assert_eq!(d.table(t).unwrap().anchor_mm(), Point2::ORIGIN);
        assert_eq!(d.table_title(t).unwrap(), CONFIGURATION_TABLE_TITLE);
        assert!(d.set_table_title(t, Some("")).is_err());
        d.set_table_title(t, Some("Sizes")).unwrap();
        assert_eq!(d.table_row_count(t).unwrap(), 2);
    }

    #[test]
    fn hole_tables_list_holes_from_the_origin() {
        let (mut d, s, v) = {
            let cyl = cw_brep::TemporaryBRepManager::get()
                .create_cylinder_or_cone(
                    cw_math::Point3::new(0.0, 0.0, 0.0),
                    1.0,
                    cw_math::Point3::new(0.0, 0.0, 1.0),
                    1.0,
                )
                .unwrap();
            with_view(StaticModel::new("P").with_body(ModelBody::new("b", "c", cyl)))
        };
        // Treat the end-on circle as a hole.
        let circle = {
            let view = d.view_mut(v).unwrap();
            let c = view
                .curves
                .iter_mut()
                .find(|c| matches!(c.geometry, ViewGeometry::Circle { .. }))
                .unwrap();
            c.round = Some((RoundKind::Hole, 1.0));
            CurveRef {
                view: v,
                handle: c.handle,
            }
        };
        let mut input = d.create_hole_table_input();
        assert!(d.add_hole_table(s, Some(&input)).is_err());
        assert!(
            input
                .set_origin_point(Some(DrawingPoint::create(Point2::ORIGIN)))
                .is_err()
        );
        input.set_view(Some(v)).unwrap();
        assert!(d.add_hole_table(s, Some(&input)).is_err());
        let center = d.curve_center_point(circle).unwrap().unwrap();
        input.set_origin_point(Some(center)).unwrap();
        input.set_title(Some(""));
        assert_eq!(input.title(), HOLE_TABLE_TITLE);
        let t = d.add_hole_table(s, Some(&input)).unwrap();
        let holes = d.hole_table_holes(t).unwrap();
        assert_eq!(holes.len(), 1);
        assert_eq!(holes[0].tag, "A1");
        assert!(holes[0].x.abs() < 1e-9 && holes[0].y.abs() < 1e-9);
        assert!((holes[0].diameter - 20.0).abs() < 1e-6);
        assert!(d.table_item(s, TableType::Hole, 0).unwrap().is_some());
    }

    #[test]
    fn revision_tables_hold_rows() {
        let (mut d, s) = plain();
        let mut input = d.create_revision_table_input();
        let mut row = RevisionTableRow::create();
        assert_eq!(row.index(), -1);
        assert!(row.is_visible && row.is_revision_row());
        row.rev = "A".into();
        row.description = "First issue".into();
        assert!(
            input
                .set_revision_table_rows(&[Some(row.clone()), None])
                .is_err()
        );
        input.set_revision_table_rows(&[Some(row.clone())]).unwrap();
        input.do_auto_populate_sheet = true;
        let t = d.add_revision_table(s, Some(&input)).unwrap();
        assert!(d.add_revision_table(s, Some(&input)).is_err());
        assert_eq!(d.revision_table(s).unwrap(), Some(t));
        row.rev = "B".into();
        d.add_revision(t, Some(&row)).unwrap();
        let rows = d.revision_table_rows(t).unwrap();
        assert_eq!(
            rows.iter().map(RevisionTableRow::index).collect::<Vec<_>>(),
            [0, 1]
        );
        assert!(d.delete_revision_row(t, -1).is_err());
        assert!(d.delete_revision_row(t, 9).is_err());
        let mut update = RevisionTableRow::create();
        assert!(d.update_revision_row(t, 0, Some(&update)).is_err());
        update.rev = "A1".into();
        d.update_revision_row(t, 0, Some(&update)).unwrap();
        let rows = d.revision_table_rows(t).unwrap();
        assert_eq!(rows[0].rev, "A1");
        assert_eq!(rows[0].description, "First issue");
        assert!(d.set_revision_visibility(t, 7, false).is_err());
        d.set_revision_visibility(t, 1, false).unwrap();
        let (_, cells) = d.table_cells(t).unwrap();
        assert_eq!(cells.len(), 2);
        assert_eq!(cells[1][5], "1");
        d.delete_revision_row(t, 0).unwrap();
        assert_eq!(d.table_row_count(t).unwrap(), 1);
        // Copies of the sheet get their own table.
        let copy = d.copy_sheet(s, "", false).unwrap();
        let t2 = d.revision_table(copy).unwrap().unwrap();
        assert_ne!(t, t2);
    }

    #[test]
    fn a_revision_row_index_is_its_position() {
        let (mut d, s) = plain();
        let t = d
            .add_revision_table(s, Some(&d.create_revision_table_input()))
            .unwrap();
        for rev in ["A", "B", "C"] {
            let mut row = RevisionTableRow::create();
            row.rev = rev.into();
            d.add_revision(t, Some(&row)).unwrap();
        }
        d.delete_revision_row(t, 1).unwrap();
        let rows = d.revision_table_rows(t).unwrap();
        assert_eq!(
            rows.iter()
                .map(|r| (r.rev.as_str(), r.index()))
                .collect::<Vec<_>>(),
            [("A", 0), ("C", 1)]
        );
        assert!(d.delete_revision_row(t, 2).is_err());
    }

    #[test]
    fn parts_lists_ignore_the_omission_settings() {
        use crate::model::ModelComponent;
        let comp = |name: &str, level: u32, visible: bool| ModelComponent {
            name: name.into(),
            quantity: 2,
            level,
            visible,
            ..ModelComponent::default()
        };
        let (mut d, s) = plain();
        d.set_model_reference(
            StaticModel::new("Asm")
                .with_component(comp("Plate", 1, true))
                .with_component(comp("Hex Bolt M6", 1, true))
                .with_component(comp("Pin", 1, true))
                .with_component(comp("Cover", 1, false))
                .with_component(comp("Inner", 2, true))
                .into_ref(),
            None,
        );
        // Bolts match the default omit keywords and still get their row.
        let t = d
            .add_parts_list(s, TableLocationTypes::TopLeft, false, false)
            .unwrap();
        let names: Vec<String> = d
            .parts_list_rows(t)
            .unwrap()
            .into_iter()
            .map(|r| r[2].clone())
            .collect();
        assert_eq!(names, ["Plate", "Hex Bolt M6", "Pin", "Cover"]);
        assert_eq!(d.parts_list_rows(t).unwrap()[1][1], "2");
        let t = d
            .add_parts_list(s, TableLocationTypes::BottomRight, true, true)
            .unwrap();
        let names: Vec<String> = d
            .parts_list_rows(t)
            .unwrap()
            .into_iter()
            .map(|r| r[2].clone())
            .collect();
        assert_eq!(names, ["Plate", "Hex Bolt M6", "Pin", "Inner"]);
        assert_eq!(d.table(t).unwrap().anchor_mm(), Point2::new(410.0, 10.0));
        let pic = d.render_sheet(s).unwrap();
        // Every table line stays on the paper.
        for p in pic
            .layers
            .iter()
            .filter(|l| l.name == layers::PARTS_LISTS)
            .flat_map(|l| &l.primitives)
        {
            if let crate::render::Primitive::Shape { geometry, .. } = p {
                let (lo, hi) = geometry.extent().unwrap();
                assert!(lo.x >= 0.0 && lo.y >= 0.0 && hi.x <= 420.0 && hi.y <= 297.0);
            }
        }
    }
}
