//! §8 Electronics MCP tool and resources.
//!
//! The tool `MCP.ElectronicsRead` reads the rows of one entity class of the open
//! electronics document. The classes and their properties are the catalog of
//! [`crate::electronics_catalog`]; the rows come from an [`ElectronicsBackend`], whose
//! real implementation [`DocumentBackend`] reads a `cw-electronics` schematic, board or
//! linked design.
//!
//! Input:
//!
//! ```text
//! { "entity_type": "electronics.<Class>",
//!   "object": { "fields": [...], "filters": [{"property", "op", "value"}, ...],
//!               "pagination": {"limit", "offset"} } }
//! ```
//!
//! Result, in this key order: `items` (one object per row, keyed by property name),
//! `pagination` (`hasMore`, and `nextOffset` only when `hasMore`), `coordinate_unit`.
//!
//! Coordinates are held in internal units of 1/320000 mm and reported, and filtered,
//! in the document's grid unit (the Grid row's `grid_unit_dist`).

use std::collections::HashMap;

use cw_electronics::board::Board;
use cw_electronics::document::EcadDesign;
use cw_electronics::layers::{Classes, Error as EcadFinding, Grid, Layers};
use cw_electronics::net::SegmentOwner;
use cw_electronics::schematic::Schematic;
use serde_json::{Map, Value, json};

use crate::electronics_catalog::{self as catalog, EntityClass, Kind, Prop};
use crate::registry;

/// The tool text command (§8.1).
pub const TOOL_ELECTRONICS_READ: &str = "MCP.ElectronicsRead";
/// The shared discovery resource command (§8.1).
pub const RESOURCE_ENTITY_TYPES: &str = "MCP.ElectronicsEntityTypes";
/// The per-class schema resource command prefix; the class name follows (§8.1).
pub const RESOURCE_SCHEMA: &str = "MCP.ElectronicsSchema";
/// The discovery resource URI (§8.1).
pub const ENTITY_TYPES_URI: &str = "resource://mcp.electronics_entity_types";
/// The MIME type both resource kinds carry (§8.1).
pub const RESOURCE_MIME: &str = "application/json";
/// The required `entity_type` prefix (§8.2).
pub const ENTITY_PREFIX: &str = "electronics.";
/// The default pagination limit (§8.2).
pub const DEFAULT_LIMIT: i64 = 100;
/// The limit above which the tool errors (§8.2).
pub const LIMIT_MAX: i64 = 1000;
/// The `unit` value of a property in the document grid unit (§8.2).
pub const GRID_UNIT_MARKER: &str = "document_grid_unit";

/// The document's grid unit (§8.4).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GridUnit {
    /// Microns (code 0).
    Mic,
    /// Millimetres (code 1).
    Mm,
    /// Mils (code 2).
    Mil,
    /// Inches (code 3).
    Inch,
}

impl GridUnit {
    /// The unit of a `grid_unit_dist` code; any other code is millimetres.
    #[must_use]
    pub const fn from_code(code: Option<i32>) -> Self {
        match code {
            Some(0) => Self::Mic,
            Some(2) => Self::Mil,
            Some(3) => Self::Inch,
            _ => Self::Mm,
        }
    }

    /// The wire string (§8.4).
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Mic => "mic",
            Self::Mm => "mm",
            Self::Mil => "mil",
            Self::Inch => "inch",
        }
    }

    /// Internal units to this unit.
    #[must_use]
    pub const fn from_internal(self) -> f64 {
        match self {
            Self::Mic => 0.003125,
            Self::Mm => 3.125e-6,
            Self::Mil => 1.0 / 8128.0,
            Self::Inch => 1.0 / 8_128_000.0,
        }
    }

    /// This unit to internal units.
    #[must_use]
    pub const fn to_internal(self) -> f64 {
        match self {
            Self::Mic => 320.0,
            Self::Mm => 320_000.0,
            Self::Mil => 8128.0,
            Self::Inch => 8_128_000.0,
        }
    }
}

/// A filter operator (§8.2).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FilterOp {
    /// `eq`.
    Eq,
    /// `lt`.
    Lt,
    /// `gt`.
    Gt,
}

impl FilterOp {
    /// Parses the operator wire string.
    #[must_use]
    pub fn from_wire(wire: &str) -> Option<Self> {
        match wire {
            "eq" => Some(Self::Eq),
            "lt" => Some(Self::Lt),
            "gt" => Some(Self::Gt),
            _ => None,
        }
    }
}

/// One cell of a row, in internal units.
#[derive(Clone, Debug, PartialEq)]
pub enum Cell {
    /// An integer.
    Int(i64),
    /// A number.
    Num(f64),
    /// A string.
    Str(String),
    /// A boolean.
    Bool(bool),
}

impl Cell {
    /// The value a property holds when the document does not set it.
    #[must_use]
    pub fn default_for(kind: Kind) -> Self {
        match kind {
            Kind::Int => Self::Int(0),
            Kind::Num => Self::Num(0.0),
            Kind::Str => Self::Str(String::new()),
            Kind::Bool => Self::Bool(false),
        }
    }

    fn as_f64(&self) -> f64 {
        match self {
            Self::Int(v) => *v as f64,
            Self::Num(v) => *v,
            Self::Bool(v) => f64::from(u8::from(*v)),
            Self::Str(_) => 0.0,
        }
    }
}

/// One row: the cells the document sets, by property name. Properties left out take
/// [`Cell::default_for`] their kind.
pub type Row = HashMap<&'static str, Cell>;

/// One validated filter, its value in internal units.
#[derive(Clone, Debug, PartialEq)]
pub struct Filter {
    /// The property.
    pub prop: &'static Prop,
    /// The operator.
    pub op: FilterOp,
    /// The value to compare against.
    pub value: Cell,
}

/// The back-end failures (§8.3).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BackendFailure {
    /// The query object could not be created.
    QueryObject,
    /// The property query could not be created.
    PropertyQuery,
    /// The query failed when run.
    QueryRun,
}

/// The tool errors (§8.3), in our own words.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ElectronicsError {
    /// Wrong number of text-command parameters.
    WrongParameterCount(usize),
    /// The parameter is not valid JSON.
    NotValidJson,
    /// `entity_type` is missing.
    MissingEntityType,
    /// No electronics document is open.
    NoActiveDocument,
    /// `entity_type` lacks the `electronics.` prefix.
    MissingPrefix,
    /// Unknown class; carries the valid entity types.
    UnknownEntityType(Vec<String>),
    /// Unknown property in `fields`; carries the name and the class.
    UnknownField(String, String),
    /// A filter lacks `property`, `op` or `value`.
    MalformedFilter,
    /// Unknown property in a filter; carries the name and the filterable properties.
    UnknownFilterProperty(String, Vec<String>),
    /// The property is not filterable.
    NotFilterable(String),
    /// The operator is not `eq`, `lt` or `gt`.
    UnknownOperator(String),
    /// `lt`/`gt` on a property that is not an integer or a number.
    RangeOnNonNumeric(String),
    /// `lt`/`gt` on a property without range filtering.
    RangeUnsupported(String),
    /// A boolean value that is not true, false, 0 or 1.
    BadBoolean(String),
    /// Limit above 1000.
    LimitTooLarge(i64),
    /// Negative offset.
    NegativeOffset(i64),
    /// A back-end failure.
    Backend(BackendFailure),
}

impl ElectronicsError {
    /// The error text the tool returns.
    #[must_use]
    pub fn message(&self) -> String {
        match self {
            Self::WrongParameterCount(count) => {
                format!("ElectronicsRead takes exactly one JSON parameter, got {count}")
            }
            Self::NotValidJson => "parameter not valid JSON".to_owned(),
            Self::MissingEntityType => "missing entity_type".to_owned(),
            Self::NoActiveDocument => "no electronics document is open".to_owned(),
            Self::MissingPrefix => format!("entity_type must start with {ENTITY_PREFIX}"),
            Self::UnknownEntityType(types) => {
                format!("unknown entity type; valid types: {}", types.join(", "))
            }
            Self::UnknownField(name, class) => {
                format!("unknown property {name}; see resource://mcp.electronics_schema_{class}")
            }
            Self::MalformedFilter => "each filter needs property, op and value".to_owned(),
            Self::UnknownFilterProperty(name, filterable) => format!(
                "unknown property {name}; filterable properties: {}",
                filterable.join(", ")
            ),
            Self::NotFilterable(name) => format!("property {name} is not filterable"),
            Self::UnknownOperator(op) => format!("unknown operator {op}; use eq, lt or gt"),
            Self::RangeOnNonNumeric(name) => {
                format!("lt and gt need an integer or number property; {name} is not")
            }
            Self::RangeUnsupported(name) => {
                format!("property {name} does not support lt or gt")
            }
            Self::BadBoolean(name) => {
                format!("property {name} takes true, false, 0 or 1")
            }
            Self::LimitTooLarge(limit) => format!("limit {limit} is above {LIMIT_MAX}"),
            Self::NegativeOffset(offset) => format!("offset {offset} is negative"),
            Self::Backend(BackendFailure::QueryObject) => {
                "the query object could not be created".to_owned()
            }
            Self::Backend(BackendFailure::PropertyQuery) => {
                "the property query could not be created".to_owned()
            }
            Self::Backend(BackendFailure::QueryRun) => "the query failed when run".to_owned(),
        }
    }
}

/// The open electronics document as the tool reads it.
pub trait ElectronicsBackend {
    /// The Grid's `grid_unit_dist` code, when the document has a grid.
    fn grid_unit_dist(&self) -> Option<i32>;

    /// Every row of a class, in the document's order. A class the document does not
    /// hold gives no rows.
    ///
    /// # Errors
    /// A back-end failure.
    fn rows(&self, class: &EntityClass) -> Result<Vec<Row>, BackendFailure>;
}

/// Every `electronics.<Class>` value, in catalog order.
#[must_use]
pub fn entity_types() -> Vec<String> {
    catalog::CLASSES
        .iter()
        .map(|class| format!("{ENTITY_PREFIX}{}", class.name))
        .collect()
}

type Object<'a> = Option<&'a Map<String, Value>>;

/// Checks the requested fields (§8.3 step 7): only a present, non-empty array is
/// checked; the first unknown name, in array order, is the error. An empty result
/// means every property.
fn parse_fields(
    object: Object<'_>,
    class: &'static EntityClass,
) -> Result<Vec<&'static Prop>, ElectronicsError> {
    let Some(entries) = object
        .and_then(|o| o.get("fields"))
        .and_then(Value::as_array)
    else {
        return Ok(Vec::new());
    };
    let mut fields = Vec::with_capacity(entries.len());
    for entry in entries {
        let name = entry
            .as_str()
            .map_or_else(|| entry.to_string(), str::to_owned);
        let prop = class
            .prop(&name)
            .ok_or_else(|| ElectronicsError::UnknownField(name, class.name.to_owned()))?;
        fields.push(prop);
    }
    Ok(fields)
}

/// Reads a filter value into internal units (§8.4): a document-unit integer is read
/// as a double, scaled and truncated toward zero; a document-unit number is scaled; an
/// integer that cannot be read as one is 0.
fn filter_value(
    prop: &'static Prop,
    value: &Value,
    unit: GridUnit,
) -> Result<Cell, ElectronicsError> {
    let scale = if prop.flag.grid_unit() {
        unit.to_internal()
    } else {
        1.0
    };
    Ok(match prop.kind {
        Kind::Bool => match value {
            Value::Bool(flag) => Cell::Bool(*flag),
            Value::Number(n) if n.as_i64() == Some(0) => Cell::Bool(false),
            Value::Number(n) if n.as_i64() == Some(1) => Cell::Bool(true),
            _ => return Err(ElectronicsError::BadBoolean(prop.name.to_owned())),
        },
        Kind::Int if prop.flag.grid_unit() => {
            Cell::Int((value.as_f64().unwrap_or(0.0) * scale).trunc() as i64)
        }
        Kind::Int => Cell::Int(value.as_i64().unwrap_or(0)),
        Kind::Num => Cell::Num(value.as_f64().unwrap_or(0.0) * scale),
        Kind::Str => Cell::Str(
            value
                .as_str()
                .map_or_else(|| value.to_string(), str::to_owned),
        ),
    })
}

/// Checks the filters (§8.3 step 9) in array order; the first failing filter is the
/// error. Within one filter: the three keys, the property, its filterability, the
/// operator, the numeric type for `lt`/`gt`, range support, then the boolean value.
fn parse_filters(
    object: Object<'_>,
    class: &'static EntityClass,
    unit: GridUnit,
) -> Result<Vec<Filter>, ElectronicsError> {
    let Some(entries) = object
        .and_then(|o| o.get("filters"))
        .and_then(Value::as_array)
    else {
        return Ok(Vec::new());
    };
    let mut filters = Vec::with_capacity(entries.len());
    for entry in entries {
        let get = |key: &str| entry.as_object().and_then(|o| o.get(key));
        let (Some(property), Some(op), Some(value)) = (get("property"), get("op"), get("value"))
        else {
            return Err(ElectronicsError::MalformedFilter);
        };
        let name = property
            .as_str()
            .map_or_else(|| property.to_string(), str::to_owned);
        let prop = class.prop(&name).ok_or_else(|| {
            ElectronicsError::UnknownFilterProperty(
                name.clone(),
                class
                    .props
                    .iter()
                    .filter(|p| p.flag.filterable())
                    .map(|p| p.name.to_owned())
                    .collect(),
            )
        })?;
        if !prop.flag.filterable() {
            return Err(ElectronicsError::NotFilterable(name));
        }
        let op_text = op.as_str().map_or_else(|| op.to_string(), str::to_owned);
        let op = FilterOp::from_wire(&op_text).ok_or(ElectronicsError::UnknownOperator(op_text))?;
        if op != FilterOp::Eq {
            if !matches!(prop.kind, Kind::Int | Kind::Num) {
                return Err(ElectronicsError::RangeOnNonNumeric(name));
            }
            if !prop.flag.range() {
                return Err(ElectronicsError::RangeUnsupported(name));
            }
        }
        filters.push(Filter {
            prop,
            op,
            value: filter_value(prop, value, unit)?,
        });
    }
    Ok(filters)
}

/// Reads the pagination (§8.3 step 10): both values first (defaults 100 and 0); a
/// limit below 1 becomes 1, a limit above 1000 is an error, then a negative offset is
/// an error.
fn parse_pagination(object: Object<'_>) -> Result<(i64, i64), ElectronicsError> {
    let page = object
        .and_then(|o| o.get("pagination"))
        .and_then(Value::as_object);
    let read = |key: &str, default: i64| {
        page.and_then(|p| p.get(key))
            .and_then(Value::as_i64)
            .unwrap_or(default)
    };
    let limit = read("limit", DEFAULT_LIMIT).max(1);
    let offset = read("offset", 0);
    if limit > LIMIT_MAX {
        return Err(ElectronicsError::LimitTooLarge(limit));
    }
    if offset < 0 {
        return Err(ElectronicsError::NegativeOffset(offset));
    }
    Ok((limit, offset))
}

fn cell_of<'a>(row: &'a Row, prop: &Prop) -> std::borrow::Cow<'a, Cell> {
    row.get(prop.name).map_or_else(
        || std::borrow::Cow::Owned(Cell::default_for(prop.kind)),
        std::borrow::Cow::Borrowed,
    )
}

fn matches(row: &Row, filter: &Filter) -> bool {
    let cell = cell_of(row, filter.prop);
    match filter.op {
        FilterOp::Eq => match (cell.as_ref(), &filter.value) {
            (Cell::Str(a), Cell::Str(b)) => a == b,
            (Cell::Bool(a), Cell::Bool(b)) => a == b,
            (a, b) => a.as_f64() == b.as_f64(),
        },
        FilterOp::Lt => cell.as_f64() < filter.value.as_f64(),
        FilterOp::Gt => cell.as_f64() > filter.value.as_f64(),
    }
}

fn output(cell: &Cell, prop: &Prop, unit: GridUnit) -> Value {
    let scale = unit.from_internal();
    match cell {
        Cell::Int(v) if prop.flag.grid_unit() => json!(*v as f64 * scale),
        Cell::Int(v) => json!(v),
        Cell::Num(v) if prop.flag.grid_unit() => json!(v * scale),
        Cell::Num(v) => json!(v),
        Cell::Str(v) => json!(v),
        Cell::Bool(v) => json!(v),
    }
}

/// One tool call: the error, if any, as `{"error": text}`.
pub fn run_tool(input: &Value, backend: Option<&dyn ElectronicsBackend>) -> Value {
    query_tool(input, backend).unwrap_or_else(|error| json!({"error": error.message()}))
}

/// One tool call (§8.2–§8.4), checks in the order of §8.3. `backend` is the open
/// electronics document, `None` when there is none.
///
/// # Errors
/// The first failed check.
pub fn query_tool(
    input: &Value,
    backend: Option<&dyn ElectronicsBackend>,
) -> Result<Value, ElectronicsError> {
    let object = input.as_object();
    let entity_type = object
        .and_then(|o| o.get("entity_type"))
        .and_then(Value::as_str)
        .ok_or(ElectronicsError::MissingEntityType)?;
    let backend = backend.ok_or(ElectronicsError::NoActiveDocument)?;
    let name = entity_type
        .strip_prefix(ENTITY_PREFIX)
        .ok_or(ElectronicsError::MissingPrefix)?;
    let class =
        catalog::class(name).ok_or_else(|| ElectronicsError::UnknownEntityType(entity_types()))?;
    let object = object
        .and_then(|o| o.get("object"))
        .and_then(Value::as_object);
    let unit = GridUnit::from_code(backend.grid_unit_dist());
    let fields = parse_fields(object, class)?;
    let filters = parse_filters(object, class, unit)?;
    let (limit, offset) = parse_pagination(object)?;
    let rows = backend.rows(class).map_err(ElectronicsError::Backend)?;
    let columns: Vec<&Prop> = if fields.is_empty() {
        class.props.iter().collect()
    } else {
        fields
    };
    let items: Vec<Value> = rows
        .iter()
        .filter(|row| filters.iter().all(|f| matches(row, f)))
        .skip(usize::try_from(offset).unwrap_or(usize::MAX))
        .take(usize::try_from(limit).unwrap_or(usize::MAX))
        .map(|row| {
            let mut item = Map::new();
            for prop in &columns {
                item.insert(
                    prop.name.to_owned(),
                    output(&cell_of(row, prop), prop, unit),
                );
            }
            Value::Object(item)
        })
        .collect();
    let returned = items.len() as i64;
    let has_more = returned == limit;
    let mut pagination = Map::new();
    pagination.insert("hasMore".to_owned(), json!(has_more));
    if has_more {
        pagination.insert("nextOffset".to_owned(), json!(offset + returned));
    }
    let mut result = Map::new();
    result.insert("items".to_owned(), Value::Array(items));
    result.insert("pagination".to_owned(), Value::Object(pagination));
    result.insert("coordinate_unit".to_owned(), json!(unit.as_str()));
    Ok(Value::Object(result))
}

/// The discovery resource payload (§8.1): one `{name, description}` per class.
#[must_use]
pub fn entity_types_resource() -> Value {
    let types: Vec<Value> = catalog::CLASSES
        .iter()
        .map(|class| {
            json!({
                "name": format!("{ENTITY_PREFIX}{}", class.name),
                "description": class.description,
            })
        })
        .collect();
    json!({ "entity_types": types })
}

/// The schema resource payload of one class (§8.1).
#[must_use]
pub fn schema_resource(class: &EntityClass) -> Value {
    let properties: Vec<Value> = class
        .props
        .iter()
        .map(|prop| {
            json!({
                "name": prop.name,
                "type": prop.kind.as_str(),
                "unit": if prop.flag.grid_unit() { GRID_UNIT_MARKER } else { "" },
                "description": prop.description,
                "filterable": prop.flag.filterable(),
                "operators": prop.flag.operators(),
            })
        })
        .collect();
    json!({
        "entity_type": format!("{ENTITY_PREFIX}{}", class.name),
        "properties": properties,
        "read": {
            "fields": "A list of property names to return; leave it out for every property.",
            "filters": "A list of {property, op, value} objects; each property's operators list the ops it takes.",
            "pagination": format!("limit (at most {LIMIT_MAX}) and offset."),
            "coordinate_unit": "Properties in the document grid unit are reported and filtered in the document's active grid unit (mm, mil, inch or mic); the response names it.",
        },
    })
}

fn schema_command(class: &EntityClass) -> String {
    format!("{RESOURCE_SCHEMA}{}", class.name)
}

/// The resource list (§8.1): the discovery resource, then one schema resource per
/// class, named by [`registry::mcp_resource_names`].
#[must_use]
pub fn resource_list(_backend: &dyn ElectronicsBackend) -> Vec<Value> {
    let entry = |command: &str, description: String| {
        let (uri, name) = registry::mcp_resource_names(command);
        json!({
            "uri": uri,
            "name": name,
            "description": description,
            "mimeType": RESOURCE_MIME,
        })
    };
    let mut resources = vec![entry(
        RESOURCE_ENTITY_TYPES,
        "Every electronics entity type the read tool accepts.".to_owned(),
    )];
    for class in catalog::CLASSES {
        resources.push(entry(
            &schema_command(class),
            format!("{ENTITY_PREFIX}{}: its queryable properties.", class.name),
        ));
    }
    resources
}

/// The payload of one resource URI as JSON text (§8.1).
#[must_use]
pub fn read_resource(uri: &str, _backend: &dyn ElectronicsBackend) -> Option<String> {
    if uri == ENTITY_TYPES_URI {
        return Some(entity_types_resource().to_string());
    }
    catalog::CLASSES
        .iter()
        .find(|class| registry::mcp_resource_names(&schema_command(class)).0 == uri)
        .map(|class| schema_resource(class).to_string())
}

// ------------------------------------------------------------- the document --

/// The open electronics document.
#[derive(Clone, Debug)]
pub enum ElectronicsDocument {
    /// A schematic.
    Schematic(Box<Schematic>),
    /// A board.
    Board(Box<Board>),
    /// A schematic and its board, kept in step.
    Design(Box<EcadDesign>),
}

/// The back end over a `cw-electronics` document.
#[derive(Clone, Debug)]
pub struct DocumentBackend {
    document: ElectronicsDocument,
}

impl DocumentBackend {
    /// A back end over this document.
    #[must_use]
    pub const fn new(document: ElectronicsDocument) -> Self {
        Self { document }
    }

    fn schematic(&self) -> Option<&Schematic> {
        match &self.document {
            ElectronicsDocument::Schematic(s) => Some(s),
            ElectronicsDocument::Design(d) => Some(d.schematic()),
            ElectronicsDocument::Board(_) => None,
        }
    }

    fn board(&self) -> Option<&Board> {
        match &self.document {
            ElectronicsDocument::Board(b) => Some(b),
            ElectronicsDocument::Design(d) => Some(d.board()),
            ElectronicsDocument::Schematic(_) => None,
        }
    }

    /// The layers, classes and findings of the document the tool reads first: the
    /// board of a board document, otherwise the schematic.
    fn drawing(&self) -> (&Layers, &Classes, &[EcadFinding]) {
        match &self.document {
            ElectronicsDocument::Board(b) => (b.layers(), b.classes(), b.errors()),
            ElectronicsDocument::Schematic(s) => (s.layers(), s.classes(), s.errors()),
            ElectronicsDocument::Design(d) => {
                let s = d.schematic();
                (s.layers(), s.classes(), s.errors())
            }
        }
    }

    /// The document's grid: a schematic or a board carries one; a linked design is a
    /// schematic and a board in step and has no grid of its own.
    fn document_grid(&self) -> Option<&Grid> {
        match &self.document {
            ElectronicsDocument::Schematic(s) => Some(s.grid()),
            ElectronicsDocument::Board(b) => Some(b.grid()),
            ElectronicsDocument::Design(_) => None,
        }
    }
}

fn id(value: u64) -> Cell {
    Cell::Int(i64::try_from(value).unwrap_or(i64::MAX))
}

fn int(value: impl Into<i64>) -> Cell {
    Cell::Int(value.into())
}

fn text(value: impl Into<String>) -> Cell {
    Cell::Str(value.into())
}

fn row<const N: usize>(cells: [(&'static str, Cell); N]) -> Row {
    cells.into_iter().collect()
}

fn usize_cell(value: usize) -> Cell {
    Cell::Int(i64::try_from(value).unwrap_or(i64::MAX))
}

/// The first line of a description.
fn headline(description: &str) -> String {
    description.lines().next().unwrap_or_default().to_owned()
}

impl ElectronicsBackend for DocumentBackend {
    fn grid_unit_dist(&self) -> Option<i32> {
        self.document_grid().map(|grid| grid.unitdist().value())
    }

    #[allow(clippy::too_many_lines)]
    fn rows(&self, class: &EntityClass) -> Result<Vec<Row>, BackendFailure> {
        let (layers, classes, findings) = self.drawing();
        let sch = self.schematic();
        let board = self.board();
        let rows: Vec<Row> = match class.name {
            "Grid" => self
                .document_grid()
                .map(|grid| {
                    vec![row([
                        ("grid_on", Cell::Bool(grid.on())),
                        (
                            "grid_distance",
                            Cell::Num(
                                grid.distance()
                                    * GridUnit::from_code(Some(grid.unitdist().value()))
                                        .to_internal(),
                            ),
                        ),
                        ("grid_unit", int(grid.unit().value())),
                        ("grid_unit_dist", int(grid.unitdist().value())),
                        ("grid_dots", Cell::Bool(grid.dots())),
                        ("grid_multiple", int(grid.multiple())),
                    ])]
                })
                .unwrap_or_default(),
            "Layer" => {
                let used = layer_use(sch, board);
                layers
                    .iter()
                    .map(|layer| {
                        row([
                            ("name", text(layer.name())),
                            ("number", usize_cell(layer.number())),
                            ("color", text(layer.color())),
                            ("fill", int(layer.fill().value())),
                            ("visible", Cell::Bool(layer.visible())),
                            ("used", Cell::Bool(used.contains(&layer.number()))),
                            ("code", text(layer.code())),
                            ("locked", Cell::Bool(layer.locked())),
                        ])
                    })
                    .collect()
            }
            "NetClass" => (0..classes.count())
                .filter_map(|i| classes.item(i))
                .map(|c| {
                    row([
                        ("name", text(c.name())),
                        ("number", usize_cell(c.number())),
                        ("width", int(c.width())),
                        ("drill", int(c.drill())),
                        ("clearance", int(c.clearance())),
                    ])
                })
                .collect(),
            "Error" => findings
                .iter()
                .map(|e| {
                    let mut r = row([
                        ("object_id", usize_cell(e.id)),
                        ("description", text(e.description.clone())),
                        ("sheet", int(e.sheet)),
                        ("x", int(e.x)),
                        ("y", int(e.y)),
                        ("layer", int(e.layer)),
                        ("code", int(i64::from(e.code))),
                        ("module_name", text(e.module_name.clone())),
                        ("signature", text(e.signature.clone())),
                        ("state", int(e.state.value())),
                        ("type", int(e.error_type.value())),
                    ]);
                    for (key, value) in ["s1", "s2", "s3", "s4", "s5", "s6"].iter().zip(&e.params) {
                        r.insert(key, text(value.clone()));
                    }
                    r
                })
                .collect(),
            "Schematic" => sch
                .map(|s| {
                    vec![row([
                        ("name", text(s.name())),
                        ("description", text(s.description())),
                        ("headline", text(s.headline())),
                        ("checked", Cell::Bool(s.checked())),
                        ("xrefLabel", text(s.xref_label())),
                        ("xrefPart", text(s.xref_part())),
                        ("alwaysVectorFont", int(s.always_vector_font())),
                        ("verticalText", int(s.vertical_text().value())),
                    ])]
                })
                .unwrap_or_default(),
            "Board" => board
                .map(|b| {
                    vec![row([
                        ("name", text(b.name())),
                        ("description", text(b.description())),
                        ("headline", text(b.headline())),
                        ("checked", Cell::Bool(b.checked())),
                    ])]
                })
                .unwrap_or_default(),
            "Element" => board
                .map(|b| {
                    b.elements()
                        .iter()
                        .map(|e| {
                            let cell = b
                                .element_cell(e.id())
                                .unwrap_or_else(|| ("?".to_owned(), "?".to_owned()));
                            row([
                                ("object_id", id(e.id().value())),
                                ("name", text(e.name())),
                                ("value", text(e.value())),
                                ("x", int(e.x())),
                                ("y", int(e.y())),
                                ("angle", Cell::Num(e.angle())),
                                ("mirror", Cell::Bool(e.mirror())),
                                ("spin", Cell::Bool(e.spin())),
                                ("smashed", Cell::Bool(e.smashed())),
                                ("populate", Cell::Bool(e.populate())),
                                ("locked", Cell::Bool(e.locked())),
                                ("editable", Cell::Bool(b.element_editable(e.id()))),
                                ("column", text(cell.0)),
                                ("row", text(cell.1)),
                            ])
                        })
                        .collect()
                })
                .unwrap_or_default(),
            "Wire" => {
                let mut rows = Vec::new();
                if let Some(s) = sch {
                    rows.extend(schematic_wires(s));
                }
                if let Some(b) = board {
                    for w in b.wires() {
                        let (start, end) = (w.start(), w.end());
                        rows.push(row([
                            ("object_id", id(w.id().value())),
                            ("x1", int(start.x())),
                            ("y1", int(start.y())),
                            ("x2", int(end.x())),
                            ("y2", int(end.y())),
                            ("curve", Cell::Num(w.curve())),
                            ("layer", usize_cell(w.layer())),
                            ("width", int(w.width())),
                            (
                                "length",
                                int(distance(start.x(), start.y(), end.x(), end.y())),
                            ),
                            ("editable", Cell::Bool(!layers.is_locked(w.layer()))),
                            ("start_point_x", int(start.x())),
                            ("start_point_y", int(start.y())),
                            ("end_point_x", int(end.x())),
                            ("end_point_y", int(end.y())),
                        ]));
                    }
                }
                rows
            }
            "VariantDef" => {
                if let Some(s) = sch {
                    let mut defs: Vec<_> = s.variant_defs(None);
                    for m in s.modules() {
                        defs.extend(s.variant_defs(Some(m.id())));
                    }
                    defs.iter()
                        .map(|d| {
                            row([
                                ("object_id", id(d.id().value())),
                                ("name", text(d.name())),
                                ("module_object_id", id(d.owner().map_or(0, |m| m.value()))),
                                (
                                    "active",
                                    Cell::Bool(d.owner().is_none() && s.variant_def_active(d.id())),
                                ),
                            ])
                        })
                        .collect()
                } else {
                    board
                        .map(|b| {
                            b.variant_defs()
                                .iter()
                                .map(|d| {
                                    row([
                                        ("object_id", id(d.id.value())),
                                        ("name", text(d.name.clone())),
                                        ("active", Cell::Bool(d.active)),
                                    ])
                                })
                                .collect()
                        })
                        .unwrap_or_default()
                }
            }
            _ => sch
                .map(|s| schematic_rows(s, class.name))
                .unwrap_or_default(),
        };
        Ok(rows)
    }
}

fn distance(x1: i32, y1: i32, x2: i32, y2: i32) -> i64 {
    let dx = f64::from(x2) - f64::from(x1);
    let dy = f64::from(y2) - f64::from(y1);
    dx.hypot(dy).round() as i64
}

/// The layer numbers that hold objects.
fn layer_use(sch: Option<&Schematic>, board: Option<&Board>) -> Vec<usize> {
    let mut used = Vec::new();
    if let Some(b) = board {
        used.extend(b.wires().iter().map(|w| w.layer()));
        used.extend(b.elements().iter().map(|e| e.copper_layer()));
    }
    if let Some(s) = sch {
        used.extend(s.labels().iter().map(|l| l.layer()));
        if !s.nets().is_empty() {
            used.push(NETS_LAYER);
        }
        if !s.busses().is_empty() {
            used.push(BUSSES_LAYER);
        }
    }
    used
}

/// The schematic layer net wires are drawn on.
const NETS_LAYER: usize = 91;
/// The schematic layer bus wires are drawn on.
const BUSSES_LAYER: usize = 92;

/// Every segment of the schematic: the nets' segments, then the busses'.
fn segments(s: &Schematic) -> Vec<&cw_electronics::net::Segment> {
    let mut segments = Vec::new();
    for net in s.nets() {
        segments.extend(s.net_segments(net.id()));
    }
    for bus in s.busses() {
        segments.extend(s.bus_segments(bus.id()));
    }
    segments
}

fn segment_ids(segment: &cw_electronics::net::Segment) -> (u64, u64) {
    match segment.owner() {
        SegmentOwner::Net(n) => (n.value(), 0),
        SegmentOwner::Bus(b) => (0, b.value()),
    }
}

fn schematic_wires(s: &Schematic) -> Vec<Row> {
    let mut rows = Vec::new();
    for segment in segments(s) {
        let layer = match segment.owner() {
            SegmentOwner::Net(_) => NETS_LAYER,
            SegmentOwner::Bus(_) => BUSSES_LAYER,
        };
        for wire in segment.wires().iter().filter_map(|w| s.wire(*w)) {
            let (start, end) = (wire.start(), wire.end());
            rows.push(row([
                ("object_id", id(wire.id().value())),
                ("sheet_object_id", id(segment.sheet().value())),
                ("x1", int(start.x())),
                ("y1", int(start.y())),
                ("x2", int(end.x())),
                ("y2", int(end.y())),
                ("layer", usize_cell(layer)),
                ("parent_object_id", id(segment.id().value())),
                ("length", int(wire.length().round() as i64)),
                ("segment_object_id", id(segment.id().value())),
                (
                    "editable",
                    Cell::Bool(!wire.locked() && !s.layers().is_locked(layer)),
                ),
                ("start_point_x", int(start.x())),
                ("start_point_y", int(start.y())),
                ("end_point_x", int(end.x())),
                ("end_point_y", int(end.y())),
            ]));
        }
    }
    rows
}

fn sheet_cell(s: &Schematic, sheet: cw_electronics::ids::SheetId) -> Cell {
    usize_cell(s.sheet_number(sheet).unwrap_or(0))
}

#[allow(clippy::too_many_lines)]
fn schematic_rows(s: &Schematic, class: &str) -> Vec<Row> {
    let part_module = |part: cw_electronics::ids::PartId| {
        s.modules()
            .iter()
            .find(|m| s.module_parts(m.id()).iter().any(|p| p.id() == part))
            .map_or(0, |m| m.id().value())
    };
    match class {
        "Sheet" => s
            .sheets()
            .iter()
            .map(|sheet| {
                row([
                    ("object_id", id(sheet.id().value())),
                    ("name", text(sheet.name())),
                    ("description", text(sheet.description())),
                    ("number", sheet_cell(s, sheet.id())),
                    ("headline", text(sheet.headline())),
                    (
                        "module_object_id",
                        id(sheet.owner().map_or(0, |m| m.value())),
                    ),
                ])
            })
            .collect(),
        "Part" => s
            .all_parts()
            .iter()
            .map(|part| {
                row([
                    ("object_id", id(part.id().value())),
                    ("name", text(part.name())),
                    ("value", text(part.value())),
                    ("module_object_id", id(part_module(part.id()))),
                ])
            })
            .collect(),
        "Instance" => s
            .instances()
            .iter()
            .map(|inst| {
                let part = s.part(inst.part());
                let cell = s
                    .instance_cell(inst.id())
                    .unwrap_or_else(|| ("?".to_owned(), "?".to_owned()));
                row([
                    ("object_id", id(inst.id().value())),
                    ("part_object_id", id(inst.part().value())),
                    ("sheet_object_id", id(inst.sheet().value())),
                    ("name", text(s.instance_name(inst.id()).unwrap_or_default())),
                    (
                        "value",
                        text(part.map(|p| p.value().to_owned()).unwrap_or_default()),
                    ),
                    ("sheet", sheet_cell(s, inst.sheet())),
                    ("x", int(inst.x())),
                    ("y", int(inst.y())),
                    ("angle", Cell::Num(inst.angle())),
                    ("mirror", Cell::Bool(inst.mirror())),
                    ("smashed", Cell::Bool(inst.smashed())),
                    ("column", text(cell.0.clone())),
                    ("row", text(cell.1.clone())),
                ])
            })
            .collect(),
        "InstancePin" => s
            .instances()
            .iter()
            .flat_map(|inst| s.instance_pins(inst.id()))
            .map(|pin| {
                let net = s.pin_net(pin.id());
                let position = s.pin_position(pin.id());
                row([
                    ("name", text(pin.name())),
                    ("x", Cell::Num(position.map_or(0.0, |p| f64::from(p.x())))),
                    ("y", Cell::Num(position.map_or(0.0, |p| f64::from(p.y())))),
                    (
                        "net",
                        text(
                            net.and_then(|n| s.net(n))
                                .map(|n| n.name().to_owned())
                                .unwrap_or_default(),
                        ),
                    ),
                    ("pin_object_id", id(pin.id().value())),
                    ("net_object_id", id(net.map_or(0, |n| n.value()))),
                    ("instance_object_id", id(pin.instance().value())),
                    ("pad_numbers", text(pin.pad_numbers().join(" "))),
                    (
                        "unconnect_marked",
                        Cell::Bool(s.pin_is_unconnect_marked(pin.id())),
                    ),
                ])
            })
            .collect(),
        "Net" => s
            .nets()
            .iter()
            .map(|net| {
                let sheet_id = s.net_segments(net.id()).first().map(|seg| seg.sheet());
                let sheet = sheet_id.map_or(0, cw_electronics::ids::SheetId::value);
                row([
                    ("object_id", id(net.id().value())),
                    ("sheet_object_id", id(sheet)),
                    ("name", text(net.name())),
                    (
                        "column",
                        text(
                            sheet_id
                                .map(|sh| s.net_column_range(net.id(), sh))
                                .unwrap_or_default(),
                        ),
                    ),
                    (
                        "row",
                        text(
                            sheet_id
                                .map(|sh| s.net_row_range(net.id(), sh))
                                .unwrap_or_default(),
                        ),
                    ),
                    ("net_class_number", usize_cell(net.net_class())),
                ])
            })
            .collect(),
        "Segment" => segments(s)
            .into_iter()
            .map(|seg| {
                let (net, bus) = segment_ids(seg);
                row([
                    ("object_id", id(seg.id().value())),
                    ("net_object_id", id(net)),
                    ("bus_object_id", id(bus)),
                    (
                        "total_length",
                        int(s.segment_total_length(seg.id()).unwrap_or(0.0).round() as i64),
                    ),
                ])
            })
            .collect(),
        "PinRef" => segments(s)
            .into_iter()
            .flat_map(|seg| seg.pins().iter().map(move |pin| (seg, *pin)))
            .filter_map(|(seg, pin)| {
                let p = s.pin(pin)?;
                let inst = s.instance(p.instance())?;
                let (net, _) = segment_ids(seg);
                Some(row([
                    ("object_id", id(pin.value())),
                    ("part_object_id", id(inst.part().value())),
                    ("parent_object_id", id(seg.id().value())),
                    ("pin_object_id", id(pin.value())),
                    ("net_object_id", id(net)),
                    ("segment_object_id", id(seg.id().value())),
                    ("instance_object_id", id(inst.id().value())),
                ]))
            })
            .collect(),
        "Junction" => s
            .junctions()
            .iter()
            .map(|j| {
                let seg = s.segment(j.segment());
                row([
                    ("object_id", id(j.id().value())),
                    ("sheet_object_id", id(seg.map_or(0, |g| g.sheet().value()))),
                    ("x", Cell::Num(f64::from(j.position().x()))),
                    ("y", Cell::Num(f64::from(j.position().y()))),
                    ("diameter", int(j.diameter())),
                    (
                        "net_object_id",
                        id(s.junction_net(j.id()).map_or(0, |n| n.value())),
                    ),
                    ("segment_object_id", id(j.segment().value())),
                ])
            })
            .collect(),
        "Label" => s
            .labels()
            .iter()
            .map(|l| {
                let (net, bus) = s.segment(l.segment()).map_or((0, 0), segment_ids);
                row([
                    ("object_id", id(l.id().value())),
                    ("x", Cell::Num(f64::from(l.position().x()))),
                    ("y", Cell::Num(f64::from(l.position().y()))),
                    ("angle", Cell::Num(l.angle())),
                    ("mirror", Cell::Bool(l.mirror())),
                    ("layer", usize_cell(l.layer())),
                    ("net_object_id", id(net)),
                    ("segment_object_id", id(l.segment().value())),
                    ("bus_object_id", id(bus)),
                    ("xref", Cell::Bool(l.xref())),
                ])
            })
            .collect(),
        "UnconnectMark" => s
            .unconnect_marks()
            .iter()
            .map(|m| {
                let position = s.unconnect_mark_position(m.id());
                let inst = s.pin(m.pin()).map(|p| p.instance());
                row([
                    ("object_id", id(m.id().value())),
                    (
                        "sheet_object_id",
                        id(s.pin_sheet(m.pin()).map_or(0, |sh| sh.value())),
                    ),
                    ("x", Cell::Num(position.map_or(0.0, |p| f64::from(p.x())))),
                    ("y", Cell::Num(position.map_or(0.0, |p| f64::from(p.y())))),
                    ("pin_object_id", id(m.pin().value())),
                    ("instance_object_id", id(inst.map_or(0, |i| i.value()))),
                ])
            })
            .collect(),
        "Bus" => s
            .busses()
            .iter()
            .map(|b| {
                let sheet = s
                    .bus_segments(b.id())
                    .first()
                    .map_or(0, |g| g.sheet().value());
                row([
                    ("object_id", id(b.id().value())),
                    ("sheet_object_id", id(sheet)),
                    ("name", text(b.name())),
                    (
                        "definition_object_id",
                        id(b.definition().map_or(0, |d| d.value())),
                    ),
                ])
            })
            .collect(),
        "BusDefinition" => {
            let mut defs = s.bus_definitions(None);
            for m in s.modules() {
                defs.extend(s.bus_definitions(Some(m.id())));
            }
            defs.iter()
                .map(|d| {
                    row([
                        ("object_id", id(d.id().value())),
                        ("module_object_id", id(d.owner().map_or(0, |m| m.value()))),
                        ("alias", text(d.alias())),
                        ("spec", text(d.spec())),
                    ])
                })
                .collect()
        }
        "Module" => s
            .modules()
            .iter()
            .map(|m| {
                row([
                    ("object_id", id(m.id().value())),
                    ("name", text(m.name())),
                    ("description", text(m.description())),
                    ("dx", Cell::Num(f64::from(m.dx()))),
                    ("dy", Cell::Num(f64::from(m.dy()))),
                    ("headline", text(headline(m.description()))),
                    ("prefix", text(m.prefix())),
                ])
            })
            .collect(),
        "ModuleInstance" => s
            .module_instances()
            .iter()
            .map(|mi| {
                let (x1, y1, x2, y2) = s.module_instance_area(mi.id()).unwrap_or_default();
                let variant = mi
                    .module_variant()
                    .and_then(|v| s.variant_def(v))
                    .map(|v| v.name().to_owned())
                    .unwrap_or_default();
                let cell = s
                    .module_instance_cell(mi.id())
                    .unwrap_or_else(|| ("?".to_owned(), "?".to_owned()));
                row([
                    ("object_id", id(mi.id().value())),
                    ("sheet_object_id", id(mi.sheet().value())),
                    ("name", text(mi.name())),
                    ("sheet", sheet_cell(s, mi.sheet())),
                    ("x", int(mi.x())),
                    ("y", int(mi.y())),
                    ("angle", Cell::Num(mi.angle())),
                    ("mirror", Cell::Bool(mi.mirror())),
                    ("x1", int(x1)),
                    ("y1", int(y1)),
                    ("x2", int(x2)),
                    ("y2", int(y2)),
                    ("module_object_id", id(mi.module().value())),
                    ("module_variant", text(variant)),
                    ("offset", int(mi.offset())),
                    ("column", text(cell.0)),
                    ("row", text(cell.1)),
                ])
            })
            .collect(),
        "Port" => s
            .modules()
            .iter()
            .flat_map(|m| s.module_ports(m.id()))
            .map(|port| {
                row([
                    ("object_id", id(port.id().value())),
                    ("name", text(port.name())),
                    ("direction", int(port.direction().value())),
                    ("module_object_id", id(port.module().value())),
                    ("border", int(port.side().value())),
                    ("side", int(port.side().value())),
                    ("port_side_coord", int(port.coord())),
                    ("is_bus", Cell::Bool(port.is_bus())),
                ])
            })
            .collect(),
        "PortInst" => s
            .module_instances()
            .iter()
            .flat_map(|mi| s.module_instance_ports(mi.id()))
            .map(|pi| {
                let position = s.port_instance_position(pi.id());
                row([
                    ("object_id", id(pi.id().value())),
                    ("x", int(position.map_or(0, |p| p.x()))),
                    ("y", int(position.map_or(0, |p| p.y()))),
                    (
                        "bus_object_id",
                        id(pi.connected_bus().map_or(0, |b| b.value())),
                    ),
                    ("module_inst_object_id", id(pi.module_instance().value())),
                    ("port_object_id", id(pi.port().value())),
                    (
                        "side",
                        int(s.port_instance_side(pi.id()).map_or(0, |side| side.value())),
                    ),
                    (
                        "port_side_coord",
                        int(s.port_instance_coord(pi.id()).unwrap_or(0)),
                    ),
                ])
            })
            .collect(),
        "PortNetMappingEntry" => s
            .module_instances()
            .iter()
            .flat_map(|mi| s.module_instance_ports(mi.id()))
            .flat_map(|pi| s.port_instance_net_mapping(pi.id()))
            .map(|entry| {
                row([
                    ("internal_bus_spec", text(entry.internal_bus_spec)),
                    ("external_bus_spec", text(entry.external_bus_spec)),
                ])
            })
            .collect(),
        "Variant" => s
            .all_parts()
            .iter()
            .flat_map(|part| part.variants().iter().map(move |v| (part, v)))
            .map(|(part, v)| {
                row([
                    ("object_id", id(v.id().value())),
                    ("part_object_id", id(part.id().value())),
                    (
                        "name",
                        text(
                            s.variant_def(v.variant_def())
                                .map(|d| d.name().to_owned())
                                .unwrap_or_default(),
                        ),
                    ),
                    ("value", text(v.value())),
                    ("populate", Cell::Bool(v.populate())),
                    ("technology", text(v.technology())),
                    ("variant_def_object_id", id(v.variant_def().value())),
                ])
            })
            .collect(),
        _ => Vec::new(),
    }
}

/// The back end the seam consumers' tests use: an empty schematic.
#[cfg(test)]
pub fn electronics_test_backend() -> Box<dyn ElectronicsBackend> {
    Box::new(DocumentBackend::new(ElectronicsDocument::Schematic(
        Box::new(Schematic::new("test")),
    )))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn schematic_backend() -> DocumentBackend {
        DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(Schematic::new(
            "s",
        ))))
    }

    fn call(backend: &DocumentBackend, input: Value) -> Result<Value, ElectronicsError> {
        query_tool(&input, Some(backend))
    }

    #[test]
    fn checks_run_in_order() {
        let b = schematic_backend();
        assert_eq!(
            query_tool(&json!({}), None).unwrap_err(),
            ElectronicsError::MissingEntityType
        );
        assert_eq!(
            query_tool(&json!({"entity_type": "Wire"}), None).unwrap_err(),
            ElectronicsError::NoActiveDocument
        );
        assert_eq!(
            call(&b, json!({"entity_type": "Wire"})).unwrap_err(),
            ElectronicsError::MissingPrefix
        );
        assert!(matches!(
            call(&b, json!({"entity_type": "electronics.wire"})).unwrap_err(),
            ElectronicsError::UnknownEntityType(types) if types.len() == 60
        ));
        // Fields before filters, filters before pagination.
        let bad_all = json!({"entity_type": "electronics.Net", "object": {
            "fields": ["nope"],
            "filters": [{"property": "nope", "op": "eq", "value": 1}],
            "pagination": {"limit": 5000}}});
        assert!(matches!(
            call(&b, bad_all).unwrap_err(),
            ElectronicsError::UnknownField(..)
        ));
        let filters_then_page = json!({"entity_type": "electronics.Net", "object": {
            "filters": [{"property": "name", "op": "lt", "value": "a"}],
            "pagination": {"limit": 5000, "offset": -1}}});
        assert_eq!(
            call(&b, filters_then_page).unwrap_err(),
            ElectronicsError::RangeOnNonNumeric("name".to_owned())
        );
        // The limit error wins over the offset error; a limit below 1 is clamped.
        let page = json!({"entity_type": "electronics.Net", "object": {
            "pagination": {"limit": 5000, "offset": -1}}});
        assert_eq!(
            call(&b, page).unwrap_err(),
            ElectronicsError::LimitTooLarge(5000)
        );
        let page = json!({"entity_type": "electronics.Net", "object": {
            "pagination": {"limit": 0, "offset": -1}}});
        assert_eq!(
            call(&b, page).unwrap_err(),
            ElectronicsError::NegativeOffset(-1)
        );
    }

    #[test]
    fn filter_checks_run_in_order() {
        let b = schematic_backend();
        let one = |filter: Value| {
            call(
                &b,
                json!({"entity_type": "electronics.Wire", "object": {"filters": [filter]}}),
            )
            .unwrap_err()
        };
        assert_eq!(
            one(json!({"property": "x1", "op": "eq"})),
            ElectronicsError::MalformedFilter
        );
        assert!(matches!(
            one(json!({"property": "zz", "op": "bad", "value": 1})),
            ElectronicsError::UnknownFilterProperty(name, list) if name == "zz" && list.contains(&"x1".to_owned())
        ));
        let pins = |filter: Value| {
            call(
                &b,
                json!({"entity_type": "electronics.InstancePin", "object": {"filters": [filter]}}),
            )
            .unwrap_err()
        };
        assert_eq!(
            pins(json!({"property": "pad_numbers", "op": "bad", "value": 1})),
            ElectronicsError::NotFilterable("pad_numbers".to_owned())
        );
        assert_eq!(
            one(json!({"property": "x1", "op": "ne", "value": 1})),
            ElectronicsError::UnknownOperator("ne".to_owned())
        );
        assert_eq!(
            one(json!({"property": "sheet_object_id", "op": "lt", "value": 1})),
            ElectronicsError::RangeUnsupported("sheet_object_id".to_owned())
        );
        assert_eq!(
            one(json!({"property": "editable", "op": "eq", "value": 2})),
            ElectronicsError::BadBoolean("editable".to_owned())
        );
    }

    #[test]
    fn rows_page_and_convert_to_the_grid_unit() {
        let mut s = Schematic::new("s");
        s.grid_mut()
            .set_unitdist(cw_electronics::enums::GridUnits::MMGridUnit);
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let value = call(&b, json!({"entity_type": "electronics.Grid"})).unwrap();
        let keys: Vec<&String> = value.as_object().unwrap().keys().collect();
        assert_eq!(keys, ["items", "pagination", "coordinate_unit"]);
        assert_eq!(value["coordinate_unit"], "mm");
        assert_eq!(value["items"][0]["grid_unit_dist"], 1);
        assert_eq!(value["pagination"], json!({"hasMore": false}));
        // Requested fields set the key order.
        let value = call(
            &b,
            json!({"entity_type": "electronics.Grid",
                   "object": {"fields": ["grid_multiple", "grid_on"], "pagination": {"limit": 1}}}),
        )
        .unwrap();
        let item = value["items"][0].as_object().unwrap();
        assert_eq!(
            item.keys().collect::<Vec<_>>(),
            ["grid_multiple", "grid_on"]
        );
        // A full page reports more, with the next offset.
        assert_eq!(
            value["pagination"],
            json!({"hasMore": true, "nextOffset": 1})
        );
    }

    #[test]
    fn unit_factors() {
        assert_eq!(GridUnit::from_code(Some(3)), GridUnit::Inch);
        assert_eq!(GridUnit::from_code(Some(7)), GridUnit::Mm);
        assert_eq!(GridUnit::from_code(None), GridUnit::Mm);
        let x = catalog::class("Wire").unwrap().prop("x1").unwrap();
        assert_eq!(output(&Cell::Int(320_000), x, GridUnit::Mm), json!(1.0));
        assert_eq!(
            filter_value(x, &json!(1.5), GridUnit::Mil).unwrap(),
            Cell::Int(12_192)
        );
    }

    use cw_electronics::enums::{
        BendStyles, GateAddLevels, NetMergePolicies, PinDirections, PinLengths, PortBorderSides,
        PortDirections,
    };
    use cw_electronics::error::EcadError;
    use cw_electronics::schematic::{
        GateSpec, PartDefinition, PartSource, PinSpec, TechnologySpec,
    };
    use cw_electronics::units::EcadPoint2D;

    /// The fixture library the tests place parts from, mirroring the
    /// `cw-electronics` test fixture: a two-pin resistor, prefix R, value 10k.
    struct Lib;

    impl PartSource for Lib {
        fn resolve(&self, reference: &str) -> Result<PartDefinition, EcadError> {
            match reference {
                "R" => Ok(PartDefinition {
                    library: "rcl".into(),
                    device_set: "R".into(),
                    device: "0805".into(),
                    prefix: "R".into(),
                    value: "10k".into(),
                    user_value: true,
                    technology: String::new(),
                    technologies: vec![TechnologySpec {
                        name: String::new(),
                        value: None,
                    }],
                    package: "0805".into(),
                    gates: vec![GateSpec {
                        name: "G$1".into(),
                        add_level: GateAddLevels::NextGateAddLevel,
                        frames: Vec::new(),
                        pins: vec![
                            PinSpec {
                                name: "1".into(),
                                x: -1_625_600,
                                y: 0,
                                outward: 180,
                                pad_numbers: vec!["1".into()],
                                direction: PinDirections::PasPinDirection,
                                length: PinLengths::ShortPinLength,
                            },
                            PinSpec {
                                name: "2".into(),
                                x: 1_625_600,
                                y: 0,
                                outward: 0,
                                pad_numbers: vec!["2".into()],
                                direction: PinDirections::PasPinDirection,
                                length: PinLengths::ShortPinLength,
                            },
                        ],
                    }],
                }),
                other => Err(EcadError::caller(format!(
                    "the reference {other:?} is unknown"
                ))),
            }
        }
    }

    fn point(x: i32, y: i32) -> EcadPoint2D {
        EcadPoint2D::create(x, y)
    }

    fn route_net(
        s: &mut Schematic,
        sheet: cw_electronics::ids::SheetId,
        name: &str,
    ) -> cw_electronics::ids::NetId {
        s.add_by_path(
            sheet,
            &[point(-1_625_600, 0), point(1_625_600, 0)],
            name,
            None,
            NetMergePolicies::MergeNetMergePolicy,
            BendStyles::StraightBendStyle,
        )
        .unwrap()
        .net
    }

    #[test]
    fn part_instance_and_pin_rows() {
        let mut s = Schematic::new("s");
        let sheet = s.sheets()[0].id();
        let inst = s
            .add_instance_by_ref(sheet, "R", point(0, 0), &Lib)
            .unwrap();
        let part_id = s.all_parts()[0].id().value();
        let inst_id = inst.value();
        let sheet_id = sheet.value();
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let value = call(&b, json!({"entity_type": "electronics.Instance"})).unwrap();
        assert_eq!(value["coordinate_unit"], "inch");
        let items = value["items"].as_array().unwrap();
        assert_eq!(items.len(), 1);
        let item = &items[0];
        assert_eq!(item["name"], "R1");
        assert_eq!(item["value"], "10k");
        assert_eq!(item["part_object_id"], part_id);
        assert_eq!(item["sheet_object_id"], sheet_id);
        assert_eq!(item["sheet"], 1);
        assert_eq!(item["x"], json!(0.0));
        assert_eq!(item["y"], json!(0.0));
        assert_eq!(item["angle"], json!(0.0));
        assert_eq!(item["mirror"], false);
        assert_eq!(item["smashed"], false);
        assert_eq!(item["column"], "?");
        assert_eq!(item["row"], "?");
        let parts = call(&b, json!({"entity_type": "electronics.Part"})).unwrap();
        let parts = parts["items"].as_array().unwrap();
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0]["name"], "R1");
        assert_eq!(parts[0]["value"], "10k");
        assert_eq!(parts[0]["module_object_id"], 0);
        let pins = call(&b, json!({"entity_type": "electronics.InstancePin"})).unwrap();
        let pins = pins["items"].as_array().unwrap();
        assert_eq!(pins.len(), 2);
        for (pin, x, pad) in [(&pins[0], json!(-0.2), "1"), (&pins[1], json!(0.2), "2")] {
            assert_eq!(pin["x"], x);
            assert_eq!(pin["y"], json!(0.0));
            assert_eq!(pin["net"], "");
            assert_eq!(pin["net_object_id"], 0);
            assert_eq!(pin["instance_object_id"], inst_id);
            assert_eq!(pin["pad_numbers"], pad);
            assert_eq!(pin["unconnect_marked"], false);
        }
    }

    #[test]
    fn net_segment_pinref_and_junction_rows() {
        let mut s = Schematic::new("s");
        let sheet = s.sheets()[0].id();
        let inst = s
            .add_instance_by_ref(sheet, "R", point(0, 0), &Lib)
            .unwrap();
        let part_id = s.all_parts()[0].id().value();
        let routed = route_net(&mut s, sheet, "SIG");
        let net = routed.value();
        let seg = s.net_segments(routed)[0].id().value();
        let junction = s.add_junction(sheet, point(0, 0)).unwrap().value();
        let inst_id = inst.value();
        let sheet_id = sheet.value();
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let nets = call(&b, json!({"entity_type": "electronics.Net"})).unwrap();
        let nets = nets["items"].as_array().unwrap();
        assert_eq!(nets.len(), 1);
        assert_eq!(nets[0]["object_id"], net);
        assert_eq!(nets[0]["name"], "SIG");
        assert_eq!(nets[0]["sheet_object_id"], sheet_id);
        // Both ends of the net are outside any frame.
        assert_eq!(nets[0]["column"], "? ?");
        assert_eq!(nets[0]["row"], "? ?");
        assert_eq!(nets[0]["net_class_number"], 0);
        let segments = call(&b, json!({"entity_type": "electronics.Segment"})).unwrap();
        let segments = segments["items"].as_array().unwrap();
        assert_eq!(segments.len(), 1);
        assert_eq!(segments[0]["object_id"], seg);
        assert_eq!(segments[0]["net_object_id"], net);
        assert_eq!(segments[0]["bus_object_id"], 0);
        assert_eq!(segments[0]["total_length"], json!(0.4));
        let pin_refs = call(&b, json!({"entity_type": "electronics.PinRef"})).unwrap();
        let pin_refs = pin_refs["items"].as_array().unwrap();
        assert_eq!(pin_refs.len(), 2);
        for pin_ref in pin_refs {
            assert_eq!(pin_ref["net_object_id"], net);
            assert_eq!(pin_ref["segment_object_id"], seg);
            assert_eq!(pin_ref["instance_object_id"], inst_id);
            assert_eq!(pin_ref["part_object_id"], part_id);
        }
        // The junction splits the wire at an interior point, keeping one segment.
        let junctions = call(&b, json!({"entity_type": "electronics.Junction"})).unwrap();
        let junctions = junctions["items"].as_array().unwrap();
        assert_eq!(junctions.len(), 1);
        assert_eq!(junctions[0]["object_id"], junction);
        assert_eq!(junctions[0]["x"], json!(0.0));
        assert_eq!(junctions[0]["y"], json!(0.0));
        assert_eq!(junctions[0]["diameter"], json!(0.04));
        assert_eq!(junctions[0]["net_object_id"], net);
        assert_eq!(junctions[0]["segment_object_id"], seg);
    }

    #[test]
    fn label_and_unconnect_mark_rows() {
        let mut s = Schematic::new("s");
        let sheet = s.sheets()[0].id();
        s.add_instance_by_ref(sheet, "R", point(0, 0), &Lib)
            .unwrap();
        let second = s
            .add_instance_by_ref(sheet, "R", point(3_251_200, 0), &Lib)
            .unwrap();
        let routed = route_net(&mut s, sheet, "SIG");
        let net = routed.value();
        let seg = s.net_segments(routed)[0].id();
        s.add_label(seg, point(812_800, 0), 90.0, true).unwrap();
        let marked_pin = s.instance_pins(second)[1].id();
        s.add_unconnect_marks(sheet, &[marked_pin]).unwrap();
        let second_id = second.value();
        let marked_id = marked_pin.value();
        let sheet_id = sheet.value();
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let labels = call(&b, json!({"entity_type": "electronics.Label"})).unwrap();
        let labels = labels["items"].as_array().unwrap();
        assert_eq!(labels.len(), 1);
        assert_eq!(labels[0]["x"], json!(0.1));
        assert_eq!(labels[0]["y"], json!(0.0));
        assert_eq!(labels[0]["angle"], json!(90.0));
        assert_eq!(labels[0]["mirror"], false);
        assert_eq!(labels[0]["layer"], 95);
        assert_eq!(labels[0]["net_object_id"], net);
        assert_eq!(labels[0]["bus_object_id"], 0);
        assert_eq!(labels[0]["segment_object_id"], seg.value());
        assert_eq!(labels[0]["xref"], true);
        let marks = call(&b, json!({"entity_type": "electronics.UnconnectMark"})).unwrap();
        let marks = marks["items"].as_array().unwrap();
        assert_eq!(marks.len(), 1);
        assert_eq!(marks[0]["x"], json!(0.6));
        assert_eq!(marks[0]["y"], json!(0.0));
        assert_eq!(marks[0]["sheet_object_id"], sheet_id);
        assert_eq!(marks[0]["pin_object_id"], marked_id);
        assert_eq!(marks[0]["instance_object_id"], second_id);
        // The marked pin joins the hidden NOT-CONNECTED-PINS net.
        let pins = call(&b, json!({"entity_type": "electronics.InstancePin"})).unwrap();
        let pins = pins["items"].as_array().unwrap();
        assert_eq!(pins.len(), 4);
        let marked = pins
            .iter()
            .find(|p| p["pin_object_id"] == marked_id)
            .unwrap();
        assert_eq!(marked["net"], "NOT-CONNECTED-PINS");
        assert_eq!(marked["unconnect_marked"], true);
    }

    #[test]
    fn bus_and_bus_definition_rows() {
        let mut s = Schematic::new("s");
        let sheet = s.sheets()[0].id();
        let def = s.insert_bus_definition(None, "DATA:D[0..3]").unwrap();
        let bus = s
            .insert_bus(sheet, "DATA:D[0..7]", &[(point(0, 0), point(1_625_600, 0))])
            .unwrap();
        let def_id = def.value();
        let bus_id = bus.value();
        let sheet_id = sheet.value();
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let defs = call(&b, json!({"entity_type": "electronics.BusDefinition"})).unwrap();
        let defs = defs["items"].as_array().unwrap();
        assert_eq!(defs.len(), 1);
        assert_eq!(defs[0]["object_id"], def_id);
        assert_eq!(defs[0]["module_object_id"], 0);
        assert_eq!(defs[0]["schematic_object_id"], 0);
        assert_eq!(defs[0]["alias"], "DATA");
        assert_eq!(defs[0]["spec"], "DATA:D[0..3]");
        let buses = call(&b, json!({"entity_type": "electronics.Bus"})).unwrap();
        let buses = buses["items"].as_array().unwrap();
        assert_eq!(buses.len(), 1);
        assert_eq!(buses[0]["object_id"], bus_id);
        assert_eq!(buses[0]["sheet_object_id"], sheet_id);
        assert_eq!(buses[0]["name"], "DATA:D[0..7]");
        assert_eq!(buses[0]["definition_object_id"], def_id);
    }

    #[test]
    fn module_port_and_port_instance_rows() {
        let mut s = Schematic::new("s");
        let sheet = s.sheets()[0].id();
        let module = s.add_module("amp", "AMP", None, None).unwrap();
        let port = s
            .add_port(
                module,
                "d[0..3]",
                PortBorderSides::LeftBorderSide,
                812_800,
                PortDirections::InPortDirection,
            )
            .unwrap();
        let mi = s
            .add_module_instance(sheet, module, point(0, 0), "", 0.0, "")
            .unwrap();
        // Attaching a bus to the port instance yields one net mapping entry.
        let bus = s
            .insert_bus(sheet, "A[0..3]", &[(point(0, 0), point(1_625_600, 0))])
            .unwrap();
        let pi = s.module_instance_ports(mi)[0].id();
        let bus_id = bus.value();
        s.set_port_instance_bus(pi, Some(bus)).unwrap();
        let module_id = module.value();
        let port_id = port.value();
        let mi_id = mi.value();
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let modules = call(&b, json!({"entity_type": "electronics.Module"})).unwrap();
        let modules = modules["items"].as_array().unwrap();
        assert_eq!(modules.len(), 1);
        assert_eq!(modules[0]["object_id"], module_id);
        assert_eq!(modules[0]["name"], "AMP");
        assert_eq!(modules[0]["description"], "");
        assert_eq!(modules[0]["dx"], json!(1.2));
        assert_eq!(modules[0]["dy"], json!(0.8));
        assert_eq!(modules[0]["headline"], "");
        assert_eq!(modules[0]["prefix"], "AMP");
        let ports = call(&b, json!({"entity_type": "electronics.Port"})).unwrap();
        let ports = ports["items"].as_array().unwrap();
        assert_eq!(ports.len(), 1);
        assert_eq!(ports[0]["object_id"], port_id);
        assert_eq!(ports[0]["name"], "D[0..3]");
        assert_eq!(ports[0]["direction"], 1);
        assert_eq!(ports[0]["module_object_id"], module_id);
        assert_eq!(ports[0]["border"], 3);
        assert_eq!(ports[0]["side"], 3);
        assert_eq!(ports[0]["port_side_coord"], json!(0.1));
        assert_eq!(ports[0]["is_bus"], true);
        let mis = call(&b, json!({"entity_type": "electronics.ModuleInstance"})).unwrap();
        let mis = mis["items"].as_array().unwrap();
        assert_eq!(mis.len(), 1);
        assert_eq!(mis[0]["object_id"], mi_id);
        assert_eq!(mis[0]["name"], "AMP1");
        assert_eq!(mis[0]["sheet"], 1);
        assert_eq!(mis[0]["x"], json!(0.0));
        assert_eq!(mis[0]["y"], json!(0.0));
        assert_eq!(mis[0]["angle"], json!(0.0));
        assert_eq!(mis[0]["mirror"], false);
        assert_eq!(mis[0]["x1"], json!(-0.6));
        assert_eq!(mis[0]["y1"], json!(-0.4));
        assert_eq!(mis[0]["x2"], json!(0.6));
        assert_eq!(mis[0]["y2"], json!(0.4));
        assert_eq!(mis[0]["module_object_id"], module_id);
        assert_eq!(mis[0]["module_variant"], "");
        assert_eq!(mis[0]["offset"], json!(0.0));
        assert_eq!(mis[0]["column"], "?");
        assert_eq!(mis[0]["row"], "?");
        let pis = call(&b, json!({"entity_type": "electronics.PortInst"})).unwrap();
        let pis = pis["items"].as_array().unwrap();
        assert_eq!(pis.len(), 1);
        assert_eq!(pis[0]["x"], json!(-0.8));
        assert_eq!(pis[0]["y"], json!(0.1));
        assert_eq!(pis[0]["bus_object_id"], bus_id);
        assert_eq!(pis[0]["module_inst_object_id"], mi_id);
        assert_eq!(pis[0]["port_object_id"], port_id);
        assert_eq!(pis[0]["side"], 3);
        assert_eq!(pis[0]["port_side_coord"], json!(0.1));
        let mappings = call(
            &b,
            json!({"entity_type": "electronics.PortNetMappingEntry"}),
        )
        .unwrap();
        let mappings = mappings["items"].as_array().unwrap();
        assert_eq!(mappings.len(), 1);
        assert_eq!(mappings[0]["internal_bus_spec"], "D[0..3]");
        assert_eq!(mappings[0]["external_bus_spec"], "A[0..3]");
    }

    #[test]
    fn variant_and_variant_def_rows() {
        let mut s = Schematic::new("s");
        let sheet = s.sheets()[0].id();
        s.add_instance_by_ref(sheet, "R", point(0, 0), &Lib)
            .unwrap();
        let part_id = s.all_parts()[0].id().value();
        let def = s.add_variant_def(None, "v1").unwrap();
        let def_id = def.value();
        s.add_part_variant(s.all_parts()[0].id(), def, true, "1k", "")
            .unwrap();
        s.select_variant(Some(def)).unwrap();
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let defs = call(&b, json!({"entity_type": "electronics.VariantDef"})).unwrap();
        let defs = defs["items"].as_array().unwrap();
        assert_eq!(defs.len(), 1);
        assert_eq!(defs[0]["object_id"], def_id);
        assert_eq!(defs[0]["name"], "v1");
        assert_eq!(defs[0]["module_object_id"], 0);
        assert_eq!(defs[0]["active"], true);
        let variants = call(&b, json!({"entity_type": "electronics.Variant"})).unwrap();
        let variants = variants["items"].as_array().unwrap();
        assert_eq!(variants.len(), 1);
        assert_eq!(variants[0]["part_object_id"], part_id);
        assert_eq!(variants[0]["name"], "v1");
        assert_eq!(variants[0]["value"], "1k");
        assert_eq!(variants[0]["populate"], true);
        assert_eq!(variants[0]["technology"], "");
        assert_eq!(variants[0]["variant_def_object_id"], def_id);
    }

    #[test]
    fn board_element_wire_grid_and_layer_rows() {
        let mut board = Board::new("b");
        board
            .insert_element("R1", "10k", "0805", false, point(812_800, 0))
            .unwrap();
        board
            .add_wire(1, point(0, 0), point(812_800, 0), 8128, 0.0)
            .unwrap();
        let b = DocumentBackend::new(ElectronicsDocument::Board(Box::new(board)));
        let value = call(&b, json!({"entity_type": "electronics.Grid"})).unwrap();
        assert_eq!(value["coordinate_unit"], "mil");
        assert_eq!(
            value["items"][0],
            json!({
                "object_id": 0,
                "grid_on": false,
                "grid_distance": 50.0,
                "grid_unit": 2,
                "grid_unit_dist": 2,
                "grid_dots": false,
                "grid_multiple": 1,
            })
        );
        let board_row = call(&b, json!({"entity_type": "electronics.Board"})).unwrap();
        assert_eq!(
            board_row["items"][0],
            json!({
                "object_id": 0,
                "name": "b",
                "description": "",
                "headline": "",
                "checked": false,
            })
        );
        let classes = call(&b, json!({"entity_type": "electronics.NetClass"})).unwrap();
        let classes = classes["items"].as_array().unwrap();
        assert_eq!(classes.len(), 1);
        assert_eq!(classes[0]["name"], "default");
        assert_eq!(classes[0]["number"], 0);
        assert_eq!(classes[0]["width"], json!(0.0));
        assert_eq!(classes[0]["drill"], json!(0.0));
        assert_eq!(classes[0]["clearance"], json!(0.0));
        let elements = call(&b, json!({"entity_type": "electronics.Element"})).unwrap();
        let elements = elements["items"].as_array().unwrap();
        assert_eq!(elements.len(), 1);
        assert_eq!(elements[0]["name"], "R1");
        assert_eq!(elements[0]["value"], "10k");
        assert_eq!(elements[0]["x"], json!(100.0));
        assert_eq!(elements[0]["y"], json!(0.0));
        assert_eq!(elements[0]["angle"], json!(0.0));
        assert_eq!(elements[0]["mirror"], false);
        assert_eq!(elements[0]["spin"], false);
        assert_eq!(elements[0]["smashed"], false);
        assert_eq!(elements[0]["populate"], true);
        assert_eq!(elements[0]["locked"], false);
        assert_eq!(elements[0]["editable"], true);
        assert_eq!(elements[0]["column"], "?");
        assert_eq!(elements[0]["row"], "?");
        let wires = call(&b, json!({"entity_type": "electronics.Wire"})).unwrap();
        let wires = wires["items"].as_array().unwrap();
        assert_eq!(wires.len(), 1);
        assert_eq!(wires[0]["x1"], json!(0.0));
        assert_eq!(wires[0]["y1"], json!(0.0));
        assert_eq!(wires[0]["x2"], json!(100.0));
        assert_eq!(wires[0]["y2"], json!(0.0));
        assert_eq!(wires[0]["curve"], json!(0.0));
        assert_eq!(wires[0]["layer"], 1);
        assert_eq!(wires[0]["width"], json!(1.0));
        assert_eq!(wires[0]["length"], json!(100.0));
        assert_eq!(wires[0]["editable"], true);
        assert_eq!(wires[0]["start_point_x"], json!(0.0));
        assert_eq!(wires[0]["end_point_x"], json!(100.0));
        let layers = call(&b, json!({"entity_type": "electronics.Layer"})).unwrap();
        let layers = layers["items"].as_array().unwrap();
        assert_eq!(layers.len(), 51);
        let top = layers.iter().find(|l| l["number"] == 1).unwrap();
        assert_eq!(top["name"], "Top");
        assert_eq!(top["code"], "ct");
        assert_eq!(top["visible"], true);
        assert_eq!(top["used"], true);
        assert_eq!(top["locked"], false);
        let pads = layers.iter().find(|l| l["number"] == 17).unwrap();
        assert_eq!(pads["name"], "Pads");
        assert_eq!(pads["visible"], true);
        assert_eq!(pads["used"], false);
    }

    #[test]
    fn schematic_document_rows() {
        let mut s = Schematic::new("s");
        s.push_error(EcadFinding {
            code: 17,
            description: "clearance too small".into(),
            sheet: 1,
            x: 812_800,
            y: 0,
            ..Default::default()
        });
        let b = DocumentBackend::new(ElectronicsDocument::Schematic(Box::new(s)));
        let value = call(&b, json!({"entity_type": "electronics.Schematic"})).unwrap();
        assert_eq!(value["coordinate_unit"], "inch");
        assert_eq!(
            value["items"][0],
            json!({
                "objectId": 0,
                "name": "s",
                "description": "",
                "headline": "",
                "checked": false,
                "xrefLabel": "%F%N/%S.%C%R",
                "xrefPart": "/%S.%C%R",
                "alwaysVectorFont": 0,
                "verticalText": 0,
            })
        );
        let sheets = call(&b, json!({"entity_type": "electronics.Sheet"})).unwrap();
        let sheets = sheets["items"].as_array().unwrap();
        assert_eq!(sheets.len(), 1);
        assert_eq!(sheets[0]["name"], "");
        assert_eq!(sheets[0]["description"], "");
        assert_eq!(sheets[0]["number"], 1);
        assert_eq!(sheets[0]["headline"], "");
        assert_eq!(sheets[0]["module_object_id"], 0);
        let errors = call(&b, json!({"entity_type": "electronics.Error"})).unwrap();
        let errors = errors["items"].as_array().unwrap();
        assert_eq!(errors.len(), 1);
        assert_eq!(errors[0]["object_id"], 0);
        assert_eq!(errors[0]["description"], "clearance too small");
        assert_eq!(errors[0]["sheet"], 1);
        assert_eq!(errors[0]["x"], json!(0.1));
        assert_eq!(errors[0]["y"], json!(0.0));
        assert_eq!(errors[0]["layer"], 0);
        assert_eq!(errors[0]["code"], 17);
        assert_eq!(errors[0]["module_name"], "");
        assert_eq!(errors[0]["signature"], "");
        assert_eq!(errors[0]["state"], 0);
        assert_eq!(errors[0]["type"], 0);
        assert_eq!(errors[0]["s1"], "");
        assert_eq!(errors[0]["s6"], "");
        let grid = call(&b, json!({"entity_type": "electronics.Grid"})).unwrap();
        assert_eq!(grid["coordinate_unit"], "inch");
        assert_eq!(grid["items"][0]["grid_distance"], json!(0.1));
        assert_eq!(grid["items"][0]["grid_unit"], 3);
        assert_eq!(grid["items"][0]["grid_unit_dist"], 3);
        let layers = call(&b, json!({"entity_type": "electronics.Layer"})).unwrap();
        let layers = layers["items"].as_array().unwrap();
        assert_eq!(layers.len(), 11);
        let nets = layers.iter().find(|l| l["number"] == 91).unwrap();
        assert_eq!(nets["name"], "Nets");
        assert_eq!(nets["visible"], true);
        assert_eq!(nets["used"], false);
        let pins = layers.iter().find(|l| l["number"] == 93).unwrap();
        assert_eq!(pins["name"], "Pins");
        assert_eq!(pins["visible"], false);
    }

    #[test]
    fn design_reads_the_schematic_and_syncs_the_board() {
        let mut design = EcadDesign::new("d");
        design
            .edit_schematic(|s| {
                let sheet = s.sheets()[0].id();
                s.add_instance_by_ref(sheet, "R", point(0, 0), &Lib)
            })
            .unwrap();
        let b = DocumentBackend::new(ElectronicsDocument::Design(Box::new(design)));
        // A linked design has no grid of its own; coordinates report in mm.
        let grid = call(&b, json!({"entity_type": "electronics.Grid"})).unwrap();
        assert_eq!(grid["items"], json!([]));
        assert_eq!(grid["coordinate_unit"], "mm");
        assert_eq!(
            call(&b, json!({"entity_type": "electronics.Schematic"})).unwrap()["items"][0]["name"],
            "d.sch"
        );
        assert_eq!(
            call(&b, json!({"entity_type": "electronics.Board"})).unwrap()["items"][0]["name"],
            "d.brd"
        );
        // The placed part synced to the board at the free spot, left of the origin.
        let elements = call(&b, json!({"entity_type": "electronics.Element"})).unwrap();
        let elements = elements["items"].as_array().unwrap();
        assert_eq!(elements.len(), 1);
        assert_eq!(elements[0]["name"], "R1");
        assert_eq!(elements[0]["value"], "10k");
        assert_eq!(elements[0]["x"], json!(-2.54));
        assert_eq!(elements[0]["y"], json!(0.0));
    }

    #[test]
    fn model_less_classes_return_no_rows() {
        let b = schematic_backend();
        for name in [
            "AirWire",
            "Circle",
            "Contact",
            "ContactRef",
            "Dimension",
            "Device",
            "DeviceAttribute",
            "DeviceSet",
            "DeviceSetAttribute",
            "DocumentAttribute",
            "Frame",
            "Gate",
            "Hole",
            "Library",
            "LibraryAttribute",
            "Pad",
            "Package",
            "Package3D",
            "PartAttribute",
            "Pin",
            "PolyCutout",
            "PolyPour",
            "PolyShape",
            "PortRef",
            "Rectangle",
            "Signal",
            "Smd",
            "Symbol",
            "Technology",
            "TechnologyAttribute",
            "Text",
            "Via",
        ] {
            let value = call(&b, json!({"entity_type": format!("electronics.{name}")})).unwrap();
            assert_eq!(value["items"], json!([]), "{name} should hold no rows");
            assert_eq!(value["pagination"], json!({"hasMore": false}));
        }
    }

    #[test]
    fn resources_follow_the_catalog() {
        let b = schematic_backend();
        let list = resource_list(&b);
        assert_eq!(list.len(), 61);
        assert_eq!(list[0]["uri"], ENTITY_TYPES_URI);
        assert_eq!(list[0]["name"], "electronics_entity_types");
        let air = list
            .iter()
            .find(|r| r["name"] == "electronics_schema_air_wire")
            .unwrap();
        assert_eq!(air["uri"], "resource://mcp.electronics_schema_air_wire");
        let p3d = list
            .iter()
            .find(|r| r["name"] == "electronics_schema_package3d");
        assert!(p3d.is_some());
        let types: Value =
            serde_json::from_str(&read_resource(ENTITY_TYPES_URI, &b).unwrap()).unwrap();
        assert_eq!(types.as_object().unwrap().len(), 1);
        assert_eq!(types["entity_types"][0]["name"], "electronics.Bus");
        let schema: Value = serde_json::from_str(
            &read_resource("resource://mcp.electronics_schema_wire", &b).unwrap(),
        )
        .unwrap();
        assert_eq!(schema["entity_type"], "electronics.Wire");
        assert_eq!(schema["properties"][2]["name"], "x1");
        assert_eq!(schema["properties"][2]["unit"], GRID_UNIT_MARKER);
        assert_eq!(
            schema["properties"][2]["operators"],
            json!(["eq", "lt", "gt"])
        );
        assert_eq!(schema["properties"][1]["operators"], json!(["eq"]));
        assert!(schema["read"]["coordinate_unit"].is_string());
    }
}
