//! The document's nesting asset: the nestable sources of the design, materials and their
//! packagings, nest studies with their components, packagings, nests, result sheets and
//! reports, and the transaction log.
//!
//! Everything is stored in engine units: lengths in mm, areas in mm², yields as fractions
//! 0–1, run times in seconds. The API layer converts (cm, cm², percent).
//!
//! Property writes go through typed properties: a double whose new value differs from the
//! old one by at most 1e-6 (engine units) is "no change"; any other value, including NaN,
//! is stored unclamped. A changed value is also remembered, for the application rather than
//! the document, keyed `<engine class>.<property>` unless a document is loading; a study
//! created from a script does not take remembered values.
//!
//! New objects are labelled `<default label>.<n>` from a counter per engine class that the
//! document keeps: a number is never given twice, even after its object is deleted or
//! renamed.
//!
//! Every document change runs as one transacted request: a snapshot of the asset is taken
//! first so that [`NestingAsset::undo`] restores the state before the request.

use std::collections::BTreeMap;

/// Inventory value meaning "unlimited".
pub const UNLIMITED_INVENTORY: i32 = i32::MAX;

/// Automatically detected kind of a nestable source.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum SourceKind {
    /// Sheet metal with a flat pattern (authored type 1).
    SheetMetalWithFlatPattern,
    /// A folded or plain body (authored type 2).
    Body,
    /// A sketch (authored type 3).
    Sketch,
}

impl SourceKind {
    /// The engine's component type number.
    #[must_use]
    pub fn type_number(self) -> i32 {
        match self {
            SourceKind::SheetMetalWithFlatPattern => 1,
            SourceKind::Body => 2,
            SourceKind::Sketch => 3,
        }
    }
}

/// A nestable source of the design (a component of the current design, or a shape of a
/// local data file).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NestSource {
    /// Source URL (unique).
    pub url: String,
    /// Label (`Source File.<n>`, numbered by the source class's counter when the source is
    /// first added; empty until then).
    #[serde(default)]
    pub label: String,
    /// Reference path of the first occurrence of the source component (`None` for a file
    /// shape that has no occurrence in this design).
    pub occurrence: Option<String>,
    /// Data file URL the shape came from (`None` for a design component).
    pub data_file: Option<String>,
    /// Material id.
    pub material_id: String,
    /// Detected kind.
    pub kind: SourceKind,
    /// Outline (closed polygon, mm) of the flat shape used for nesting.
    pub outline: Vec<(f64, f64)>,
    /// The shape's profile as it is cut (mm): every loop's lines and arcs, in the shape's own
    /// coordinates. Empty: the outline's edges.
    pub segments: Vec<NestSegment>,
    /// Default quantity of the shape.
    pub quantity: i32,
    /// The direction (radians) of the grain in the shape's own coordinates.
    #[serde(default)]
    pub grain: f64,
}

/// A segment of a shape's profile or of a placed result (points in mm).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum NestSegment {
    /// A straight line from `start` to `end`.
    #[serde(rename = "line")]
    Line {
        /// Start point.
        start: (f64, f64),
        /// End point.
        end: (f64, f64),
        /// Result layer the segment is cut on (1 when not given).
        #[serde(default = "first")]
        layer: i16,
        /// Pen (0: none, written as pen 1; 1 when not given).
        #[serde(default = "first")]
        pen: i16,
    },
    /// A circular arc about `center` from `start` to `end`; one whose ends meet is a whole
    /// circle.
    #[serde(rename = "arc")]
    Arc {
        /// Start point.
        start: (f64, f64),
        /// End point.
        end: (f64, f64),
        /// Centre.
        center: (f64, f64),
        /// Whether the arc turns clockwise from its start.
        clockwise: bool,
        /// Result layer the segment is cut on (1 when not given).
        #[serde(default = "first")]
        layer: i16,
        /// Pen (0: none, written as pen 1; 1 when not given).
        #[serde(default = "first")]
        pen: i16,
    },
    /// A sampled curve: straight runs from `start` through `points` to `end`.
    #[serde(rename = "spline")]
    Spline {
        /// Start point.
        start: (f64, f64),
        /// End point.
        end: (f64, f64),
        /// The points between, in order.
        points: Vec<(f64, f64)>,
        /// Result layer the segment is cut on (1 when not given).
        #[serde(default = "first")]
        layer: i16,
        /// Pen (0: none, written as pen 1; 1 when not given).
        #[serde(default = "first")]
        pen: i16,
    },
}

/// Layer and pen 1, which segments stored without them are given.
fn first() -> i16 {
    1
}

impl NestSegment {
    /// The start and end points.
    #[must_use]
    pub fn ends(&self) -> ((f64, f64), (f64, f64)) {
        match self {
            Self::Line { start, end, .. }
            | Self::Arc { start, end, .. }
            | Self::Spline { start, end, .. } => (*start, *end),
        }
    }

    /// The result layer it is cut on.
    #[must_use]
    pub fn layer(&self) -> i16 {
        match self {
            Self::Line { layer, .. } | Self::Arc { layer, .. } | Self::Spline { layer, .. } => {
                *layer
            }
        }
    }

    /// The segment run the other way.
    #[must_use]
    pub fn reversed(mut self) -> Self {
        match &mut self {
            Self::Line { start, end, .. } => std::mem::swap(start, end),
            Self::Arc {
                start,
                end,
                clockwise,
                ..
            } => {
                std::mem::swap(start, end);
                *clockwise = !*clockwise;
            }
            Self::Spline {
                start, end, points, ..
            } => {
                std::mem::swap(start, end);
                points.reverse();
            }
        }
        self
    }

    /// The segment placed by mirroring in the y axis when `mirrored`, turning by `angle`
    /// (radians) and moving by `(x, y)`; a mirrored arc turns the other way.
    #[must_use]
    pub fn placed(self, x: f64, y: f64, angle: f64, mirrored: bool) -> Self {
        let (sin, cos) = angle.sin_cos();
        let at = |(px, py): (f64, f64)| {
            let px = if mirrored { -px } else { px };
            (x + px * cos - py * sin, y + px * sin + py * cos)
        };
        match self {
            Self::Line {
                start,
                end,
                layer,
                pen,
            } => Self::Line {
                start: at(start),
                end: at(end),
                layer,
                pen,
            },
            Self::Arc {
                start,
                end,
                center,
                clockwise,
                layer,
                pen,
            } => Self::Arc {
                start: at(start),
                end: at(end),
                center: at(center),
                clockwise: clockwise != mirrored,
                layer,
                pen,
            },
            Self::Spline {
                start,
                end,
                points,
                layer,
                pen,
            } => Self::Spline {
                start: at(start),
                end: at(end),
                points: points.into_iter().map(at).collect(),
                layer,
                pen,
            },
        }
    }
}

/// The nesting extension of a material: the nest parameters nests of that material follow
/// while they do not override material parameters, and how its parts may be turned.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MaterialNesting {
    /// Frame width (mm).
    pub frame_width: f64,
    /// Item separation (mm).
    pub item_separation: f64,
    /// Grain orientation of the sheet (radians).
    pub grain_orientation: f64,
    /// The material has the same finish on both sides.
    pub double_sided: bool,
    /// Parts may be turned 90 degrees against the grain.
    pub grain_90: bool,
    /// Parts may be turned 180 degrees against the grain.
    pub grain_180: bool,
    /// Parts may be turned 270 degrees against the grain.
    pub grain_270: bool,
    /// Largest deviation from an allowed orientation (radians).
    pub max_deviation: f64,
    /// The step the deviation is tried in (radians).
    pub deviation_increment: f64,
}

impl Default for MaterialNesting {
    /// The extension a new material is given.
    fn default() -> Self {
        Self {
            frame_width: 10.0,
            item_separation: 5.0,
            grain_orientation: 0.0,
            double_sided: true,
            grain_90: true,
            grain_180: true,
            grain_270: true,
            max_deviation: 0.0,
            deviation_increment: 0.0,
        }
    }
}

/// What the material library keeps of a material beside what nesting needs.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct MaterialDetails {
    /// The name the material's id is made from (empty: its type).
    pub label: String,
    /// The id was entered by hand: it no longer follows the thickness.
    pub id_customized: bool,
    /// Category.
    pub category: String,
    /// Density.
    pub density: f64,
    /// Comment.
    pub comment: String,
    /// Nesting colour (`None`: not chosen yet).
    pub color: Option<[u8; 3]>,
}

impl Default for MaterialDetails {
    fn default() -> Self {
        Self {
            label: String::new(),
            id_customized: false,
            category: "Metal".into(),
            density: 0.1,
            comment: String::new(),
            color: None,
        }
    }
}

/// The form of a packaging.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PackagingForm {
    /// A sheet.
    #[default]
    Rectangular,
    /// A roll.
    Roll,
}

/// What the material library keeps of a packaging beside its size and cost.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct PackagingDetails {
    /// Form.
    pub form: PackagingForm,
    /// Comment.
    pub comment: String,
    /// Left trim (mm): how near the left edge of the sheet parts may be placed, when that is
    /// more than the frame width; likewise the other trims.
    pub left_trim: f64,
    /// Right trim (mm).
    pub right_trim: f64,
    /// Top trim (mm).
    pub top_trim: f64,
    /// Bottom trim (mm).
    pub bottom_trim: f64,
}

/// A material of the document.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NestMaterial {
    /// Material id (`<name> - <thickness>mm` unless customized).
    pub id: String,
    /// The name of the design material it was made for (matched with the thickness).
    #[serde(default)]
    pub material_type: String,
    /// Thickness (mm).
    pub thickness: f64,
    /// Nesting extension (`None`: nests of this material are never linked).
    pub nesting: Option<MaterialNesting>,
    /// What only the material library shows.
    #[serde(default)]
    pub details: MaterialDetails,
}

/// The type of a new material.
pub const DEFAULT_MATERIAL_TYPE: &str = "Generic";

/// The thickness (mm) of a new material.
pub const DEFAULT_MATERIAL_THICKNESS: f64 = 0.5;

/// A colour picked at random.
pub(super) fn random_color() -> [u8; 3] {
    let bytes = uuid::Uuid::new_v4().into_bytes();
    [bytes[0], bytes[1], bytes[2]]
}

impl NestMaterial {
    /// A material as it is before anything is entered.
    #[must_use]
    pub fn new_default() -> Self {
        let mut material = Self {
            id: String::new(),
            material_type: DEFAULT_MATERIAL_TYPE.into(),
            thickness: DEFAULT_MATERIAL_THICKNESS,
            nesting: Some(MaterialNesting::default()),
            details: MaterialDetails::default(),
        };
        material.update_id();
        material
    }

    /// Makes the id from the material's name and thickness (`<name> - <thickness>mm`, the
    /// thickness with six significant digits), unless it was entered by hand.
    pub fn update_id(&mut self) {
        if !self.details.id_customized {
            let name = if self.details.label.is_empty() {
                &self.material_type
            } else {
                &self.details.label
            };
            self.id = format!(
                "{name} - {}mm",
                crate::sim::format::format_g(self.thickness, 6)
            );
        }
    }
}

/// A packaging (sheet stock) of the document.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DocumentPackaging {
    /// Label (`Packaging.<n>`).
    pub name: String,
    /// Material id.
    pub material_id: String,
    /// Length (mm).
    pub length: f64,
    /// Width (mm).
    pub width: f64,
    /// Active packaging.
    pub is_active: bool,
    /// Cost of one sheet (unit as entered).
    pub cost: f64,
    /// Remnant value of one sheet (unit as entered).
    pub remnant_value: f64,
    /// What only the material library shows.
    #[serde(default)]
    pub details: PackagingDetails,
}

/// A packaging entry of a study or nest (key: name + material id).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PackagingEntry {
    /// Packaging label.
    pub name: String,
    /// Material id.
    pub material_id: String,
    /// Length (mm).
    pub length: f64,
    /// Width (mm).
    pub width: f64,
    /// Inventory ([`UNLIMITED_INVENTORY`] for unlimited).
    pub inventory: i32,
}

/// A component of a study.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StudyComponent {
    /// Source URL.
    pub url: String,
    /// Quantity override (`None`: the study default applies).
    pub quantity_override: Option<i32>,
    /// Authored component type (`None`: the detected type applies).
    pub authored_type: Option<i32>,
    /// Per-source job quantity.
    pub job_quantity: i32,
    /// Whether the nest may turn it 90, 180 and 270 degrees, where the material allows it too.
    #[serde(default = "any_turn")]
    pub may_turn: [bool; 3],
}

/// The turns a component is allowed when nothing else is said: all.
fn any_turn() -> [bool; 3] {
    [true; 3]
}

/// A placed item of a result sheet.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PlacedItem {
    /// Source URL (empty: none).
    pub url: String,
    /// Position (mm).
    pub position: (f64, f64, f64),
    /// Rotation about Z (radians).
    pub angle: f64,
    /// Mirrored (local X negated before the rotation).
    pub mirrored: bool,
}

/// A result sheet of a nest.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ResultSheet {
    /// Base label.
    pub label: String,
    /// Packaging name.
    pub packaging: String,
    /// Lower corner of the packaging box (mm).
    pub lower: (f64, f64, f64),
    /// Upper corner of the packaging box (mm).
    pub upper: (f64, f64, f64),
    /// Sheet thickness (mm).
    pub thickness: f64,
    /// Stack number (sheets cut together).
    pub stack: u32,
    /// Quantity of identical sheets.
    pub quantity: u32,
    /// Cost table: entry 1 sheet cost, entry 4 remnant value.
    pub costs: BTreeMap<i32, f64>,
    /// Placed items.
    pub items: Vec<PlacedItem>,
    /// Stored result file (the engine's text form of the sheet).
    pub result_file: String,
    /// The sheet's outline, the rest of it that can be kept and its trims, as marks.
    #[serde(default)]
    pub marks: Vec<NestSegment>,
    /// The margin (mm) it was nested with (`None`: a sheet saved without it).
    #[serde(default)]
    pub frame: Option<f64>,
    /// Whether its parts are pushed to the right and to the top (`None`: a sheet saved
    /// without it).
    #[serde(default)]
    pub pushed_to: Option<(bool, bool)>,
    /// The id of its manufacturing model.
    pub working_model: Option<String>,
    /// The model was made by command: synchronization leaves it as it is.
    #[serde(default)]
    pub model_by_command: bool,
}

impl ResultSheet {
    /// Stack × quantity × sheet cost.
    #[must_use]
    pub fn total_cost(&self) -> f64 {
        f64::from(self.stack) * f64::from(self.quantity) * self.cost(1)
    }

    /// Stack × quantity × (sheet cost − remnant value).
    #[must_use]
    pub fn total_nested_cost(&self) -> f64 {
        f64::from(self.stack) * f64::from(self.quantity) * self.single_nested_cost()
    }

    /// Sheet cost − remnant value, for one sheet.
    #[must_use]
    pub fn single_nested_cost(&self) -> f64 {
        self.cost(1) - self.cost(4)
    }

    fn cost(&self, key: i32) -> f64 {
        self.costs.get(&key).copied().unwrap_or(0.0)
    }
}

/// The report of a nest (engine units).
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NestReport {
    /// Actual efficiency (fraction).
    pub actual_efficiency: f64,
    /// Nesting efficiency (fraction).
    pub nesting_efficiency: f64,
    /// Actual remnant efficiency (fraction).
    pub actual_remnant_efficiency: f64,
    /// Nesting remnant efficiency (fraction).
    pub nesting_remnant_efficiency: f64,
    /// Nesting time (s).
    pub nesting_time: f64,
    /// Parts placed.
    pub number_of_parts: i32,
    /// Sheets used.
    pub number_of_sheets: i32,
    /// Remnants left.
    pub number_of_remnants: i32,
    /// Remnant area left (mm²).
    pub remnant_area_left: f64,
    /// Total cost.
    pub total_cost: f64,
    /// Total plate area (mm²).
    pub total_plate_area: f64,
    /// Total nested cost.
    pub total_nested_cost: f64,
    /// Total remnant cost.
    pub total_remnant_cost: f64,
}

/// The length and width (mm) of a new packaging.
pub const DEFAULT_PACKAGING: (f64, f64) = (1000.0, 500.0);

/// The cost of one sheet of a new packaging.
pub const DEFAULT_PACKAGING_COST: f64 = 1.0;

/// The properties of a new study (engine units), by engine name.
pub const STUDY_DEFAULTS: [(&str, f64); 12] = [
    ("maxRunTime", 300.0),
    ("minRunTime", 60.0),
    ("desiredYield", 0.0),
    ("cornerPosition", 0.0),
    ("requestedMinimization", 0.0),
    ("stackSize", 1.0),
    ("jobQuantity", 0.0),
    ("packagingUsageRule", 0.0),
    ("isAutoManageNests", 0.0),
    ("isAutoCreateModel", 0.0),
    ("isIncludeStock", 0.0),
    ("isShowPartOutline", 0.0),
];

/// Engine names of the nest properties a nest follows from its study while it does not
/// override study parameters.
pub const STUDY_LINKED: [&str; 5] = [
    "maxRunTime",
    "minRunTime",
    "desiredYield",
    "cornerPosition",
    "requestedMinimization",
];

/// Engine names of the nest properties a nest follows from its material while it does not
/// override material parameters.
pub const MATERIAL_LINKED: [&str; 2] = ["frameWidth", "itemSeparation"];

/// A nest (one material of a study).
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NestRecord {
    /// Label (`Nest.<n>`, numbered by the nest class's counter).
    #[serde(default)]
    pub label: String,
    /// Material id (`""`: no material).
    pub material_id: String,
    /// Properties (engine units), by engine name.
    pub props: BTreeMap<String, f64>,
    /// Comment.
    pub comment: String,
    /// Packaging entries.
    pub packagings: Vec<PackagingEntry>,
    /// Result sheets.
    pub sheets: Vec<ResultSheet>,
    /// Report (`None`: no statistics).
    pub report: Option<NestReport>,
    /// Engine compute status.
    pub compute_status: i32,
    /// Out of date.
    pub out_of_date: bool,
    /// The `autonest` flag of the nest's items.
    pub autonest: bool,
}

/// A nest study.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StudyRecord {
    /// Label (and object name).
    pub label: String,
    /// Properties (engine units), by engine name.
    pub props: BTreeMap<String, f64>,
    /// Comment.
    pub comment: String,
    /// Job quantities are one value for the whole study.
    pub single_job_quantity: bool,
    /// Components in add order.
    pub components: Vec<StudyComponent>,
    /// Packaging entries.
    pub packagings: Vec<PackagingEntry>,
    /// Nests (one per material).
    pub nests: Vec<NestRecord>,
    /// Engine compute status.
    pub compute_status: i32,
    /// Source URLs of the components left out of the nests.
    #[serde(default)]
    pub ignored_shapes: Vec<String>,
    /// Packagings (name, material id) taken out of the study: never used for its nests.
    #[serde(default)]
    pub ignored_packagings: Vec<(String, String)>,
}

impl StudyRecord {
    /// Number of result sheets over all nests.
    #[must_use]
    pub fn sheet_count(&self) -> usize {
        self.nests.iter().map(|n| n.sheets.len()).sum()
    }
}

/// The nesting asset of one document.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NestingAsset {
    /// The Manufacture workspace was activated on this design (nesting can be prepared).
    pub manufacture_ready: bool,
    /// The asset exists (created on first use).
    pub prepared: bool,
    /// Nestable sources.
    pub sources: Vec<NestSource>,
    /// Materials.
    pub materials: Vec<NestMaterial>,
    /// Document packagings.
    pub packagings: Vec<DocumentPackaging>,
    /// Studies in order.
    pub studies: Vec<StudyRecord>,
    /// The manufacturing models of result sheets, in the order they were made.
    #[serde(default)]
    pub sheet_models: Vec<super::sheet_model::SheetModel>,
    /// The last number given to a new object's label, per engine class.
    #[serde(default, deserialize_with = "stored_counters")]
    pub label_counters: BTreeMap<String, u32>,
    /// A document is loading (remembered values are not written).
    #[serde(skip)]
    pub loading: bool,
    /// Labels of the committed transactions, oldest first.
    #[serde(skip)]
    pub transactions: Vec<String>,
    #[serde(skip)]
    undo_stack: Vec<NestingAssetState>,
}

/// The materials before a material library edit, with the material id of each source.
type SavedMaterials = (Vec<NestMaterial>, Vec<(String, String)>);

#[derive(Clone, Debug, PartialEq)]
struct NestingAssetState {
    /// Only a material library edit saves them.
    materials: Option<SavedMaterials>,
    prepared: bool,
    studies: Vec<StudyRecord>,
    sheet_models: Vec<super::sheet_model::SheetModel>,
    packagings: Vec<DocumentPackaging>,
    label_counters: BTreeMap<String, u32>,
}

/// Result of writing a typed property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PropertyWrite {
    /// The value was stored.
    Changed,
    /// The value was within 1e-6 of the stored one.
    Unchanged,
}

/// The class a stored key names. Classes were once stored with three capitals before them and
/// under longer names.
pub(super) fn stored_class(key: &str) -> &str {
    let Some((head, rest)) = key.split_at_checked(3) else {
        return key;
    };
    if !head.bytes().all(|b| b.is_ascii_uppercase()) {
        return key;
    }
    match rest {
        "NestStudy" => "NestStudy",
        "NestFeature" => "Nest",
        "NestSourceFile" => "NestSource",
        "MatPackaging" => "Packaging",
        "MatMaterial" => "Material",
        _ => key,
    }
}

/// Reads the label counters, each under its class's present name.
fn stored_counters<'de, D: serde::Deserializer<'de>>(
    from: D,
) -> Result<BTreeMap<String, u32>, D::Error> {
    let stored: BTreeMap<String, u32> = serde::Deserialize::deserialize(from)?;
    let mut counters = BTreeMap::new();
    for (key, n) in stored {
        let counter = counters.entry(stored_class(&key).to_owned()).or_insert(0);
        *counter = n.max(*counter);
    }
    Ok(counters)
}

/// The values last written to each engine property, kept for the application (keyed
/// `<engine class>.<property>`) and persisted with the nesting settings.
pub fn remembered_values() -> std::sync::MutexGuard<'static, BTreeMap<String, f64>> {
    remembered_store()
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

/// Where [`remembered_values`] are kept.
type RememberedStore = std::sync::Mutex<BTreeMap<String, f64>>;

#[cfg(not(test))]
fn remembered_store() -> &'static RememberedStore {
    static VALUES: RememberedStore = std::sync::Mutex::new(BTreeMap::new());
    &VALUES
}

/// Every test, which has a thread of its own, starts with nothing remembered.
#[cfg(test)]
fn remembered_store() -> &'static RememberedStore {
    thread_local! {
        static VALUES: &'static RememberedStore = Box::leak(Box::default());
    }
    VALUES.with(|v| *v)
}

/// Writes a double property with the engine's no-change rule.
pub fn write_double(
    props: &mut BTreeMap<String, f64>,
    loading: bool,
    class: &str,
    name: &str,
    value: f64,
) -> PropertyWrite {
    let old = props.get(name).copied();
    if let Some(old) = old
        && (value - old).abs() <= 1e-6
    {
        return PropertyWrite::Unchanged;
    }
    props.insert(name.to_string(), value);
    if !loading {
        remembered_values().insert(format!("{class}.{name}"), value);
        super::settings::persist();
    }
    PropertyWrite::Changed
}

impl NestingAsset {
    /// Runs one transacted request: the asset state is saved for undo, `f` runs, and the
    /// transaction is recorded when `f` reports success (otherwise the state is restored).
    pub fn transact<T>(
        &mut self,
        label: &str,
        f: impl FnOnce(&mut NestingAsset) -> Option<T>,
    ) -> Option<T> {
        self.transact_saving(label, None, f)
    }

    /// [`Self::transact`] for an edit of the materials, which are saved for undo too.
    pub(super) fn transact_materials<T>(
        &mut self,
        label: &str,
        f: impl FnOnce(&mut NestingAsset) -> Option<T>,
    ) -> Option<T> {
        let ids = |s: &NestSource| (s.url.clone(), s.material_id.clone());
        let materials = (
            self.materials.clone(),
            self.sources.iter().map(ids).collect(),
        );
        self.transact_saving(label, Some(materials), f)
    }

    fn transact_saving<T>(
        &mut self,
        label: &str,
        materials: Option<SavedMaterials>,
        f: impl FnOnce(&mut NestingAsset) -> Option<T>,
    ) -> Option<T> {
        let saved = NestingAssetState {
            materials,
            prepared: self.prepared,
            studies: self.studies.clone(),
            sheet_models: self.sheet_models.clone(),
            packagings: self.packagings.clone(),
            label_counters: self.label_counters.clone(),
        };
        match f(self) {
            Some(v) => {
                self.undo_stack.push(saved);
                self.transactions.push(label.to_string());
                Some(v)
            }
            None => {
                self.restore(saved);
                None
            }
        }
    }

    /// Puts a saved state back. The materials of sources that came after a material library
    /// edit was made are kept with their sources.
    fn restore(&mut self, saved: NestingAssetState) {
        self.prepared = saved.prepared;
        self.studies = saved.studies;
        self.sheet_models = saved.sheet_models;
        self.packagings = saved.packagings;
        self.label_counters = saved.label_counters;
        let Some((materials, ids)) = saved.materials else {
            return;
        };
        let later = std::mem::replace(&mut self.materials, materials);
        for source in &mut self.sources {
            if let Some((_, id)) = ids.iter().find(|(url, _)| *url == source.url) {
                source.material_id.clone_from(id);
            } else if !self.materials.iter().any(|m| m.id == source.material_id)
                && let Some(m) = later.iter().find(|m| m.id == source.material_id)
            {
                self.materials.push(m.clone());
            }
        }
    }

    /// Number of undoable steps.
    #[must_use]
    pub fn undo_depth(&self) -> usize {
        self.undo_stack.len()
    }

    /// Undoes the last transaction; false when there is none.
    pub fn undo(&mut self) -> bool {
        match self.undo_stack.pop() {
            Some(s) => {
                self.restore(s);
                self.transactions.pop();
                true
            }
            None => false,
        }
    }

    /// The source with a URL.
    #[must_use]
    pub fn source(&self, url: &str) -> Option<&NestSource> {
        self.sources.iter().find(|s| s.url == url)
    }

    /// The material with an id.
    #[must_use]
    pub fn material(&self, id: &str) -> Option<&NestMaterial> {
        self.materials.iter().find(|m| m.id == id)
    }

    /// Index of the first study whose label equals `name` exactly.
    #[must_use]
    pub fn study_index_by_name(&self, name: &str) -> Option<usize> {
        self.studies.iter().position(|s| s.label == name)
    }

    /// The label of a new object of an engine class: its default label and the class's
    /// next number. A class not yet counted in the asset (one saved before labels were
    /// counted) starts after the largest number its objects' labels already carry.
    pub fn next_label(&mut self, class: &str, default_label: &str) -> String {
        let n = self.label_counter(class, default_label);
        *n += 1;
        format!("{default_label}.{n}")
    }

    /// The last number given to a label of an engine class (see [`Self::next_label`]).
    pub(super) fn label_counter(&mut self, class: &str, default_label: &str) -> &mut u32 {
        if !self.label_counters.contains_key(class) {
            let prefix = format!("{default_label}.");
            let used = self
                .labels_of(class)
                .filter_map(|l| l.strip_prefix(&prefix)?.parse::<u32>().ok())
                .max()
                .unwrap_or(0);
            self.label_counters.insert(class.to_string(), used);
        }
        self.label_counters.entry(class.to_string()).or_insert(0)
    }

    /// The labels of the asset's objects of an engine class.
    fn labels_of(&self, class: &str) -> Box<dyn Iterator<Item = &str> + '_> {
        match class {
            "NestStudy" => Box::new(self.studies.iter().map(|s| s.label.as_str())),
            "Nest" => Box::new(
                self.studies
                    .iter()
                    .flat_map(|s| &s.nests)
                    .map(|n| n.label.as_str()),
            ),
            "NestSource" => Box::new(self.sources.iter().map(|s| s.label.as_str())),
            "Packaging" => Box::new(self.packagings.iter().map(|p| p.name.as_str())),
            "Material" => Box::new(self.materials.iter().map(|m| m.details.label.as_str())),
            _ => Box::new(std::iter::empty()),
        }
    }

    /// Adds a material with a default packaging: a 1000 × 500 mm sheet costing 1, active,
    /// labelled `Packaging.<n>`. A material without a colour is given one at random.
    pub fn add_material(&mut self, mut material: NestMaterial) {
        self.add_default_packaging(&material.id);
        // every material made takes a number, also one named after a design material
        self.next_label("Material", "Material");
        material.details.color.get_or_insert_with(random_color);
        self.materials.push(material);
    }

    /// Sets the document up for nesting, the first time: it is given its default stock, a
    /// material of the default type and thickness with a default packaging.
    pub fn initialize(&mut self) {
        if !self.manufacture_ready {
            self.add_material(NestMaterial::new_default());
            self.manufacture_ready = true;
        }
    }

    /// Adds a material's default packaging, a 1000 × 500 mm sheet costing 1, active,
    /// labelled `Packaging.<n>`; returns its index.
    fn add_default_packaging(&mut self, material_id: &str) -> usize {
        let name = self.next_label("Packaging", "Packaging");
        self.packagings.push(DocumentPackaging {
            name,
            material_id: material_id.into(),
            length: DEFAULT_PACKAGING.0,
            width: DEFAULT_PACKAGING.1,
            is_active: true,
            cost: DEFAULT_PACKAGING_COST,
            remnant_value: 0.0,
            details: PackagingDetails::default(),
        });
        self.packagings.len() - 1
    }

    /// Follows nested shapes whose material changed, given as (source URL, old material id,
    /// new material id), in each study that manages its nests. A shape that was in the nest
    /// of its old material moves to the nest of its new one; when the study has none, a new
    /// nest is added, uncalculated, with the study's settings and the material's first
    /// active packaging at unlimited inventory (a new default packaging when it has none).
    /// The nest it left is removed when no shape is left in it; otherwise it, like the nest
    /// it joined, is out of date.
    pub(super) fn move_to_material_nests(&mut self, moved: &[(String, String, String)]) {
        for s in 0..self.studies.len() {
            if self.studies[s].props.get("isAutoManageNests") != Some(&1.0) {
                continue;
            }
            for (i, (url, old, new)) in moved.iter().enumerate() {
                let study = &self.studies[s];
                if study.ignored_shapes.contains(url)
                    || !study.components.iter().any(|c| c.url == *url)
                    || !study.nests.iter().any(|n| n.material_id == *old)
                {
                    continue;
                }
                match study.nests.iter().position(|n| n.material_id == *new) {
                    Some(n) => self.studies[s].nests[n].out_of_date = true,
                    None => {
                        let nest = self.material_change_nest(s, new);
                        self.studies[s].nests.push(nest);
                    }
                }
                // Shapes are moved one at a time: one still to move in this batch is still in
                // the nest of its old material.
                let study = &self.studies[s];
                let nested = |u: &String| {
                    !study.ignored_shapes.contains(u)
                        && study.components.iter().any(|c| c.url == *u)
                };
                let left = study
                    .components
                    .iter()
                    .filter(|c| !study.ignored_shapes.contains(&c.url))
                    .filter_map(|c| self.source(&c.url))
                    .any(|source| source.material_id == *old)
                    || moved[i + 1..].iter().any(|(u, o, _)| o == old && nested(u));
                let nests = &mut self.studies[s].nests;
                if left {
                    for nest in nests.iter_mut().filter(|n| n.material_id == *old) {
                        nest.out_of_date = true;
                    }
                } else {
                    nests.retain(|n| n.material_id != *old);
                }
            }
            self.label_new_nests(s);
        }
    }

    /// The nest a study makes for a material a nested shape changed to.
    fn material_change_nest(&mut self, study: usize, material_id: &str) -> NestRecord {
        let index = match self
            .packagings
            .iter()
            .position(|p| p.is_active && p.material_id == material_id)
        {
            Some(i) => i,
            None => self.add_default_packaging(material_id),
        };
        let p = &self.packagings[index];
        let entry = PackagingEntry {
            name: p.name.clone(),
            material_id: p.material_id.clone(),
            length: p.length,
            width: p.width,
            inventory: UNLIMITED_INVENTORY,
        };
        let study = &mut self.studies[study];
        if !study
            .packagings
            .iter()
            .any(|q| q.name == entry.name && q.material_id == entry.material_id)
        {
            study.packagings.push(entry.clone());
        }
        NestRecord {
            label: String::new(),
            material_id: material_id.into(),
            props: study.props.clone(),
            comment: String::new(),
            packagings: vec![entry],
            sheets: Vec::new(),
            report: None,
            compute_status: 3,
            out_of_date: true,
            autonest: false,
        }
    }

    /// Creates a nest study of every source at its own quantity, with the study defaults,
    /// labelled `Nesting Study.<n>` by the class's counter, as a script does; returns its
    /// index. See [`Self::create_study_with`].
    pub fn create_study(&mut self) -> Option<usize> {
        self.create_study_with(false, |_| {})
    }

    /// Creates a nest study of every source at its own quantity, labelled
    /// `Nesting Study.<n>` by the class's counter, and lets `edit` change it before it is
    /// added; returns its index. The study uses the active packagings of its sources'
    /// materials, in document order, with unlimited inventory, and has a nest, not yet
    /// calculated, for each of those materials. A study made from the Create Nest Study
    /// command (`from_command`) takes the values remembered for the application and manages
    /// its nests automatically; one made by a script takes the defaults. After `edit`, a study
    /// that manages its nests keeps one nest for each material of the shapes it nests; then,
    /// for the command, each nest takes its material's packagings in the study's order and a
    /// nest left with none is removed. The asset is prepared first; `None` when it cannot be.
    pub fn create_study_with(
        &mut self,
        from_command: bool,
        edit: impl FnOnce(&mut StudyRecord),
    ) -> Option<usize> {
        self.prepare().ok()?;
        self.transact("Create Nest Study", |a| {
            let label = a.next_label("NestStudy", "Nesting Study");
            let mut props: BTreeMap<String, f64> = STUDY_DEFAULTS
                .iter()
                .map(|&(name, value)| (name.to_string(), value))
                .collect();
            if from_command {
                let remembered = remembered_values();
                for (name, value) in &mut props {
                    if let Some(v) = remembered.get(&format!("NestStudy.{name}")) {
                        *value = *v;
                    }
                }
                props.insert("isAutoManageNests".into(), 1.0);
            }
            // Sources are listed material by material: each material in the order its first
            // source comes, its sources in their own order.
            let mut order: Vec<&str> = Vec::new();
            for s in &a.sources {
                if !order.contains(&s.material_id.as_str()) {
                    order.push(&s.material_id);
                }
            }
            let mut listed: Vec<&NestSource> = a.sources.iter().collect();
            listed.sort_by_key(|s| order.iter().position(|m| *m == s.material_id));
            let components = listed
                .into_iter()
                .map(|s| StudyComponent {
                    url: s.url.clone(),
                    quantity_override: None,
                    authored_type: None,
                    job_quantity: 1,
                    may_turn: any_turn(),
                })
                .collect();
            let packagings = a
                .packagings
                .iter()
                .filter(|p| p.is_active && a.sources.iter().any(|s| s.material_id == p.material_id))
                .map(|p| PackagingEntry {
                    name: p.name.clone(),
                    material_id: p.material_id.clone(),
                    length: p.length,
                    width: p.width,
                    inventory: UNLIMITED_INVENTORY,
                })
                .collect();
            let mut study = StudyRecord {
                label,
                props,
                comment: String::new(),
                single_job_quantity: true,
                components,
                packagings,
                nests: Vec::new(),
                compute_status: 0,
                ignored_shapes: Vec::new(),
                ignored_packagings: Vec::new(),
            };
            a.add_missing_nests(&mut study).ok()?;
            a.label_nests(&mut study.nests);
            edit(&mut study);
            if study.props.get("isAutoManageNests") == Some(&1.0) {
                let nested: Vec<&str> = study
                    .components
                    .iter()
                    .filter(|c| !study.ignored_shapes.contains(&c.url))
                    .filter_map(|c| a.source(&c.url))
                    .map(|s| s.material_id.as_str())
                    .collect();
                study
                    .nests
                    .retain(|n| nested.contains(&n.material_id.as_str()));
                a.add_missing_nests(&mut study).ok()?;
            }
            if from_command {
                // the command's packaging edits are each nest's list, in the study's order;
                // a nest left with none is removed
                for nest in &mut study.nests {
                    nest.packagings = study
                        .packagings
                        .iter()
                        .filter(|p| p.material_id == nest.material_id)
                        .cloned()
                        .collect();
                }
                study.nests.retain(|n| !n.packagings.is_empty());
            }
            a.studies.push(study);
            let index = a.studies.len() - 1;
            a.label_new_nests(index);
            Some(index)
        })
    }

    /// Labels the study's nests that have no label yet, in order, by the nest class's
    /// counter.
    pub(super) fn label_new_nests(&mut self, study: usize) {
        let mut nests = std::mem::take(&mut self.studies[study].nests);
        self.label_nests(&mut nests);
        self.studies[study].nests = nests;
    }

    fn label_nests(&mut self, nests: &mut [NestRecord]) {
        for nest in nests.iter_mut().filter(|n| n.label.is_empty()) {
            nest.label = self.next_label("Nest", "Nest");
        }
    }

    /// Prepares nesting for the document: fails when the Manufacture workspace was never
    /// activated; otherwise the asset exists afterwards.
    ///
    /// # Errors
    /// A reason when nesting cannot be prepared.
    pub fn prepare(&mut self) -> Result<(), String> {
        if !self.manufacture_ready {
            return Err("the Manufacture workspace has not been activated on this design".into());
        }
        self.prepared = true;
        Ok(())
    }

    /// The value a nest property reports: the linked source while the link is active (study
    /// for [`STUDY_LINKED`] unless study parameters are overridden, the material's nesting
    /// extension for [`MATERIAL_LINKED`] unless material parameters are overridden),
    /// otherwise the nest's own value.
    #[must_use]
    pub fn nest_property(&self, study: usize, nest: usize, name: &str) -> f64 {
        let s = &self.studies[study];
        let n = &s.nests[nest];
        let own = n.props.get(name).copied().unwrap_or(0.0);
        if MATERIAL_LINKED.contains(&name)
            && n.props.get("overrideMaterialParams") != Some(&1.0)
            && let Some(ext) = self.material(&n.material_id).and_then(|m| m.nesting)
        {
            return if name == "frameWidth" {
                ext.frame_width
            } else {
                ext.item_separation
            };
        }
        if STUDY_LINKED.contains(&name) && n.props.get("overrideNestStudyParams") != Some(&1.0) {
            return s.props.get(name).copied().unwrap_or(own);
        }
        own
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_placed_arc_turns_the_other_way_when_mirrored() {
        let arc = NestSegment::Arc {
            start: (1., 0.),
            end: (0., 1.),
            center: (0., 0.),
            clockwise: false,
            layer: 2,
            pen: 3,
        };
        assert_eq!(
            arc.clone().placed(10., 20., 0., true),
            NestSegment::Arc {
                start: (9., 20.),
                end: (10., 21.),
                center: (10., 20.),
                clockwise: true,
                layer: 2,
                pen: 3,
            }
        );
        assert_eq!(
            arc.placed(10., 20., 0., false),
            NestSegment::Arc {
                start: (11., 20.),
                end: (10., 21.),
                center: (10., 20.),
                clockwise: false,
                layer: 2,
                pen: 3,
            }
        );
    }

    #[test]
    fn a_placed_spline_moves_every_point() {
        let spline = NestSegment::Spline {
            start: (1., 0.),
            end: (0., 1.),
            points: vec![(1., 1.)],
            layer: 2,
            pen: 3,
        };
        assert_eq!(
            spline.placed(10., 20., std::f64::consts::FRAC_PI_2, true),
            NestSegment::Spline {
                start: (10., 19.),
                end: (9., 20.),
                points: vec![(9., 19.)],
                layer: 2,
                pen: 3,
            }
        );
    }

    #[test]
    fn segments_saved_without_a_layer_or_pen_are_on_layer_1_with_pen_1() {
        let s: NestSegment =
            serde_json::from_str(r#"{"line":{"start":[0.0,0.0],"end":[1.0,0.0]}}"#).unwrap();
        assert_eq!(
            s,
            NestSegment::Line {
                start: (0., 0.),
                end: (1., 0.),
                layer: 1,
                pen: 1,
            }
        );
    }

    #[test]
    fn double_writes_ignore_tiny_changes_and_remember_values() {
        let mut props = BTreeMap::new();
        assert_eq!(
            write_double(&mut props, false, "NestStudy", "desiredYield", 0.5),
            PropertyWrite::Changed
        );
        assert_eq!(
            write_double(&mut props, false, "NestStudy", "desiredYield", 0.5 + 0.9e-6),
            PropertyWrite::Unchanged
        );
        assert_eq!(props["desiredYield"], 0.5);
        assert_eq!(remembered_values()["NestStudy.desiredYield"], 0.5);
        // A difference of exactly 1e-6 is still no change.
        let mut p2 = BTreeMap::from([("frameWidth".to_string(), 0.0)]);
        assert_eq!(
            write_double(&mut p2, false, "Nest", "frameWidth", 1e-6),
            PropertyWrite::Unchanged
        );
        assert_eq!(
            write_double(&mut props, true, "NestStudy", "desiredYield", f64::NAN),
            PropertyWrite::Changed
        );
        assert!(props["desiredYield"].is_nan());
        assert_eq!(remembered_values()["NestStudy.desiredYield"], 0.5);
        assert_eq!(
            write_double(&mut props, false, "NestStudy", "desiredYield", 7.0),
            PropertyWrite::Changed
        );
        assert_eq!(props["desiredYield"], 7.0);
    }

    #[test]
    fn transactions_undo_and_roll_back_failures() {
        let mut a = NestingAsset {
            manufacture_ready: true,
            ..Default::default()
        };
        assert!(a.prepare().is_ok());
        let r = a.transact("create", |a| {
            a.studies.push(StudyRecord {
                label: "S".into(),
                props: BTreeMap::new(),
                comment: String::new(),
                single_job_quantity: true,
                components: vec![],
                packagings: vec![],
                nests: vec![],
                compute_status: 0,
                ignored_shapes: vec![],
                ignored_packagings: vec![],
            });
            Some(())
        });
        assert!(r.is_some());
        let r: Option<()> = a.transact("fail", |a| {
            a.studies.clear();
            None
        });
        assert!(r.is_none());
        assert_eq!(a.studies.len(), 1);
        assert_eq!(a.undo_depth(), 1);
        assert!(a.undo());
        assert!(a.studies.is_empty());
        assert!(!a.undo());
    }

    #[test]
    fn prepare_needs_the_manufacture_workspace() {
        let mut a = NestingAsset::default();
        assert!(a.prepare().is_err());
        assert!(!a.prepared);
    }

    #[test]
    fn sheet_cost_formulas() {
        let s = ResultSheet {
            label: "S".into(),
            packaging: "P".into(),
            lower: (0.0, 0.0, 0.0),
            upper: (1.0, 1.0, 0.0),
            thickness: 1.0,
            stack: 2,
            quantity: 3,
            costs: BTreeMap::from([(1, 10.0), (4, 2.5)]),
            items: vec![],
            result_file: String::new(),
            marks: Vec::new(),
            frame: None,
            pushed_to: None,
            working_model: None,
            model_by_command: false,
        };
        assert_eq!(s.total_cost(), 60.0);
        assert_eq!(s.single_nested_cost(), 7.5);
        assert_eq!(s.total_nested_cost(), 45.0);
    }

    #[test]
    fn a_new_study_takes_every_source_with_the_defaults() {
        let mut a = NestingAsset::default();
        assert_eq!(a.create_study(), None);
        a.manufacture_ready = true;
        for url in ["a", "b"] {
            a.sources.push(NestSource {
                label: String::new(),
                url: url.into(),
                occurrence: None,
                data_file: None,
                material_id: "m".into(),
                kind: SourceKind::Body,
                outline: vec![(0., 0.), (1., 0.), (1., 1.)],
                segments: Vec::new(),
                quantity: 2,
                grain: 0.0,
            });
        }
        // the active packagings of the sources' materials, in document order
        for (id, t) in [("other", 1.0), ("m", 2.0)] {
            a.add_material(NestMaterial {
                id: id.into(),
                material_type: id.into(),
                thickness: t,
                nesting: None,
                details: MaterialDetails::default(),
            });
        }
        let mut idle = a.packagings[1].clone();
        idle.name = "Packaging.3".into();
        idle.is_active = false;
        a.packagings.push(idle);
        // a value remembered for the application is not taken by a study made by a script
        remembered_values().insert("NestStudy.minRunTime".into(), 90.0);
        assert_eq!(a.create_study(), Some(0));
        let s = &a.studies[0];
        assert_eq!(
            s.packagings,
            [PackagingEntry {
                name: "Packaging.2".into(),
                material_id: "m".into(),
                length: 1000.0,
                width: 500.0,
                inventory: UNLIMITED_INVENTORY,
            }]
        );
        for flag in [
            "isAutoManageNests",
            "isAutoCreateModel",
            "isIncludeStock",
            "isShowPartOutline",
        ] {
            assert_eq!(s.props[flag], 0.0);
        }
        assert!(s.ignored_shapes.is_empty() && s.ignored_packagings.is_empty());
        assert_eq!(s.label, "Nesting Study.1");
        assert_eq!(
            s.components
                .iter()
                .map(|c| c.url.as_str())
                .collect::<Vec<_>>(),
            ["a", "b"]
        );
        assert!(s.components.iter().all(|c| c.quantity_override.is_none()));
        assert_eq!(s.props["maxRunTime"], 300.0);
        assert_eq!(s.props["minRunTime"], 60.0);
        assert_eq!(s.props["stackSize"], 1.0);
        assert!(s.single_job_quantity && a.prepared);
        // the class's counter numbers the label, whatever the labels in use
        a.studies[0].label = "Nesting Study.4".into();
        assert_eq!(a.create_study(), Some(1));
        assert_eq!(a.studies[1].label, "Nesting Study.2");
        // a deleted study's number is not given again; undoing a creation takes its back
        a.studies.pop();
        assert_eq!(a.create_study(), Some(1));
        assert_eq!(a.studies[1].label, "Nesting Study.3");
        assert!(a.undo());
        assert_eq!(a.studies.len(), 1);
        assert_eq!(a.create_study(), Some(1));
        assert_eq!(a.studies[1].label, "Nesting Study.3");
    }

    #[test]
    fn an_asset_saved_without_counters_numbers_on_from_its_labels() {
        let mut a = NestingAsset {
            manufacture_ready: true,
            ..Default::default()
        };
        for (url, material) in [("a", "m"), ("b", "n")] {
            a.sources.push(NestSource {
                label: if url == "a" {
                    "Source File.4".into()
                } else {
                    String::new()
                },
                url: url.into(),
                occurrence: None,
                data_file: None,
                material_id: material.into(),
                kind: SourceKind::Body,
                outline: vec![(0., 0.), (1., 0.), (1., 1.)],
                segments: Vec::new(),
                quantity: 1,
                grain: 0.0,
            });
        }
        for (id, t) in [("m", 1.0), ("n", 2.0)] {
            a.add_material(NestMaterial {
                id: id.into(),
                material_type: id.into(),
                thickness: t,
                nesting: None,
                details: MaterialDetails::default(),
            });
        }
        a.create_study().unwrap();
        // as an earlier version saved it: labels, no counters
        let mut text: serde_json::Value = serde_json::to_value(&a).unwrap();
        text.as_object_mut().unwrap().remove("label_counters");
        let study = &mut text["studies"][0];
        study["label"] = "Nesting Study.3".into();
        study["nests"][0]["label"] = "Nest.7".into();
        study["nests"][1]["label"] = "Nest.x".into();
        text["packagings"][1]["name"] = "Packaging.5".into();
        let mut b: NestingAsset = serde_json::from_value(text).unwrap();
        assert!(b.label_counters.is_empty());
        let made = b.create_study().unwrap();
        assert_eq!(b.studies[made].label, "Nesting Study.4");
        let nests: Vec<&str> = b.studies[made]
            .nests
            .iter()
            .map(|n| n.label.as_str())
            .collect();
        assert_eq!(nests, ["Nest.8", "Nest.9"]);
        b.add_material(NestMaterial {
            id: "p".into(),
            material_type: "p".into(),
            thickness: 3.,
            nesting: None,
            details: MaterialDetails::default(),
        });
        assert_eq!(b.packagings[2].name, "Packaging.6");
        assert_eq!(b.next_label("NestSource", "Source File"), "Source File.5");
        // an unknown class, and a counted class, are plain counters
        assert_eq!(b.next_label("Other", "Nesting Study"), "Nesting Study.1");
        b.label_counters.insert("NestStudy".into(), 1);
        assert_eq!(
            b.next_label("NestStudy", "Nesting Study"),
            "Nesting Study.2"
        );
    }

    #[test]
    fn a_managed_study_follows_a_shape_to_its_new_material() {
        let mut a = NestingAsset {
            manufacture_ready: true,
            ..Default::default()
        };
        for (url, material) in [("a", "m"), ("b", "m"), ("c", "m")] {
            a.sources.push(NestSource {
                label: String::new(),
                url: url.into(),
                occurrence: None,
                data_file: None,
                material_id: material.into(),
                kind: SourceKind::Body,
                outline: vec![(0., 0.), (1., 0.), (1., 1.)],
                segments: Vec::new(),
                quantity: 1,
                grain: 0.0,
            });
        }
        for (id, t) in [("m", 1.0), ("n", 2.0), ("o", 3.0)] {
            a.add_material(NestMaterial {
                id: id.into(),
                material_type: id.into(),
                thickness: t,
                nesting: None,
                details: MaterialDetails::default(),
            });
        }
        // a second, active, packaging for n: the first is the one a new nest takes
        let mut second = a.packagings[1].clone();
        second.name = "n second".into();
        a.packagings.push(second);
        // o has no active packaging
        a.packagings[2].is_active = false;
        let managed = a
            .create_study_with(true, |s| s.ignored_shapes.push("c".into()))
            .unwrap();
        let fixed = a.create_study().unwrap();
        let fixed_before = a.studies[fixed].clone();
        let moved = |a: &mut NestingAsset, url: &str, old: &str, new: &str| {
            a.sources
                .iter_mut()
                .find(|s| s.url == url)
                .unwrap()
                .material_id = new.into();
            a.move_to_material_nests(&[(url.into(), old.into(), new.into())]);
        };
        let materials = |a: &NestingAsset| {
            a.studies[managed]
                .nests
                .iter()
                .map(|n| (n.label.clone(), n.material_id.clone(), n.out_of_date))
                .collect::<Vec<_>>()
        };
        assert_eq!(
            materials(&a),
            [("Nest.1".to_string(), "m".to_string(), true)]
        );
        a.studies[managed].nests[0].out_of_date = false;
        // a left-out shape is not followed
        let before = a.studies[managed].clone();
        moved(&mut a, "c", "m", "n");
        assert_eq!(a.studies[managed], before);
        // a shape moves to a new nest of its new material; the nest it left keeps a shape
        moved(&mut a, "a", "m", "n");
        assert_eq!(
            materials(&a),
            [
                ("Nest.1".to_string(), "m".to_string(), true),
                ("Nest.3".to_string(), "n".to_string(), true)
            ]
        );
        let new = &a.studies[managed].nests[1];
        assert_eq!(new.props, a.studies[managed].props);
        assert!(new.sheets.is_empty() && new.compute_status == 3);
        let entry = |name: &str, material: &str| PackagingEntry {
            name: name.into(),
            material_id: material.into(),
            length: DEFAULT_PACKAGING.0,
            width: DEFAULT_PACKAGING.1,
            inventory: UNLIMITED_INVENTORY,
        };
        assert_eq!(new.packagings, [entry("Packaging.2", "n")]);
        assert!(
            a.studies[managed]
                .packagings
                .contains(&entry("Packaging.2", "n"))
        );
        // a study that does not manage its nests is left as it is
        assert_eq!(a.studies[fixed], fixed_before);
        // the last shape leaving a nest removes it; the nest it joins is out of date
        a.studies[managed].nests[1].out_of_date = false;
        moved(&mut a, "b", "m", "n");
        assert_eq!(
            materials(&a),
            [("Nest.3".to_string(), "n".to_string(), true)]
        );
        // a material with no active packaging gets a new default one
        let count = a.packagings.len();
        moved(&mut a, "b", "n", "o");
        assert_eq!(a.packagings.len(), count + 1);
        let made = a.packagings.last().unwrap();
        assert!(made.is_active && made.material_id == "o" && made.name == "Packaging.4");
        assert_eq!(
            a.studies[managed].nests[1].packagings,
            [entry("Packaging.4", "o")]
        );
        assert_eq!(a.studies[managed].nests[1].label, "Nest.4");
        // a shape whose old material has no nest is not followed
        for nest in &mut a.studies[managed].nests {
            nest.out_of_date = false;
        }
        let before = a.studies[managed].clone();
        a.sources
            .iter_mut()
            .find(|s| s.url == "a")
            .unwrap()
            .material_id = "o".into();
        a.move_to_material_nests(&[("a".into(), "m".into(), "o".into())]);
        assert_eq!(a.studies[managed], before);
        // a material's nest made again lists its packaging in the study once
        a.sources
            .iter_mut()
            .find(|s| s.url == "a")
            .unwrap()
            .material_id = "n".into();
        moved(&mut a, "a", "n", "o");
        assert_eq!(
            materials(&a),
            [("Nest.4".to_string(), "o".to_string(), true)]
        );
        moved(&mut a, "a", "o", "n");
        assert_eq!(a.studies[managed].nests[1].label, "Nest.5");
        let listed = a.studies[managed]
            .packagings
            .iter()
            .filter(|p| p.name == "Packaging.2")
            .count();
        assert_eq!(listed, 1);
    }

    #[test]
    fn shapes_moved_in_one_synchronization_each_reach_the_nest_of_their_material() {
        let mut a = NestingAsset {
            manufacture_ready: true,
            ..Default::default()
        };
        for url in ["a", "b"] {
            a.sources.push(NestSource {
                label: String::new(),
                url: url.into(),
                occurrence: None,
                data_file: None,
                material_id: "m".into(),
                kind: SourceKind::Body,
                outline: vec![(0., 0.), (1., 0.), (1., 1.)],
                segments: Vec::new(),
                quantity: 1,
                grain: 0.0,
            });
        }
        for (id, t) in [("m", 4.0), ("n", 6.0), ("o", 8.0)] {
            a.add_material(NestMaterial {
                id: id.into(),
                material_type: id.into(),
                thickness: t,
                nesting: None,
                details: MaterialDetails::default(),
            });
        }
        let s = a.create_study_with(true, |_| {}).unwrap();
        // both shapes leave the 4 mm material before either is followed
        a.sources[0].material_id = "n".into();
        a.sources[1].material_id = "o".into();
        a.move_to_material_nests(&[
            ("a".into(), "m".into(), "n".into()),
            ("b".into(), "m".into(), "o".into()),
        ]);
        let nests: Vec<_> = a.studies[s]
            .nests
            .iter()
            .map(|n| (n.material_id.as_str(), n.out_of_date))
            .collect();
        assert_eq!(nests, [("n", true), ("o", true)]);
    }

    #[test]
    fn a_new_study_lists_its_sources_material_by_material() {
        let mut a = NestingAsset {
            manufacture_ready: true,
            ..Default::default()
        };
        for (url, material) in [("a", "m"), ("b", "n"), ("c", "m"), ("d", "n"), ("e", "o")] {
            a.sources.push(NestSource {
                label: String::new(),
                url: url.into(),
                occurrence: None,
                data_file: None,
                material_id: material.into(),
                kind: SourceKind::Body,
                outline: vec![(0., 0.), (1., 0.), (1., 1.)],
                segments: Vec::new(),
                quantity: 1,
                grain: 0.0,
            });
        }
        let s = a.create_study().unwrap();
        let urls: Vec<_> = a.studies[s]
            .components
            .iter()
            .map(|c| c.url.as_str())
            .collect();
        assert_eq!(urls, ["a", "c", "b", "d", "e"]);
    }

    #[test]
    fn a_study_comes_with_a_nest_for_each_material() {
        let mut a = NestingAsset {
            manufacture_ready: true,
            ..Default::default()
        };
        for (url, material) in [("a", "m"), ("b", "n"), ("c", "m")] {
            a.sources.push(NestSource {
                label: String::new(),
                url: url.into(),
                occurrence: None,
                data_file: None,
                material_id: material.into(),
                kind: SourceKind::Body,
                outline: vec![(0., 0.), (1., 0.), (1., 1.)],
                segments: Vec::new(),
                quantity: 1,
                grain: 0.0,
            });
        }
        for (id, t) in [("m", 1.0), ("n", 2.0)] {
            a.add_material(NestMaterial {
                id: id.into(),
                material_type: id.into(),
                thickness: t,
                nesting: None,
                details: MaterialDetails::default(),
            });
        }
        assert_eq!(a.create_study(), Some(0));
        let nests = |a: &NestingAsset, i: usize| {
            a.studies[i]
                .nests
                .iter()
                .map(|n| (n.label.clone(), n.material_id.clone()))
                .collect::<Vec<_>>()
        };
        let pairs = |v: &[(&str, &str)]| {
            v.iter()
                .map(|&(l, m)| (l.to_string(), m.to_string()))
                .collect::<Vec<_>>()
        };
        assert_eq!(nests(&a, 0), pairs(&[("Nest.1", "m"), ("Nest.2", "n")]));
        let n = &a.studies[0].nests[0];
        assert!(n.sheets.is_empty() && n.report.is_none() && n.out_of_date);
        assert_eq!(a.studies[0].props["isAutoManageNests"], 0.0);
        // a script's study ignores the values remembered for the application
        remembered_values().insert("NestStudy.stackSize".into(), 4.0);
        assert_eq!(a.create_study(), Some(1));
        assert_eq!(a.studies[1].props["stackSize"], 1.0);
        assert_eq!(nests(&a, 1), pairs(&[("Nest.3", "m"), ("Nest.4", "n")]));
        // undoing a creation takes the nests' numbers back
        assert!(a.undo());
        // the command's study takes them and manages its nests: leaving out the only shape
        // of a material drops that material's nest, but its number is spent
        let made = a.create_study_with(true, |s| {
            assert_eq!(s.props["stackSize"], 4.0);
            assert_eq!(s.props["isAutoManageNests"], 1.0);
            s.ignored_shapes.push("b".into());
        });
        assert_eq!(made, Some(1));
        assert_eq!(nests(&a, 1), pairs(&[("Nest.3", "m")]));
        assert_eq!(a.create_study(), Some(2));
        assert_eq!(nests(&a, 2), pairs(&[("Nest.5", "m"), ("Nest.6", "n")]));
        // the command's packaging order and removals become the nests' lists; a nest left
        // without packaging is removed
        let mut second = a.packagings[0].clone();
        second.name = "Packaging.3".into();
        a.packagings.push(second);
        let made = a.create_study_with(true, |s| {
            assert_eq!(s.nests[0].packagings.len(), 2);
            s.packagings.retain(|p| p.material_id != "n");
            s.packagings.swap(0, 1);
        });
        let s = &a.studies[made.unwrap()];
        assert_eq!(s.nests.len(), 1);
        assert_eq!(
            s.nests[0]
                .packagings
                .iter()
                .map(|p| p.name.as_str())
                .collect::<Vec<_>>(),
            ["Packaging.3", "Packaging.1"]
        );
        a.studies.pop();
        // a study that does not manage its nests keeps them all
        let made = a.create_study_with(true, |s| {
            s.props.insert("isAutoManageNests".into(), 0.0);
            s.ignored_shapes.push("b".into());
        });
        assert_eq!(made, Some(3));
        assert_eq!(nests(&a, 3), pairs(&[("Nest.9", "m"), ("Nest.10", "n")]));
    }

    #[test]
    fn a_new_material_comes_with_an_active_sheet() {
        let mut a = NestingAsset::default();
        for (id, t) in [("Steel - 2mm", 2.0), ("Steel - 3mm", 3.0)] {
            a.add_material(NestMaterial {
                id: id.into(),
                material_type: "Steel".into(),
                thickness: t,
                nesting: None,
                details: MaterialDetails::default(),
            });
        }
        assert_eq!(
            a.packagings,
            [
                ("Packaging.1", "Steel - 2mm"),
                ("Packaging.2", "Steel - 3mm")
            ]
            .map(|(name, material)| DocumentPackaging {
                name: name.into(),
                material_id: material.into(),
                length: 1000.0,
                width: 500.0,
                is_active: true,
                cost: 1.0,
                remnant_value: 0.0,
                details: PackagingDetails::default(),
            })
        );
        assert_eq!(a.materials.len(), 2);
    }

    #[test]
    fn keys_stored_under_earlier_class_names_are_read() {
        assert_eq!(stored_class("Nest"), "Nest");
        assert_eq!(stored_class("Material"), "Material");
        let old = |rest: &str| format!("XYZ{rest}");
        assert_eq!(stored_class(&old("NestFeature")), "Nest");
        assert_eq!(stored_class(&old("Other")), "XYZOther");
        let mut text = serde_json::to_value(NestingAsset::default()).unwrap();
        text["label_counters"] = serde_json::json!({
            old("NestStudy"): 3, old("MatPackaging"): 7, "Packaging": 2,
        });
        let mut a: NestingAsset = serde_json::from_value(text).unwrap();
        assert_eq!(
            a.next_label("NestStudy", "Nesting Study"),
            "Nesting Study.4"
        );
        assert_eq!(a.next_label("Packaging", "Packaging"), "Packaging.8");
    }
}
