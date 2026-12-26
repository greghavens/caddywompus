//! Layers, grid, net classes and DRC/ERC findings (§16).
//!
//! A new board holds the copper layers 1 Top, 2–15 Route2…Route15 and 16 Bottom plus
//! the board layers 17–49, 51 and 52; a new schematic holds the schematic layers 88–98.
//! New documents use the descriptive names (`BoardOutline` for 20, `SilkscreenTop` for
//! 21, …). User layers 100–254 are added on demand. A document never shows the layers
//! of the other kind: a board reads 88–99 as invisible, a schematic 1–80, and their
//! visibility cannot be set.
//!
//! Default colours are entries of the black-background palette; every layer starts
//! unlocked.

use crate::enums::{ErrorStates, ErrorTypes, FillPatterns, GridUnits};
use crate::error::EcadError;

/// The document kind a layer table or grid belongs to.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DocumentKind {
    /// A board.
    Board,
    /// A schematic.
    Schematic,
    /// A library: the board and the schematic layers together.
    Library,
}

/// The first user layer number.
pub const FIRST_USER_LAYER: usize = 100;
/// The last user layer number.
pub const LAST_USER_LAYER: usize = 254;

/// The board layers of a new board, with their names.
const BOARD_NAMES: [(usize, &str); 51] = [
    (1, "Top"),
    (2, "Route2"),
    (3, "Route3"),
    (4, "Route4"),
    (5, "Route5"),
    (6, "Route6"),
    (7, "Route7"),
    (8, "Route8"),
    (9, "Route9"),
    (10, "Route10"),
    (11, "Route11"),
    (12, "Route12"),
    (13, "Route13"),
    (14, "Route14"),
    (15, "Route15"),
    (16, "Bottom"),
    (17, "Pads"),
    (18, "Vias"),
    (19, "Unrouted"),
    (20, "BoardOutline"),
    (21, "SilkscreenTop"),
    (22, "SilkscreenBottom"),
    (23, "OriginsTop"),
    (24, "OriginsBottom"),
    (25, "NamesTop"),
    (26, "NamesBottom"),
    (27, "ValuesTop"),
    (28, "ValuesBottom"),
    (29, "SolderMaskTop"),
    (30, "SolderMaskBottom"),
    (31, "StencilTop"),
    (32, "StencilBottom"),
    (33, "FinishTop"),
    (34, "FinishBottom"),
    (35, "GlueTop"),
    (36, "GlueBottom"),
    (37, "TestTop"),
    (38, "TestBottom"),
    (39, "ComponentExcludeTop"),
    (40, "ComponentExcludeBottom"),
    (41, "RestrictCopper"),
    (42, "RestrictBottom"),
    (43, "RestrictVias"),
    (44, "Drills"),
    (45, "Holes"),
    (46, "Milling"),
    (47, "Measures"),
    (48, "Document"),
    (49, "Reference"),
    (51, "DocumentTop"),
    (52, "DocumentBottom"),
];

/// The schematic layers of a new schematic, with their names.
const SCHEMATIC_NAMES: [(usize, &str); 11] = [
    (88, "SimResults"),
    (89, "SimProbes"),
    (90, "Modules"),
    (91, "Nets"),
    (92, "Busses"),
    (93, "Pins"),
    (94, "Symbols"),
    (95, "Names"),
    (96, "Values"),
    (97, "Info"),
    (98, "Guide"),
];

/// The default black-background palette (0xAARRGGBB), entries 0–31.
pub(crate) const PALETTE: [u32; 32] = [
    0xFF00_0000,
    0xCC06_96D7,
    0xCC3D_DC97,
    0xCC32_C8C8,
    0xCCC9_0D0C,
    0xCCFF_BA08,
    0xCCC8_C832,
    0xCCC8_C8C8,
    0xB428_2828,
    0xB400_00FF,
    0xB400_FF00,
    0xB400_FFFF,
    0xCCFF_0000,
    0xCCFF_00FF,
    0xCCFF_CD07,
    0xCCAF_D134,
    0xCCFF_E74C,
    0xCC91_D178,
    0xCCFF_DDA1,
    0xCC5F_AD56,
    0xCC00_BFB2,
    0xCC65_DEF1,
    0xCCC5_5EA3,
    0xCCF5_6416,
    0xCCEE_C643,
    0xCC5E_897C,
    0xCC6F_45B4,
    0xCC51_6363,
    0xCCD6_A2AD,
    0xCCEF_476F,
    0xCCD4_DCFF,
    0xCCAF_D134,
];

/// The palette entry layer `number` takes by default.
pub(crate) fn palette_index(number: usize) -> usize {
    match number {
        1 | 39 | 41 | 94 => 4,
        2..=5 => number + 14,
        6..=11 => number + 19,
        12..=15 => number + 8,
        16 | 40 | 42 | 92 => 1,
        17 | 18 | 43 | 91 | 93 => 2,
        19 | 33 | 34 | 98 => 6,
        20 => 24,
        23 | 24 => 15,
        46 => 3,
        88 | 89 => 9,
        90 => 5,
        _ => 7,
    }
}

/// The colour of new user layers.
const USER_LAYER_COLOR: u32 = PALETTE[7];

/// Default visibility, fill and colour of a predefined layer.
fn standard_layer_defaults(kind: DocumentKind, number: usize) -> (bool, FillPatterns, u32) {
    let visible = match kind {
        DocumentKind::Board => matches!(number, 1 | 16..=28 | 39..=43 | 48 | 49 | 51 | 52),
        DocumentKind::Schematic => number != 93,
        DocumentKind::Library => {
            if number < 88 {
                matches!(number, 1 | 16..=28 | 39..=43 | 48 | 49 | 51 | 52)
            } else {
                number != 93
            }
        }
    };
    let fill = match number {
        29 | 33 => FillPatterns::LtSlashFillPattern,
        30 | 34 => FillPatterns::LtBkSlashFillPattern,
        31 | 35 => FillPatterns::SlashFillPattern,
        32 | 36 => FillPatterns::BkSlashFillPattern,
        39 | 40 => FillPatterns::CloseDotFillPattern,
        41..=43 => FillPatterns::WideDotFillPattern,
        _ => FillPatterns::SolidFillPattern,
    };
    (visible, fill, PALETTE[palette_index(number)])
}

/// The short code of layer `number` (`""` when the layer has none).
#[must_use]
pub fn layer_code(number: usize) -> String {
    let fixed = match number {
        1 => "ct",
        16 => "cb",
        17 => "cp",
        18 => "cv",
        19 => "cu",
        20 => "m1",
        37 => "m2",
        38 => "m3",
        44 => "m4",
        45 => "m5",
        46 => "m6",
        23 => "m7",
        24 => "m8",
        21 => "s1",
        22 => "s2",
        25 => "s3",
        26 => "s4",
        27 => "s5",
        28 => "s6",
        39 => "e1",
        40 => "e2",
        41 => "e3",
        43 => "e4",
        47 => "d1",
        48 => "d2",
        49 => "d3",
        51 => "d4",
        52 => "d5",
        88 => "ss1",
        89 => "ss2",
        99 => "ss3",
        90 => "sc1",
        91 => "sc2",
        92 => "sc3",
        93 => "sc4",
        50 => "l1",
        _ => "",
    };
    if !fixed.is_empty() {
        return fixed.to_owned();
    }
    match number {
        2..=15 => format!("c{number}"),
        29..=36 => format!("o{}", number - 28),
        53..=87 => format!("l{}", number - 51),
        94..=98 => format!("sd{}", number - 93),
        FIRST_USER_LAYER..=LAST_USER_LAYER => format!("u{}", number - 99),
        _ => String::new(),
    }
}

/// True when `kind` never shows layer `number` (its visibility reads false and
/// cannot be set).
#[must_use]
pub fn hidden_in(kind: DocumentKind, number: usize) -> bool {
    match kind {
        DocumentKind::Board => (88..=99).contains(&number),
        DocumentKind::Schematic => (1..=80).contains(&number),
        DocumentKind::Library => false,
    }
}

/// True when layer `number` may be renamed in a document of `kind`: user layers
/// everywhere; on a board also the inner copper layers 2–15 and the layers 53–80.
#[must_use]
pub fn renamable(kind: DocumentKind, number: usize) -> bool {
    (FIRST_USER_LAYER..=LAST_USER_LAYER).contains(&number)
        || (kind == DocumentKind::Board
            && ((2..=15).contains(&number) || (53..=80).contains(&number)))
}

/// A layer (§16.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layer {
    number: usize,
    name: String,
    color: u32,
    fill: FillPatterns,
    locked: bool,
    visible: bool,
    kind: DocumentKind,
}

impl Layer {
    /// The number.
    #[must_use]
    pub fn number(&self) -> usize {
        self.number
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// The colour as `0xAARRGGBB`.
    #[must_use]
    pub fn color(&self) -> String {
        format!("0x{:08X}", self.color)
    }

    /// The colour as a number.
    #[must_use]
    pub fn color_value(&self) -> u32 {
        self.color
    }

    /// The fill pattern.
    #[must_use]
    pub fn fill(&self) -> FillPatterns {
        self.fill
    }

    /// Locked: nothing can be created on a locked layer.
    #[must_use]
    pub fn locked(&self) -> bool {
        self.locked
    }

    /// Visible; always false for layers the document does not show.
    #[must_use]
    pub fn visible(&self) -> bool {
        self.visible && !hidden_in(self.kind, self.number)
    }

    /// The short code (`ct`, `cb`, `m1`, `s1`, …).
    #[must_use]
    pub fn code(&self) -> String {
        layer_code(self.number)
    }

    /// True for a user layer (100–254).
    #[must_use]
    pub fn is_user(&self) -> bool {
        (FIRST_USER_LAYER..=LAST_USER_LAYER).contains(&self.number)
    }

    /// Sets the colour: `0xAARRGGBB`, exactly eight hex digits after the prefix.
    pub fn set_color(&mut self, color: &str) -> Result<(), EcadError> {
        let hex = color
            .strip_prefix("0x")
            .or_else(|| color.strip_prefix("0X"))
            .ok_or_else(|| EcadError::caller(format!("the colour {color:?} must start with 0x")))?;
        if hex.len() != 8 || !hex.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Err(EcadError::caller(format!(
                "the colour {color:?} must have exactly 8 hex digits"
            )));
        }
        self.color = u32::from_str_radix(hex, 16)
            .map_err(|_| EcadError::caller(format!("the colour {color:?} is not hex")))?;
        Ok(())
    }

    /// Sets the fill pattern.
    pub fn set_fill(&mut self, fill: FillPatterns) {
        self.fill = fill;
    }

    /// Sets the lock flag.
    pub fn set_locked(&mut self, locked: bool) {
        self.locked = locked;
    }

    /// Sets visibility; refused for a layer the document does not show.
    pub fn set_visible(&mut self, visible: bool) -> Result<(), EcadError> {
        if hidden_in(self.kind, self.number) {
            return Err(EcadError::caller(format!(
                "layer {} is not shown in this document",
                self.number
            )));
        }
        self.visible = visible;
        Ok(())
    }
}

/// Validates a layer name: not empty, no whitespace.
fn check_layer_name(name: &str) -> Result<(), EcadError> {
    if name.is_empty() {
        return Err(EcadError::caller("the layer name must not be empty"));
    }
    if name.chars().any(char::is_whitespace) {
        return Err(EcadError::caller(format!(
            "the layer name {name:?} must not contain whitespace"
        )));
    }
    Ok(())
}

/// A document's layer table (§16.1).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Layers {
    kind: DocumentKind,
    layers: Vec<Layer>,
}

impl Layers {
    /// The predefined table of a new document of `kind`.
    #[must_use]
    pub fn new(kind: DocumentKind) -> Self {
        let names: Vec<(usize, &str)> = match kind {
            DocumentKind::Board => BOARD_NAMES.to_vec(),
            DocumentKind::Schematic => SCHEMATIC_NAMES.to_vec(),
            DocumentKind::Library => {
                let mut all = BOARD_NAMES.to_vec();
                for s in SCHEMATIC_NAMES {
                    if !all.iter().any(|(n, _)| *n == s.0) {
                        all.push(s);
                    }
                }
                all.sort_by_key(|(n, _)| *n);
                all
            }
        };
        let layers = names
            .iter()
            .map(|(number, name)| {
                let (visible, fill, color) = standard_layer_defaults(kind, *number);
                Layer {
                    number: *number,
                    name: (*name).to_owned(),
                    color,
                    fill,
                    locked: false,
                    visible,
                    kind,
                }
            })
            .collect();
        Self { kind, layers }
    }

    /// The number of layers.
    #[must_use]
    pub fn count(&self) -> usize {
        self.layers.len()
    }

    /// The layers in number order.
    pub fn iter(&self) -> std::slice::Iter<'_, Layer> {
        self.layers.iter()
    }

    /// `itemByName`: exact, case-sensitive.
    #[must_use]
    pub fn item_by_name(&self, name: &str) -> Option<&Layer> {
        self.layers.iter().find(|l| l.name == name)
    }

    /// `itemByNumber`.
    #[must_use]
    pub fn item_by_number(&self, number: usize) -> Option<&Layer> {
        self.layers.iter().find(|l| l.number == number)
    }

    /// The layer with `number`, mutably.
    pub fn item_by_number_mut(&mut self, number: usize) -> Option<&mut Layer> {
        self.layers.iter_mut().find(|l| l.number == number)
    }

    /// Whether layer `number` exists and is locked.
    #[must_use]
    pub fn is_locked(&self, number: usize) -> bool {
        self.item_by_number(number).is_some_and(Layer::locked)
    }

    /// `add(name, number)`: a user layer 100–254 (`0` takes the lowest free one);
    /// the name is not empty, has no whitespace and is unused (case-sensitive). New
    /// user layers are visible, unlocked and solid.
    pub fn add(&mut self, name: &str, number: usize) -> Result<usize, EcadError> {
        check_layer_name(name)?;
        if self.item_by_name(name).is_some() {
            return Err(EcadError::caller(format!(
                "the layer name {name:?} is already in use"
            )));
        }
        let number = if number == 0 {
            (FIRST_USER_LAYER..=LAST_USER_LAYER)
                .find(|n| self.item_by_number(*n).is_none())
                .ok_or_else(|| EcadError::caller("every user layer number is in use"))?
        } else {
            if !(FIRST_USER_LAYER..=LAST_USER_LAYER).contains(&number) {
                return Err(EcadError::caller(format!(
                    "the layer number {number} is outside {FIRST_USER_LAYER}..{LAST_USER_LAYER}"
                )));
            }
            if self.item_by_number(number).is_some() {
                return Err(EcadError::caller(format!("layer {number} already exists")));
            }
            number
        };
        let layer = Layer {
            number,
            name: name.to_owned(),
            color: USER_LAYER_COLOR,
            fill: FillPatterns::SolidFillPattern,
            locked: false,
            visible: true,
            kind: self.kind,
        };
        let at = self
            .layers
            .iter()
            .position(|l| l.number > number)
            .unwrap_or(self.layers.len());
        self.layers.insert(at, layer);
        Ok(number)
    }

    /// `Layer.name` (rw): only renamable layers; not empty, no whitespace, no other
    /// layer of the document carrying it (case-sensitive).
    pub fn rename(&mut self, number: usize, name: &str) -> Result<(), EcadError> {
        if self.item_by_number(number).is_none() {
            return Err(EcadError::caller(format!("there is no layer {number}")));
        }
        if !renamable(self.kind, number) {
            return Err(EcadError::caller(format!(
                "layer {number} cannot be renamed"
            )));
        }
        check_layer_name(name)?;
        if self
            .layers
            .iter()
            .any(|l| l.number != number && l.name == name)
        {
            return Err(EcadError::caller(format!(
                "the layer name {name:?} is already in use"
            )));
        }
        if let Some(l) = self.item_by_number_mut(number) {
            l.name = name.to_owned();
        }
        Ok(())
    }

    /// `Layer.deleteMe`: only an unlocked, unused user layer. `used` says whether
    /// anything of the document lies on it.
    pub(crate) fn delete(&mut self, number: usize, used: bool) -> Result<(), EcadError> {
        let layer = self
            .item_by_number(number)
            .ok_or_else(|| EcadError::caller(format!("there is no layer {number}")))?;
        if !layer.is_user() {
            return Err(EcadError::caller(format!(
                "only user layers can be deleted, not layer {number}"
            )));
        }
        if layer.locked {
            return Err(EcadError::caller("the layer is locked"));
        }
        if used {
            return Err(EcadError::caller("the layer is in use"));
        }
        self.layers.retain(|l| l.number != number);
        Ok(())
    }
}

// ------------------------------------------------------------------- grid --

/// The grid (§16.2).
#[derive(Clone, Debug, PartialEq)]
pub struct Grid {
    distance: f64,
    dots: bool,
    multiple: i32,
    on: bool,
    unit: GridUnits,
    unitdist: GridUnits,
}

impl Grid {
    /// The grid of a new document: a board uses 50 mil in mil, a schematic 0.1 inch
    /// in inch; both draw lines, every line, switched off.
    #[must_use]
    pub fn new(kind: DocumentKind) -> Self {
        let (distance, unit) = match kind {
            DocumentKind::Board => (50.0, GridUnits::MILGridUnit),
            DocumentKind::Schematic => (0.1, GridUnits::INCHGridUnit),
            DocumentKind::Library => (50.0, GridUnits::MILGridUnit),
        };
        Self {
            distance,
            dots: false,
            multiple: 1,
            on: false,
            unit,
            unitdist: unit,
        }
    }

    /// Spacing, in [`unit`](Self::unit).
    #[must_use]
    pub fn distance(&self) -> f64 {
        self.distance
    }

    /// Dots (true) or lines.
    #[must_use]
    pub fn dots(&self) -> bool {
        self.dots
    }

    /// Display every n-th line.
    #[must_use]
    pub fn multiple(&self) -> i32 {
        self.multiple
    }

    /// Switched on.
    #[must_use]
    pub fn on(&self) -> bool {
        self.on
    }

    /// The spacing unit.
    #[must_use]
    pub fn unit(&self) -> GridUnits {
        self.unit
    }

    /// The display unit.
    #[must_use]
    pub fn unitdist(&self) -> GridUnits {
        self.unitdist
    }

    /// Sets the spacing.
    pub fn set_distance(&mut self, distance: f64) {
        self.distance = distance;
    }

    /// Sets dots or lines.
    pub fn set_dots(&mut self, dots: bool) {
        self.dots = dots;
    }

    /// Sets the display multiple.
    pub fn set_multiple(&mut self, multiple: i32) {
        self.multiple = multiple;
    }

    /// Switches the grid on or off.
    pub fn set_on(&mut self, on: bool) {
        self.on = on;
    }

    /// Sets the spacing unit.
    pub fn set_unit(&mut self, unit: GridUnits) {
        self.unit = unit;
    }

    /// Sets the display unit.
    pub fn set_unitdist(&mut self, unit: GridUnits) {
        self.unitdist = unit;
    }
}

// ---------------------------------------------------------------- classes --

/// The largest width, drill or clearance requirement.
pub const MAX_REQUIREMENT: i32 = 64_000_000;

/// A net class (§16.3).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Class {
    number: usize,
    name: String,
    width: i32,
    drill: i32,
    clearance: i32,
}

impl Class {
    /// The number (0–15).
    #[must_use]
    pub fn number(&self) -> usize {
        self.number
    }

    /// The name.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// Minimum width (0 = none).
    #[must_use]
    pub fn width(&self) -> i32 {
        self.width
    }

    /// Minimum drill (0 = none).
    #[must_use]
    pub fn drill(&self) -> i32 {
        self.drill
    }

    /// Minimum clearance (0 = none).
    #[must_use]
    pub fn clearance(&self) -> i32 {
        self.clearance
    }
}

/// Trims a class name and collapses inner whitespace runs to one space.
#[must_use]
pub fn normalize_class_name(name: &str) -> String {
    name.split_whitespace().collect::<Vec<_>>().join(" ")
}

fn is_whole_number(s: &str) -> bool {
    let digits = s.strip_prefix(['+', '-']).unwrap_or(s);
    !digits.is_empty() && digits.bytes().all(|b| b.is_ascii_digit())
}

fn check_requirement(which: &str, v: i32) -> Result<(), EcadError> {
    if !(0..=MAX_REQUIREMENT).contains(&v) {
        return Err(EcadError::caller(format!(
            "the {which} {v} is outside 0..{MAX_REQUIREMENT}"
        )));
    }
    Ok(())
}

/// The net classes of a document (§16.3); a new document has class 0 `default`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Classes {
    classes: Vec<Class>,
}

impl Default for Classes {
    fn default() -> Self {
        Self::new()
    }
}

impl Classes {
    /// The classes of a new document: class 0 named `default`, no requirements.
    #[must_use]
    pub fn new() -> Self {
        Self {
            classes: vec![Class {
                number: 0,
                name: "default".to_owned(),
                width: 0,
                drill: 0,
                clearance: 0,
            }],
        }
    }

    /// The number of classes.
    #[must_use]
    pub fn count(&self) -> usize {
        self.classes.len()
    }

    /// `item(i)`, ascending by number.
    #[must_use]
    pub fn item(&self, i: usize) -> Option<&Class> {
        self.classes.get(i)
    }

    /// `itemByNumber(n)`: `None` outside 0..15 or when unused.
    #[must_use]
    pub fn item_by_number(&self, number: usize) -> Option<&Class> {
        self.classes.iter().find(|c| c.number == number)
    }

    fn check_name(&self, name: &str, skip: Option<usize>) -> Result<String, EcadError> {
        let n = normalize_class_name(name);
        if n.is_empty() {
            return Err(EcadError::caller("the class name must not be empty"));
        }
        if is_whole_number(&n) {
            return Err(EcadError::caller(format!(
                "the class name {n:?} must not be a whole number"
            )));
        }
        if self
            .classes
            .iter()
            .any(|c| Some(c.number) != skip && c.name.eq_ignore_ascii_case(&n))
        {
            return Err(EcadError::caller(format!(
                "the class name {n:?} is already in use"
            )));
        }
        Ok(n)
    }

    /// `add(name, width, drill, clearance)`: the lowest free number 0..15.
    pub fn add(
        &mut self,
        name: &str,
        width: i32,
        drill: i32,
        clearance: i32,
    ) -> Result<usize, EcadError> {
        let name = self.check_name(name, None)?;
        check_requirement("width", width)?;
        check_requirement("drill", drill)?;
        check_requirement("clearance", clearance)?;
        let number = (0..=15)
            .find(|n| self.item_by_number(*n).is_none())
            .ok_or_else(|| EcadError::caller("all 16 net classes are in use"))?;
        let at = self
            .classes
            .iter()
            .position(|c| c.number > number)
            .unwrap_or(self.classes.len());
        self.classes.insert(
            at,
            Class {
                number,
                name,
                width,
                drill,
                clearance,
            },
        );
        Ok(number)
    }

    fn class_mut(&mut self, number: usize) -> Result<&mut Class, EcadError> {
        self.classes
            .iter_mut()
            .find(|c| c.number == number)
            .ok_or_else(|| EcadError::caller(format!("there is no net class {number}")))
    }

    /// `Class.name` (rw): the add rules.
    pub fn rename(&mut self, number: usize, name: &str) -> Result<(), EcadError> {
        self.class_mut(number)?;
        let name = self.check_name(name, Some(number))?;
        self.class_mut(number)?.name = name;
        Ok(())
    }

    /// `Class.width` (rw).
    pub fn set_width(&mut self, number: usize, v: i32) -> Result<(), EcadError> {
        check_requirement("width", v)?;
        self.class_mut(number)?.width = v;
        Ok(())
    }

    /// `Class.drill` (rw).
    pub fn set_drill(&mut self, number: usize, v: i32) -> Result<(), EcadError> {
        check_requirement("drill", v)?;
        self.class_mut(number)?.drill = v;
        Ok(())
    }

    /// `Class.clearance` (rw).
    pub fn set_clearance(&mut self, number: usize, v: i32) -> Result<(), EcadError> {
        check_requirement("clearance", v)?;
        self.class_mut(number)?.clearance = v;
        Ok(())
    }

    /// `Class.deleteMe`: never class 0, never a class in use; `used` says whether a
    /// net or signal uses it.
    pub(crate) fn delete(&mut self, number: usize, used: bool) -> Result<(), EcadError> {
        self.class_mut(number)?;
        if number == 0 {
            return Err(EcadError::caller("class 0 cannot be deleted"));
        }
        if used {
            return Err(EcadError::caller("the class is in use"));
        }
        self.classes.retain(|c| c.number != number);
        Ok(())
    }
}

// ----------------------------------------------------------------- errors --

/// One DRC (board) or ERC (schematic) finding (§16.4).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Error {
    /// 0-based index.
    pub id: usize,
    /// Rule type number (DRC) or ERC code.
    pub code: i32,
    /// Description.
    pub description: String,
    /// Layer (0 for ERC).
    pub layer: i32,
    /// Module name.
    pub module_name: String,
    /// Message parameters (empty for DRC).
    pub params: [String; 6],
    /// Sheet number (0 for DRC).
    pub sheet: i32,
    /// The matching key used for approval.
    pub signature: String,
    /// `state`: active, processed or approved.
    pub state: ErrorStates,
    /// `errorType`: warning, failure, consistency or airwire.
    pub error_type: ErrorTypes,
    /// X.
    pub x: i32,
    /// Y.
    pub y: i32,
}

impl Default for Error {
    /// A fresh finding: active, of the warning type, everything else empty or zero.
    fn default() -> Self {
        Self {
            id: 0,
            code: 0,
            description: String::new(),
            layer: 0,
            module_name: String::new(),
            params: Default::default(),
            sheet: 0,
            signature: String::new(),
            state: ErrorStates::ActiveErrorState,
            error_type: ErrorTypes::WarningErrorType,
            x: 0,
            y: 0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predefined_tables() {
        let b = Layers::new(DocumentKind::Board);
        assert_eq!(b.count(), 51);
        assert_eq!(b.item_by_number(1).unwrap().name(), "Top");
        assert_eq!(b.item_by_number(20).unwrap().name(), "BoardOutline");
        assert_eq!(b.item_by_number(1).unwrap().code(), "ct");
        assert_eq!(b.item_by_number(7).unwrap().code(), "c7");
        assert_eq!(b.item_by_number(31).unwrap().code(), "o3");
        assert_eq!(b.item_by_number(42).unwrap().code(), "");
        assert!(b.item_by_number(50).is_none() && b.item_by_number(95).is_none());
        assert!(b.item_by_name("boardoutline").is_none(), "exact lookup");
        let s = Layers::new(DocumentKind::Schematic);
        assert_eq!(s.count(), 11);
        assert_eq!(s.item_by_name("Names").unwrap().number(), 95);
        assert_eq!(s.item_by_number(96).unwrap().code(), "sd3");
        assert!(s.item_by_number(1).is_none() && s.item_by_number(99).is_none());
        assert_eq!(layer_code(60), "l9");
        assert_eq!(layer_code(99), "ss3");
    }

    #[test]
    fn default_visibility_fill_and_colour() {
        let b = Layers::new(DocumentKind::Board);
        let vis = |n| b.item_by_number(n).unwrap().visible();
        assert!(vis(1) && vis(16) && vis(21) && vis(41) && vis(51));
        assert!(!vis(2) && !vis(29) && !vis(44) && !vis(47));
        assert_eq!(
            b.item_by_number(29).unwrap().fill(),
            FillPatterns::LtSlashFillPattern
        );
        assert_eq!(
            b.item_by_number(39).unwrap().fill(),
            FillPatterns::CloseDotFillPattern
        );
        assert_eq!(
            b.item_by_number(21).unwrap().fill(),
            FillPatterns::SolidFillPattern
        );
        assert_eq!(b.item_by_number(1).unwrap().color(), "0xCCC90D0C");
        assert_eq!(b.item_by_number(16).unwrap().color(), "0xCC0696D7");
        assert_eq!(b.item_by_number(20).unwrap().color(), "0xCCEEC643");
        assert_eq!(b.item_by_number(7).unwrap().color(), "0xCC6F45B4");
        assert!(b.iter().all(|l| !l.locked()));
        let s = Layers::new(DocumentKind::Schematic);
        assert!(!s.item_by_number(93).unwrap().visible());
        assert!(s.item_by_number(91).unwrap().visible());
        assert_eq!(s.item_by_number(94).unwrap().color(), "0xCCC90D0C");
    }

    #[test]
    fn hidden_layers_per_document() {
        assert!(hidden_in(DocumentKind::Board, 95));
        assert!(!hidden_in(DocumentKind::Board, 48));
        assert!(hidden_in(DocumentKind::Schematic, 16));
        assert!(!hidden_in(DocumentKind::Schematic, 91));
        let mut s = Layers::new(DocumentKind::Schematic);
        s.item_by_number_mut(91)
            .unwrap()
            .set_visible(false)
            .unwrap();
        assert!(!s.item_by_number(91).unwrap().visible());
    }

    #[test]
    fn user_layers() {
        let mut b = Layers::new(DocumentKind::Board);
        assert_eq!(b.add("Fab", 0).unwrap(), 100);
        assert_eq!(b.add("Fab2", 0).unwrap(), 101);
        assert!(b.add("Fab", 0).is_err());
        assert!(b.add("Top", 0).is_err(), "standard names count");
        assert!(b.add("fab", 150).is_ok(), "case-sensitive");
        assert!(b.add("X", 99).is_err());
        assert!(b.add("X", 255).is_err());
        assert!(b.add("X", 150).is_err());
        assert!(b.add("A B", 0).is_err());
        let l = b.item_by_number(100).unwrap();
        assert!(l.visible() && !l.locked());
        assert_eq!(l.fill(), FillPatterns::SolidFillPattern);
        assert_eq!(l.code(), "u1");
        b.item_by_number_mut(101).unwrap().set_locked(true);
        assert!(b.delete(101, false).is_err());
        assert!(b.delete(100, true).is_err());
        assert!(b.delete(16, false).is_err());
        b.delete(100, false).unwrap();
        assert!(b.item_by_number(100).is_none());
    }

    #[test]
    fn renaming() {
        let mut b = Layers::new(DocumentKind::Board);
        b.rename(2, "Inner1").unwrap();
        assert!(
            b.rename(60, "Legacy").is_err(),
            "not present in a new board"
        );
        b.rename(2, "Inner1").unwrap();
        assert!(b.rename(1, "Front").is_err());
        assert!(b.rename(81, "X").is_err());
        assert!(b.rename(3, "Inner1").is_err(), "taken");
        assert!(b.rename(3, "inner1").is_ok(), "case-sensitive");
        assert!(b.rename(4, "").is_err());
        let mut s = Layers::new(DocumentKind::Schematic);
        assert!(s.rename(2, "Inner").is_err(), "inner layers only on boards");
        s.add("Notes", 0).unwrap();
        s.rename(100, "Notes2").unwrap();
    }

    #[test]
    fn colours() {
        let mut b = Layers::new(DocumentKind::Board);
        let l = b.item_by_number_mut(21).unwrap();
        l.set_color("0x80FF0000").unwrap();
        assert_eq!(l.color(), "0x80FF0000");
        assert!(l.set_color("FF0000").is_err());
        assert!(l.set_color("0xFF0000").is_err());
        assert!(l.set_color("0xGG000000").is_err());
        assert_eq!(l.color(), "0x80FF0000");
    }

    #[test]
    fn grids() {
        let b = Grid::new(DocumentKind::Board);
        assert_eq!(
            (b.distance(), b.unit(), b.unitdist()),
            (50.0, GridUnits::MILGridUnit, GridUnits::MILGridUnit)
        );
        assert!(!b.on() && !b.dots() && b.multiple() == 1);
        let s = Grid::new(DocumentKind::Schematic);
        assert_eq!((s.distance(), s.unit()), (0.1, GridUnits::INCHGridUnit));
    }

    #[test]
    fn classes() {
        let mut c = Classes::new();
        assert_eq!(c.item_by_number(0).unwrap().name(), "default");
        assert_eq!(c.add("  power   rails ", 0, 0, 0).unwrap(), 1);
        assert_eq!(c.item_by_number(1).unwrap().name(), "power rails");
        assert!(c.add("POWER RAILS", 0, 0, 0).is_err());
        assert!(c.add("-7", 0, 0, 0).is_err());
        assert!(c.add("+7", 0, 0, 0).is_err());
        assert!(c.add("7a", 0, 0, 0).is_ok());
        assert!(c.add("x", -1, 0, 0).is_err());
        assert!(c.add("x", 0, 64_000_001, 0).is_err());
        c.rename(0, "Signal").unwrap();
        assert!(c.rename(1, "signal").is_err());
        assert!(c.delete(0, false).is_err());
        assert!(c.delete(1, true).is_err());
        c.delete(1, false).unwrap();
        assert_eq!(c.add("again", 0, 0, 0).unwrap(), 1, "the number is reused");
        for i in 0..13 {
            c.add(&format!("c{i}"), 0, 0, 0).unwrap();
        }
        assert!(c.add("full", 0, 0, 0).is_err());
        c.set_width(3, 100).unwrap();
        assert!(c.set_width(3, -5).is_err());
        assert_eq!(c.item_by_number(3).unwrap().width(), 100);
    }
}
