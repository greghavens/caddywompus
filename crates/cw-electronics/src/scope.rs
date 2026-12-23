//! Rule scopes: the expressions that say which objects a design rule applies to.
//!
//! # Predicates
//!
//! A scope is a list of terms. Each term names one of 33 predicates
//! ([`Predicate`]), numbered 0 to 32. Predicates 0 to 18 test a property of the
//! object and may be negated; predicates 19 to 32 compare a property with a value
//! and carry an operator.
//!
//! # Script form
//!
//! The script form joins terms with `" && "` (exactly, with the spaces). A term is
//! split on `"!="` and `"="`. The first piece, with one leading `!` removed and then
//! trimmed, is the predicate keyword, matched exactly ([`Predicate::from_keyword`]).
//! An unknown keyword fails the whole scope. A testing predicate becomes a term at
//! once, negated when the piece began with `!`. Every further piece is read as a
//! value and adds one more term. A comparing predicate takes the operator `!=` when
//! the term contains `!=` anywhere, otherwise no operator, shown as `=`.
//! An empty term is skipped. A value that does not read fails the whole scope, and
//! so does a scope that ends up with no terms.
//!
//! # Values
//!
//! * `class`, `layer`, `signal_layer`: a whole number.
//! * `classes`: whole numbers separated by commas; `layers`, `signal_layers` and the
//!   two annular-ring predicates: layer numbers separated by commas, each kept as its
//!   low 16 bits.
//! * `signal`, `component`, `named_group`, `diffpair`: the trimmed text.
//! * `object_type`: an object type name, compared without case
//!   ([`object_type_from_name`]).
//! * `area`: up to four lengths separated by single spaces, x1 y1 x2 y2, read by
//!   [`parse_length`] with inches as the default unit. Missing values leave the
//!   whole ±640 000 000 square; the corners are put in order.

/// A scope predicate number.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Predicate(pub u8);

const KEYWORDS: [&str; 33] = [
    "all",
    "is_copper",
    "is_wire_polygon",
    "is_pad",
    "is_smd",
    "is_via",
    "is_pad_smd",
    "is_pad_via",
    "multilayer_object",
    "is_thruvia",
    "is_microvia",
    "is_blindvia",
    "is_buriedvia",
    "is_text",
    "is_name",
    "is_value",
    "is_attribute",
    "is_signal",
    "is_copperpour_polygon",
    "class",
    "classes",
    "signal",
    "component",
    "named_group",
    "layer",
    "layers",
    "signal_layer",
    "signal_layers",
    "has_annular_ring_on_layers",
    "has_no_annular_ring_on_layers",
    "object_type",
    "diffpair",
    "area",
];

const DISPLAY: [&str; 33] = [
    "All",
    "Is Copper",
    "Is Copper (Wire, Polygon)",
    "Is Pad",
    "Is Smd",
    "Is Via",
    "Is Pad or Smd",
    "Is Pad or Via",
    "Is Multi-Layer Object",
    "Is Thru Via",
    "Is Micro Via",
    "Is Blind Via",
    "Is Buried Via",
    "Is Text",
    "Is Name",
    "Is Value",
    "Is Attribute",
    "Is Signal",
    "Is Copper Pour",
    "In Net Class",
    "In Net Classes",
    "In Signal",
    "In Component",
    "In Named Group",
    "On Layer",
    "On Layers",
    "On Signal Layer",
    "On Signal Layers",
    "Has Annular Ring On Layers",
    "Has No Annular Ring On Layers",
    "Object Type",
    "In Diff Pair",
    "In Area",
];

const NEGATED: [&str; 18] = [
    "Not Copper",
    "Not Copper (Wire, Polygon)",
    "Not Pad",
    "Not Smd",
    "Not Via",
    "Not Pad or Smd",
    "Not Pad or Via",
    "Not Multi-Layer Object",
    "Not Thru Via",
    "Not Micro Via",
    "Not Blind Via",
    "Not Buried Via",
    "Not Text",
    "Not Name",
    "Not Value",
    "Not Attribute",
    "Not Signal",
    "Not Copper Pour",
];

impl Predicate {
    /// Every object.
    pub const ALL: Self = Self(0);
    /// In a net class (number).
    pub const CLASS: Self = Self(19);
    /// In one of several net classes.
    pub const CLASSES: Self = Self(20);
    /// In a signal (name).
    pub const SIGNAL: Self = Self(21);
    /// In a component (name).
    pub const COMPONENT: Self = Self(22);
    /// In a named group.
    pub const NAMED_GROUP: Self = Self(23);
    /// On a layer.
    pub const LAYER: Self = Self(24);
    /// On one of several layers.
    pub const LAYERS: Self = Self(25);
    /// On a signal layer.
    pub const SIGNAL_LAYER: Self = Self(26);
    /// On one of several signal layers.
    pub const SIGNAL_LAYERS: Self = Self(27);
    /// With an annular ring on the layers.
    pub const HAS_ANNULAR_RING_ON_LAYERS: Self = Self(28);
    /// Without an annular ring on the layers.
    pub const HAS_NO_ANNULAR_RING_ON_LAYERS: Self = Self(29);
    /// Of an object type.
    pub const OBJECT_TYPE: Self = Self(30);
    /// In a differential pair.
    pub const DIFFPAIR: Self = Self(31);
    /// Inside a rectangle.
    pub const AREA: Self = Self(32);

    /// The predicate a script keyword names, matched exactly.
    #[must_use]
    pub fn from_keyword(keyword: &str) -> Option<Self> {
        KEYWORDS
            .iter()
            .position(|k| *k == keyword)
            .and_then(|i| u8::try_from(i).ok())
            .map(Self)
    }

    /// The script keyword.
    #[must_use]
    pub fn keyword(self) -> &'static str {
        KEYWORDS.get(usize::from(self.0)).copied().unwrap_or("")
    }

    /// The display name.
    #[must_use]
    pub fn display_name(self) -> &'static str {
        DISPLAY.get(usize::from(self.0)).copied().unwrap_or("")
    }

    /// The display name of the negated predicate, for predicates 1 to 18.
    #[must_use]
    pub fn negated_display_name(self) -> Option<&'static str> {
        usize::from(self.0)
            .checked_sub(1)
            .and_then(|i| NEGATED.get(i))
            .copied()
    }

    /// Whether the predicate compares with a value (19 to 32).
    #[must_use]
    pub fn takes_value(self) -> bool {
        (19..=32).contains(&self.0)
    }
}

/// The comparison of a comparing term.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Operator {
    /// `=`
    Equal,
    /// `!=`
    NotEqual,
    /// `<`
    Less,
    /// `<=`
    LessEqual,
    /// `>`
    Greater,
    /// `>=`
    GreaterEqual,
}

impl Operator {
    /// The operator's text.
    #[must_use]
    pub fn text(self) -> &'static str {
        match self {
            Self::Equal => "=",
            Self::NotEqual => "!=",
            Self::Less => "<",
            Self::LessEqual => "<=",
            Self::Greater => ">",
            Self::GreaterEqual => ">=",
        }
    }
}

/// A term's value.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ScopeValue {
    /// No value.
    None,
    /// A whole number.
    Int(i32),
    /// A text.
    Text(String),
    /// An object type number.
    ObjectType(i32),
    /// A rectangle (min x, min y, max x, max y).
    Area(i32, i32, i32, i32),
    /// A list of whole numbers.
    Ints(Vec<i32>),
    /// A list of layer numbers.
    Layers(Vec<u16>),
}

/// How a term joins the next one.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum Connective {
    /// Both must hold.
    #[default]
    And,
    /// Either may hold.
    Or,
}

/// A bracket a term opens or closes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum Bracket {
    /// None.
    #[default]
    None,
    /// The term opens a group.
    Open,
    /// The term closes a group.
    Close,
}

/// One term of a scope.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Term {
    /// The predicate.
    pub predicate: Predicate,
    /// For a testing predicate: negated.
    pub negated: bool,
    /// For a comparing predicate: the operator, when one was given.
    pub operator: Option<Operator>,
    /// The value.
    pub value: ScopeValue,
    /// How the term joins the next one, when set.
    pub connective: Option<Connective>,
    /// The bracket the term carries.
    pub bracket: Bracket,
}

impl Term {
    /// A term with no value, negated or with `!=` when `flag` is set.
    #[must_use]
    pub fn new(predicate: Predicate, flag: bool) -> Self {
        let (negated, operator) = if predicate.takes_value() {
            (false, flag.then_some(Operator::NotEqual))
        } else {
            (flag, None)
        };
        Self {
            predicate,
            negated,
            operator,
            value: ScopeValue::None,
            connective: None,
            bracket: Bracket::None,
        }
    }
}

/// Reads a scope in script form; `None` when it does not read.
#[must_use]
pub fn parse_scope(text: &str) -> Option<Vec<Term>> {
    let mut terms = Vec::new();
    for piece in text.split(" && ") {
        if !parse_term(piece, &mut terms) {
            return None;
        }
    }
    (!terms.is_empty()).then_some(terms)
}

fn parse_term(text: &str, out: &mut Vec<Term>) -> bool {
    if text.is_empty() {
        return true;
    }
    let not_equal = text.contains("!=");
    let pieces = split_operators(text);
    let first = pieces[0];
    let negated = first.starts_with('!');
    let name = if negated { &first[1..] } else { first };
    let Some(pred) = Predicate::from_keyword(qt_trim(name)) else {
        return false;
    };
    if !pred.takes_value() {
        out.push(Term::new(pred, negated));
    }
    for piece in &pieces[1..] {
        let mut term = Term::new(pred, not_equal);
        match read_value(pred, piece) {
            Some(v) => term.value = v,
            None => return false,
        }
        out.push(term);
    }
    true
}

/// Splits on `!=` or `=`, the alternatives tried in that order at each position.
fn split_operators(text: &str) -> Vec<&str> {
    let mut out = Vec::new();
    let mut start = 0;
    let mut i = 0;
    let b = text.as_bytes();
    while i < b.len() {
        if text[i..].starts_with("!=") {
            out.push(&text[start..i]);
            i += 2;
            start = i;
        } else if b[i] == b'=' {
            out.push(&text[start..i]);
            i += 1;
            start = i;
        } else {
            i += 1;
        }
    }
    out.push(&text[start..]);
    out
}

fn read_value(pred: Predicate, text: &str) -> Option<ScopeValue> {
    match pred.0 {
        19 | 24 | 26 => qt_to_int(text).map(ScopeValue::Int),
        20 => text
            .split(',')
            .map(qt_to_int)
            .collect::<Option<Vec<_>>>()
            .map(ScopeValue::Ints),
        21 | 22 | 23 | 31 => Some(ScopeValue::Text(qt_trim(text).to_owned())),
        25 | 27 | 28 | 29 => text
            .split(',')
            .map(|p| {
                qt_to_int(p).map(|v| {
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                    let l = v as u16;
                    l
                })
            })
            .collect::<Option<Vec<_>>>()
            .map(ScopeValue::Layers),
        30 => Some(ScopeValue::ObjectType(object_type_from_name(text))),
        32 => {
            let mut c = [640_000_000, 640_000_000, -640_000_000, -640_000_000];
            for (i, p) in text.split(' ').enumerate() {
                let v = parse_length(p, LengthUnit::Inch)?;
                if let Some(slot) = c.get_mut(i) {
                    *slot = v;
                }
            }
            Some(ScopeValue::Area(
                c[0].min(c[2]),
                c[1].min(c[3]),
                c[0].max(c[2]),
                c[1].max(c[3]),
            ))
        }
        _ => Some(ScopeValue::None),
    }
}

/// White space as the scope reader trims it.
fn qt_trim(s: &str) -> &str {
    s.trim_matches(|c: char| c.is_whitespace())
}

/// A whole number in base 10 with optional sign, surrounding white space allowed.
fn qt_to_int(s: &str) -> Option<i32> {
    let t = qt_trim(s);
    let digits = t.strip_prefix(['+', '-']).unwrap_or(t);
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    t.parse::<i32>().ok()
}

/// The length units the length reader knows, in the order it tries them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LengthUnit {
    /// Micrometres.
    Mic,
    /// Millimetres.
    Mm,
    /// Thousandths of an inch.
    Mil,
    /// Inches.
    Inch,
}

impl LengthUnit {
    const TABLE: [(&'static str, f64, Self); 4] = [
        ("mic", 320.0, Self::Mic),
        ("mm", 320_000.0, Self::Mm),
        ("mil", 8128.0, Self::Mil),
        ("inch", 8_128_000.0, Self::Inch),
    ];

    fn factor(self) -> f64 {
        Self::TABLE
            .iter()
            .find(|t| t.2 == self)
            .map_or(0.0, |t| t.1)
    }
}

/// Reads a length with an optional unit suffix into internal units.
///
/// The suffix is the trailing run of ASCII letters. It selects the first unit whose
/// name it begins, ignoring case, so `m` and `mi` mean micrometres and `in` inches.
/// A suffix that begins no unit name fails, as does a number that does not read.
/// With no suffix, or when the whole text is letters, the text is read as a number
/// in `default`. The result is rounded half away from zero.
#[must_use]
pub fn parse_length(text: &str, default: LengthUnit) -> Option<i32> {
    let letters = text
        .bytes()
        .rev()
        .take_while(u8::is_ascii_alphabetic)
        .count();
    let at = text.len() - letters;
    let (number, factor) = if letters == 0 || at == 0 {
        (text, default.factor())
    } else {
        let suffix = text[at..].to_ascii_lowercase();
        let f = LengthUnit::TABLE
            .iter()
            .find(|t| t.0.starts_with(&suffix))
            .map_or(-1.0, |t| t.1);
        (&text[..at], f)
    };
    let v = qt_to_double(number)?;
    if factor <= 0.0 {
        return None;
    }
    let x = v * factor;
    let r = if x >= 0.0 {
        (x + 0.5).floor()
    } else {
        (x - 0.5).ceil()
    };
    // The reader converts the rounded value straight to a 32-bit integer.
    #[allow(clippy::cast_possible_truncation)]
    Some(r as i32)
}

fn qt_to_double(s: &str) -> Option<f64> {
    let t = qt_trim(s);
    if t.is_empty()
        || !t
            .bytes()
            .all(|b| b.is_ascii_digit() || matches!(b, b'+' | b'-' | b'.' | b'e' | b'E'))
    {
        return None;
    }
    t.parse::<f64>().ok().filter(|v| v.is_finite())
}

// ------------------------------------------------------------- writing --

/// The names a scope shown for display reads from the design.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ScopeNames {
    /// Net class names by number.
    pub classes: Vec<(i32, String)>,
    /// Layer names by number.
    pub layers: Vec<(u16, String)>,
}

/// Writes a scope, in script form or for display.
///
/// Each term is written as its opening bracket, its text, its joining word and its
/// closing bracket, in that order; the last term has no joining word. The joining
/// word is `" && "` or `" || "` in script form and `" And "` or `" Or "` for
/// display. A term's text is the keyword (script) or display name, prefixed with
/// `!` when a testing term is negated; a comparing term adds its operator (`=` when
/// none was given) and its value. Values are written as numbers, texts, lower-case
/// object type names, comma-joined lists, and four lengths for an area
/// ([`format_length`]). For display with `names`, class and layer numbers are
/// written as their names (a list leaves out numbers with no name) and object
/// types by their display names.
#[must_use]
pub fn format_scope(terms: &[Term], display: bool, names: Option<&ScopeNames>) -> String {
    let mut out = String::new();
    let last = terms.len().saturating_sub(1);
    for (i, t) in terms.iter().enumerate() {
        if t.bracket == Bracket::Open {
            out.push('(');
        }
        out.push_str(&term_text(t, display, names.filter(|_| display)));
        if i < last {
            out.push_str(match (t.connective == Some(Connective::Or), display) {
                (false, false) => " && ",
                (true, false) => " || ",
                (false, true) => " And ",
                (true, true) => " Or ",
            });
        }
        if t.bracket == Bracket::Close {
            out.push(')');
        }
    }
    out
}

fn term_text(t: &Term, display: bool, names: Option<&ScopeNames>) -> String {
    let name = if display {
        t.predicate.display_name()
    } else {
        t.predicate.keyword()
    };
    if t.predicate.takes_value() {
        let op = t.operator.unwrap_or(Operator::Equal).text();
        format!("{name}{op}{}", value_text(t.predicate, &t.value, names))
    } else if t.negated {
        format!("!{name}")
    } else {
        name.to_owned()
    }
}

fn value_text(pred: Predicate, v: &ScopeValue, names: Option<&ScopeNames>) -> String {
    let class_name = |n: &ScopeNames, c: i32| {
        n.classes
            .iter()
            .find(|(k, _)| *k == c)
            .map(|(_, s)| s.clone())
    };
    let layer_name = |n: &ScopeNames, l: u16| {
        n.layers
            .iter()
            .find(|(k, _)| *k == l)
            .map(|(_, s)| s.clone())
    };
    match v {
        ScopeValue::None => String::new(),
        ScopeValue::Int(i) => match names {
            Some(n) if pred == Predicate::CLASS => class_name(n, *i).unwrap_or_default(),
            Some(n) if pred == Predicate::LAYER || pred == Predicate::SIGNAL_LAYER => {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let l = *i as u16;
                layer_name(n, l).unwrap_or_default()
            }
            _ => i.to_string(),
        },
        ScopeValue::Text(s) => s.clone(),
        ScopeValue::ObjectType(t) => {
            if names.is_some() {
                object_type_display_name(*t).to_owned()
            } else {
                object_type_name(*t).to_lowercase()
            }
        }
        ScopeValue::Area(a, b, c, d) => [a, b, c, d]
            .iter()
            .map(|x| format_length(**x))
            .collect::<Vec<_>>()
            .join(" "),
        ScopeValue::Ints(cs) if pred == Predicate::CLASSES => match names {
            Some(n) => cs
                .iter()
                .filter_map(|c| class_name(n, *c))
                .collect::<Vec<_>>()
                .join(","),
            None => cs.iter().map(i32::to_string).collect::<Vec<_>>().join(","),
        },
        ScopeValue::Layers(ls) if matches!(pred.0, 25 | 27 | 28 | 29) => match names {
            Some(n) => ls
                .iter()
                .filter_map(|l| layer_name(n, *l))
                .collect::<Vec<_>>()
                .join(","),
            None => ls.iter().map(u16::to_string).collect::<Vec<_>>().join(","),
        },
        ScopeValue::Ints(_) | ScopeValue::Layers(_) => String::new(),
    }
}

/// The number of decimals a value needs: written with 10 decimals, the digits left
/// after the point once trailing zeros are dropped.
fn decimals(v: f64) -> usize {
    let s = format!("{v:.10}");
    s.find('.')
        .map_or(0, |p| s.trim_end_matches('0').len().saturating_sub(p + 1))
}

/// Writes a length in internal units the way scopes show it: in millimetres when
/// that needs fewer decimals than mils, otherwise in mils, with no space before the
/// unit.
#[must_use]
pub fn format_length(v: i32) -> String {
    let mm = f64::from(v) * 3.125e-6;
    let mil = f64::from(v) / 8128.0;
    let (dm, dmil) = (decimals(mm), decimals(mil));
    if dm < dmil {
        format!("{mm:.dm$}mm")
    } else {
        format!("{mil:.dmil$}mil")
    }
}

/// The display name of an object type.
#[must_use]
pub fn object_type_display_name(n: i32) -> &'static str {
    match n {
        3 => "Board Sketch",
        5 => "Bus Definition",
        12 | 17 | 32 => "Component",
        61 => "DRC Result",
        _ => object_type_name(n),
    }
}

/// The object type names by number; numbers with no name are "None".
#[must_use]
pub fn object_type_name(n: i32) -> &'static str {
    match n {
        0 => "Airwire",
        1 => "Attribute",
        2 => "Board",
        3 => "BoardSketch",
        4 => "Bus",
        5 => "BusDefinition",
        6 => "Bus Wire",
        7 => "Circle",
        8 => "PCB Sketch",
        9 => "Construction Geometry",
        10 => "Dimension",
        11 => "Drawing",
        12 => "Device",
        13 => "Frame",
        14 => "Gate",
        15 => "Group",
        16 => "Hole",
        17 | 32 => "Part",
        18 => "Junction",
        19 => "Label",
        20 => "Layer",
        22 => "Line",
        23 => "LineHandler",
        24 => "Module Instance",
        25 => "Module",
        26 => "NamedView",
        27 => "Net",
        28 => "NetClass",
        29 => "Pad",
        33 => "Pin",
        34 => "PinRef",
        35 => "PointHandler",
        36 => "Port",
        37 => "Port Instance",
        38 => "Polygon",
        39 => "Polygon Edge",
        40 => "Solid Polygon Shape",
        41 => "Polygon Cutout",
        42 => "Copper Pour",
        43 => "Probe",
        44 => "Rectangle",
        45 => "Schematic",
        46 => "Sheet",
        47 => "Signal",
        48 => "Smd",
        49 => "Spline",
        50 => "Symbol",
        51 => "Teardrop",
        52 => "Text",
        53 => "Unconnect Mark",
        54 => "Via",
        55 => "Via Stitching",
        56 => "Wire",
        57 => "Segment",
        63 => "Contact",
        _ => "None",
    }
}

/// The object type a name gives: the first number 0..67 whose name matches without
/// case, else 42 for "Polygon Pour", else 68.
#[must_use]
pub fn object_type_from_name(name: &str) -> i32 {
    (0..68)
        .find(|n| caseless(object_type_name(*n), name))
        .unwrap_or_else(|| {
            if caseless("Polygon Pour", name) {
                42
            } else {
                68
            }
        })
}

fn caseless(a: &str, b: &str) -> bool {
    a.to_lowercase() == b.to_lowercase()
}

// ------------------------------------------------------------ evaluation --

/// What kind of object a scope looks at.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ObjectKind {
    /// A copper or other wire.
    Wire,
    /// A through-hole pad.
    Pad,
    /// A surface pad.
    Smd,
    /// A via.
    Via,
    /// A copper pour.
    Pour,
    /// A cutout of a pour.
    PolyCutout,
    /// A free text.
    Text,
    /// An attribute text.
    Attribute,
    /// A signal.
    Signal,
    /// Anything else.
    Other,
}

/// A via's layer span and drill, for the via predicates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ViaSpan {
    /// The first copper layer (1-based, flattened).
    pub start: u16,
    /// The last copper layer.
    pub end: u16,
    /// The drill, 0 for the rules' default.
    pub drill: i32,
}

/// The facts about one object that the scope predicates read.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ScopeObject {
    /// The kind.
    pub kind: ObjectKind,
    /// The object type number ([`object_type_name`]).
    pub object_type: i32,
    /// The object's own layer when it has one.
    pub layer: Option<u16>,
    /// Every layer the object is on.
    pub on_layers: Vec<u16>,
    /// For a pad or via, the layers it spans; empty when it spans none.
    pub span: Option<Vec<u16>>,
    /// The signal the object is or belongs to as a contact: name and class.
    pub signal: Option<(String, i32)>,
    /// The element the object belongs to.
    pub element: Option<String>,
    /// For an attribute of an element, the attribute name.
    pub element_attribute: Option<String>,
    /// For a via, its span and drill.
    pub via: Option<ViaSpan>,
    /// For a pad or via, the layers on which it has no annular ring.
    pub ringless_layers: Vec<u16>,
    /// The bounding box (min x, min y, max x, max y).
    pub bounds: (i32, i32, i32, i32),
}

/// One via type of the stack-up: the layer pair it drills between, a second pair
/// it may also stand for, and whether it is a micro via.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct ViaPair {
    /// The layer pair.
    pub pair: (u16, u16),
    /// The second pair, used only when both its layers are above zero.
    pub alternate: Option<(u16, u16)>,
    /// Whether the via type is a micro via.
    pub micro: bool,
}

impl ViaPair {
    /// Whether the type joins the two layers, in either order.
    #[must_use]
    pub fn joins(&self, a: u16, b: u16) -> bool {
        let m = |(x, y): (u16, u16)| (x == a && y == b) || (x == b && y == a);
        m(self.pair) || self.alternate.is_some_and(|p| p.0 > 0 && p.1 > 0 && m(p))
    }
}

/// The design facts the scope predicates read.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ScopeContext {
    /// The outermost copper layers of the stack, top and bottom.
    pub outer: (u16, u16),
    /// The copper layers the stack uses.
    pub used_layers: Vec<u16>,
    /// The micro via drill limit from the rules, when set.
    pub micro_via_drill: Option<i32>,
    /// The rules' default via drill.
    pub default_drill: i32,
    /// The via types the stack-up offers, in order.
    pub via_pairs: Vec<ViaPair>,
    /// Net class numbers that exist with a name.
    pub classes: Vec<i32>,
    /// Layers that exist with a name.
    pub layers: Vec<u16>,
    /// Signal layers of the stack.
    pub signal_layers: Vec<u16>,
    /// Signal names.
    pub signals: Vec<String>,
    /// Element names.
    pub elements: Vec<String>,
    /// Whether a document stands behind the scope; without one every term counts.
    pub has_document: bool,
}

impl ScopeContext {
    fn is_micro_via(&self, v: ViaSpan) -> bool {
        let drill = if v.drill == 0 {
            self.default_drill
        } else {
            v.drill
        };
        if (v.start, v.end) == self.outer {
            return false;
        }
        let used = self
            .used_layers
            .iter()
            .filter(|l| (v.start..=v.end).contains(l))
            .count();
        if used >= 3 {
            return false;
        }
        // The first via type of the stack-up between the two layers decides; with
        // none, a micro via is allowed.
        let allowed = self
            .via_pairs
            .iter()
            .find(|p| p.joins(v.start, v.end))
            .is_none_or(|p| p.micro);
        self.micro_via_drill.is_some_and(|m| drill < m) && allowed
    }

    fn outer_inside(&self, v: ViaSpan) -> (bool, bool) {
        let inside = |l: u16| (v.start..=v.end).contains(&l);
        (inside(self.outer.0), inside(self.outer.1))
    }
}

/// The net classes a scope names when it is a class scope: exactly one term, testing
/// one class (19) or a list of classes (20).
///
/// A single class of 0 or more gives that class; a non-empty list gives the list;
/// any other value of such a term gives an empty list. A negative class, an empty
/// list, or any other scope is not a class scope.
#[must_use]
pub fn class_scope(terms: &[Term]) -> Option<Vec<i32>> {
    let [t] = terms else {
        return None;
    };
    if !matches!(t.predicate.0, 19 | 20) {
        return None;
    }
    match &t.value {
        ScopeValue::Int(n) => (*n >= 0).then(|| vec![*n]),
        ScopeValue::Ints(v) => (!v.is_empty()).then(|| v.clone()),
        _ => Some(Vec::new()),
    }
}

/// Whether a term counts: a term naming a class, signal, component or layer the
/// document does not have is left out of the scope.
#[must_use]
pub fn term_counts(term: &Term, ctx: &ScopeContext) -> bool {
    if !ctx.has_document {
        return true;
    }
    match (term.predicate.0, &term.value) {
        (19, ScopeValue::Int(c)) => *c < 0 || ctx.classes.contains(c),
        (20, ScopeValue::Ints(cs)) => cs.iter().all(|c| ctx.classes.contains(c)),
        (21, ScopeValue::Text(s)) => s.is_empty() || ctx.signals.contains(s),
        (22, ScopeValue::Text(s)) => s.is_empty() || ctx.elements.contains(s),
        (23, ScopeValue::Text(s)) => s.is_empty(),
        (24 | 26, ScopeValue::Int(l)) => {
            if *l < 0 {
                return true;
            }
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let l = *l as u16;
            ctx.layers.contains(&l) && (term.predicate.0 == 24 || ctx.signal_layers.contains(&l))
        }
        (25 | 27 | 28 | 29, ScopeValue::Layers(ls)) => ls.iter().all(|l| {
            ctx.layers.contains(l) && (term.predicate.0 == 25 || ctx.signal_layers.contains(l))
        }),
        _ => true,
    }
}

fn is_signal_layer(l: u16) -> bool {
    (1..=16).contains(&l)
}

/// Whether a scope holds for an object: every counting term must hold.
#[must_use]
pub fn scope_holds(terms: &[Term], obj: &ScopeObject, ctx: &ScopeContext) -> bool {
    terms
        .iter()
        .filter(|t| term_counts(t, ctx))
        .all(|t| term_holds(t, obj, ctx))
}

/// Whether one term holds for an object.
#[must_use]
#[allow(clippy::too_many_lines)]
pub fn term_holds(term: &Term, obj: &ScopeObject, ctx: &ScopeContext) -> bool {
    use ObjectKind as K;
    let neg = term.negated || term.operator == Some(Operator::NotEqual);
    let flip = |b: bool| b != neg;
    let copper = obj.layer.is_some_and(is_signal_layer);
    let is = |k: K| obj.kind == k;
    match term.predicate.0 {
        0 => true,
        1 => flip(copper && !is(K::PolyCutout)),
        2 => flip(copper && !is(K::Smd) && !is(K::Pad) && !is(K::Via) && !is(K::PolyCutout)),
        3 => flip(is(K::Pad)),
        4 => flip(is(K::Smd)),
        5 => flip(is(K::Via)),
        6 => flip(is(K::Pad) || is(K::Smd)),
        7 | 8 => flip(is(K::Pad) || is(K::Via)),
        9..=12 => match obj.via {
            None => neg,
            Some(v) => {
                let (top, bottom) = ctx.outer_inside(v);
                let micro = ctx.is_micro_via(v);
                flip(match term.predicate.0 {
                    9 => (v.start, v.end) == ctx.outer,
                    10 => micro,
                    11 => top != bottom && !micro,
                    _ => !top && !bottom && !micro,
                })
            }
        },
        13 => flip(is(K::Text) || is(K::Attribute)),
        14 | 15 => match &obj.element_attribute {
            Some(name) if is(K::Attribute) => {
                let want = if term.predicate.0 == 14 {
                    "NAME"
                } else {
                    "VALUE"
                };
                flip(name == want)
            }
            _ => neg,
        },
        16 => flip(is(K::Attribute)),
        17 => flip(obj.signal.is_some()),
        18 => flip(is(K::Pour)),
        19 => match (&term.value, &obj.signal) {
            (ScopeValue::Int(c), Some((_, class))) if *c >= 0 => flip(class == c),
            _ => false,
        },
        20 => match (&term.value, &obj.signal) {
            (ScopeValue::Ints(cs), Some((_, class))) if !cs.is_empty() => flip(cs.contains(class)),
            _ => false,
        },
        21 => match (&term.value, &obj.signal) {
            (ScopeValue::Text(s), Some((name, _))) if !s.is_empty() => flip(name == s),
            _ => false,
        },
        22 => match (&term.value, &obj.element) {
            (ScopeValue::Text(s), Some(name)) if !s.is_empty() => flip(name == s),
            _ => false,
        },
        23 => false,
        24 => match &term.value {
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            ScopeValue::Int(l) if *l >= 0 => flip(obj.on_layers.contains(&(*l as u16))),
            _ => false,
        },
        25 => match &term.value {
            ScopeValue::Layers(ls) if !ls.is_empty() => {
                flip(ls.iter().any(|l| obj.on_layers.contains(l)))
            }
            _ => false,
        },
        26 => match &term.value {
            ScopeValue::Int(l) => {
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                let l = *l as u16;
                if !is_signal_layer(l) {
                    return false;
                }
                match &obj.span {
                    Some(span) if !span.is_empty() => flip(span.contains(&l)),
                    _ => flip(obj.on_layers.contains(&l)),
                }
            }
            _ => false,
        },
        27 => match &term.value {
            ScopeValue::Layers(ls) if !ls.is_empty() => match &obj.span {
                Some(span) if !span.is_empty() => flip(ls.iter().any(|l| span.contains(l))),
                _ => flip(ls.iter().any(|l| obj.on_layers.contains(l))),
            },
            _ => false,
        },
        28 | 29 => match &term.value {
            ScopeValue::Layers(ls) if !ls.is_empty() && (is(K::Pad) || is(K::Via)) => {
                let want_ring = term.predicate.0 == 28;
                let all = ls.iter().all(|l| {
                    obj.on_layers.contains(l) && (obj.ringless_layers.contains(l) != want_ring)
                });
                flip(all)
            }
            _ => false,
        },
        30 => match &term.value {
            ScopeValue::ObjectType(t) if *t != 68 => flip(obj.object_type == *t),
            _ => false,
        },
        31 => match (&term.value, &obj.signal) {
            (ScopeValue::Text(s), Some((name, _))) if !s.is_empty() => {
                let paired = name.chars().count() >= 3
                    && s.contains(name.as_str())
                    && (name.ends_with("_P") || name.ends_with("_N"));
                flip(paired)
            }
            _ => false,
        },
        32 => match &term.value {
            ScopeValue::Area(x1, y1, x2, y2) if x2 >= x1 => {
                let (bx1, by1, bx2, by2) = obj.bounds;
                let meets = !(*x2 < bx1 || bx2 < *x1 || *y2 < by1 || by2 < *y1);
                flip(meets)
            }
            _ => false,
        },
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keywords_and_names_line_up() {
        assert_eq!(Predicate::from_keyword("all"), Some(Predicate::ALL));
        assert_eq!(Predicate::from_keyword("area"), Some(Predicate::AREA));
        assert_eq!(Predicate::from_keyword("Area"), None);
        assert_eq!(Predicate(5).display_name(), "Is Via");
        assert_eq!(Predicate(5).negated_display_name(), Some("Not Via"));
        assert_eq!(
            Predicate(18).negated_display_name(),
            Some("Not Copper Pour")
        );
        assert_eq!(Predicate(0).negated_display_name(), None);
        assert_eq!(Predicate(19).negated_display_name(), None);
        assert!(Predicate::CLASS.takes_value());
        assert!(!Predicate(18).takes_value());
    }

    #[test]
    fn terms_join_with_and_and_negate_with_a_bang() {
        let t = parse_scope("!is_via && is_copper").unwrap();
        assert_eq!(t.len(), 2);
        assert!(t[0].negated && t[0].predicate == Predicate(5));
        assert!(!t[1].negated);
        // The separator needs its spaces; empty terms are skipped.
        assert_eq!(parse_scope("is_via&&is_pad"), None);
        assert_eq!(
            parse_scope("is_via &&  && is_pad").map(|t| t.len()),
            Some(2)
        );
        assert_eq!(parse_scope("is_via && "), parse_scope("is_via"));
        assert_eq!(parse_scope(""), None);
        assert_eq!(parse_scope(" !is_via"), None, "the bang must come first");
        assert!(parse_scope("! is_via").unwrap()[0].negated);
    }

    #[test]
    fn comparing_terms_read_their_values() {
        let t = parse_scope("class=3 && signal!= GND ").unwrap();
        assert_eq!(t[0].value, ScopeValue::Int(3));
        assert_eq!(t[0].operator, None);
        assert_eq!(t[1].operator, Some(Operator::NotEqual));
        assert_eq!(t[1].value, ScopeValue::Text("GND".into()));
        assert_eq!(
            parse_scope("classes=1, 2,3").unwrap()[0].value,
            ScopeValue::Ints(vec![1, 2, 3])
        );
        assert_eq!(parse_scope("classes=1,,3"), None);
        assert_eq!(
            parse_scope("layers=1,65537").unwrap()[0].value,
            ScopeValue::Layers(vec![1, 1])
        );
        assert_eq!(parse_scope("class=x"), None);
        // A comparing predicate with no value adds no term.
        assert_eq!(parse_scope("class"), None);
        // Each further piece adds a term.
        assert_eq!(parse_scope("class=1=2").unwrap().len(), 2);
        assert_eq!(parse_scope("is_pad=1").unwrap().len(), 2);
    }

    #[test]
    fn object_types_match_without_case() {
        assert_eq!(object_type_from_name("via"), 54);
        assert_eq!(object_type_from_name("Part"), 17);
        assert_eq!(object_type_from_name("none"), 21);
        assert_eq!(object_type_from_name("polygon pour"), 42);
        assert_eq!(object_type_from_name("Copper Pour"), 42);
        assert_eq!(object_type_from_name("x"), 68);
        assert_eq!(
            parse_scope("object_type=Wire").unwrap()[0].value,
            ScopeValue::ObjectType(56)
        );
    }

    #[test]
    fn lengths_take_the_first_unit_they_begin() {
        assert_eq!(parse_length("1mm", LengthUnit::Inch), Some(320_000));
        assert_eq!(parse_length("1m", LengthUnit::Inch), Some(320), "m is mic");
        assert_eq!(parse_length("2MIL", LengthUnit::Inch), Some(16_256));
        assert_eq!(parse_length("1in", LengthUnit::Mm), Some(8_128_000));
        assert_eq!(parse_length("0.5", LengthUnit::Inch), Some(4_064_000));
        assert_eq!(parse_length("1cm", LengthUnit::Inch), None);
        assert_eq!(parse_length("mm", LengthUnit::Inch), None);
        assert_eq!(parse_length("-0.0000001", LengthUnit::Mic), Some(0));
        assert_eq!(parse_length("-1.5mic", LengthUnit::Inch), Some(-480));
    }

    #[test]
    fn areas_default_to_the_whole_square_and_order_corners() {
        assert_eq!(
            parse_scope("area=1 1 0 0").unwrap()[0].value,
            ScopeValue::Area(0, 0, 8_128_000, 8_128_000)
        );
        assert_eq!(
            parse_scope("area=0").unwrap()[0].value,
            ScopeValue::Area(-640_000_000, -640_000_000, 0, 640_000_000)
        );
        assert_eq!(
            parse_scope("area=1  2"),
            None,
            "an empty piece does not read"
        );
    }
}

#[cfg(test)]
mod eval_tests {
    use super::*;

    fn via(start: u16, end: u16, drill: i32) -> ScopeObject {
        ScopeObject {
            kind: ObjectKind::Via,
            object_type: 54,
            layer: None,
            on_layers: (start..=end).collect(),
            span: Some((start..=end).collect()),
            signal: Some(("GND".into(), 1)),
            element: None,
            element_attribute: None,
            via: Some(ViaSpan { start, end, drill }),
            ringless_layers: vec![],
            bounds: (0, 0, 10, 10),
        }
    }

    fn wire(layer: u16) -> ScopeObject {
        ScopeObject {
            kind: ObjectKind::Wire,
            object_type: 56,
            layer: Some(layer),
            on_layers: vec![layer],
            span: None,
            signal: None,
            element: None,
            element_attribute: None,
            via: None,
            ringless_layers: vec![],
            bounds: (100, 100, 200, 200),
        }
    }

    fn ctx() -> ScopeContext {
        ScopeContext {
            outer: (1, 16),
            used_layers: vec![1, 2, 15, 16],
            micro_via_drill: Some(5000),
            default_drill: 10_000,
            ..ScopeContext::default()
        }
    }

    fn holds(s: &str, o: &ScopeObject) -> bool {
        scope_holds(&parse_scope(s).unwrap(), o, &ctx())
    }

    #[test]
    fn via_kinds_follow_the_span_and_drill() {
        assert!(holds("is_thruvia", &via(1, 16, 0)));
        assert!(holds("is_blindvia", &via(1, 15, 8000)));
        assert!(
            holds("is_microvia", &via(1, 2, 3000)),
            "two used layers, small drill"
        );
        assert!(
            !holds("is_blindvia", &via(1, 2, 3000)),
            "a micro via is not blind"
        );
        assert!(holds("is_buriedvia", &via(2, 15, 8000)));
        assert!(
            holds("!is_thruvia", &wire(1)),
            "a negated via test holds off vias"
        );
        assert!(!holds("is_thruvia", &wire(1)));
    }

    #[test]
    fn copper_tests_read_the_layer_and_kind() {
        assert!(holds("is_copper", &wire(1)));
        assert!(!holds("is_copper", &wire(21)));
        assert!(holds("!is_copper", &wire(21)));
        assert!(holds("is_wire_polygon", &wire(16)));
        assert!(holds("is_pad_via && multilayer_object", &via(1, 16, 0)));
    }

    #[test]
    fn comparing_terms_need_the_property() {
        assert!(holds("class=1", &via(1, 16, 0)));
        assert!(!holds("class!=1", &via(1, 16, 0)));
        assert!(
            !holds("class!=1", &wire(1)),
            "no signal, no match either way"
        );
        assert!(holds("signal=GND", &via(1, 16, 0)));
        assert!(
            !holds("signal=gnd", &via(1, 16, 0)),
            "names compare exactly"
        );
        assert!(holds("signal_layer=5", &via(1, 16, 0)));
        assert!(holds("signal_layer=1", &wire(1)));
        assert!(!holds("signal_layer=21", &wire(21)), "not a signal layer");
        assert!(holds("object_type=via", &via(1, 16, 0)));
        assert!(!holds("object_type=nonsense", &via(1, 16, 0)));
    }

    #[test]
    fn areas_hold_when_the_bounds_meet() {
        let w = wire(1);
        assert!(scope_holds(
            &[Term {
                value: ScopeValue::Area(150, 150, 300, 300),
                ..Term::new(Predicate::AREA, false)
            }],
            &w,
            &ctx()
        ));
        assert!(!scope_holds(
            &[Term {
                value: ScopeValue::Area(201, 0, 300, 300),
                ..Term::new(Predicate::AREA, false)
            }],
            &w,
            &ctx()
        ));
    }

    #[test]
    fn terms_naming_missing_things_are_left_out() {
        let mut c = ctx();
        c.has_document = true;
        c.classes = vec![0, 1];
        let t = parse_scope("class=7 && is_via").unwrap();
        assert!(!term_counts(&t[0], &c));
        assert!(
            scope_holds(&t, &via(1, 16, 0), &c),
            "the class term is left out"
        );
        assert!(!scope_holds(&t, &wire(1), &c));
    }
}

#[cfg(test)]
mod format_tests {
    use super::*;

    #[test]
    fn brackets_wrap_the_joining_word() {
        let mut t = parse_scope("is_via && class=2 && !is_pad").unwrap();
        t[0].bracket = Bracket::Open;
        t[1].bracket = Bracket::Close;
        t[1].connective = Some(Connective::Or);
        assert_eq!(
            format_scope(&t, false, None),
            "(is_via && class=2 || )!is_pad"
        );
        assert_eq!(
            format_scope(&t, true, None),
            "(Is Via And In Net Class=2 Or )!Is Pad"
        );
    }

    #[test]
    fn display_values_use_names() {
        let names = ScopeNames {
            classes: vec![(2, "power".into())],
            layers: vec![(1, "Top".into())],
        };
        let t = parse_scope("class!=2 && layers=1,5 && object_type=Part").unwrap();
        assert_eq!(
            format_scope(&t, true, Some(&names)),
            "In Net Class!=power And On Layers=Top And Object Type=Component"
        );
        assert_eq!(
            format_scope(&t, false, Some(&names)),
            "class!=2 && layers=1,5 && object_type=part"
        );
    }

    #[test]
    fn lengths_pick_the_shorter_unit() {
        assert_eq!(format_length(320_000), "1mm");
        assert_eq!(format_length(8_128_000), "1000mil");
        assert_eq!(format_length(8128), "1mil");
        assert_eq!(format_length(0), "0mil");
        assert_eq!(format_length(160_000), "0.5mm");
    }
}
