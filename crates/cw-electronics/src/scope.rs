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
    fn new(predicate: Predicate, flag: bool) -> Self {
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
