//! The visual styles a new drawing holds: their property values, the operation recorded
//! with each property, and the colour-index lookup the formats use for true colours.
//!
//! Every style starts from one set of property defaults and its type then changes some of
//! them. The writers record the first 58 properties (the 28 of the 2010 layout for that
//! release); each property's value has one of five kinds.

use std::sync::LazyLock;

/// The number of properties the 2013 and later layouts record.
pub const RECORDED_PROPERTIES: usize = 58;

/// The number of properties the 2010 layout records.
pub const PROPERTIES_2010: usize = 28;

/// The colour of a visual style property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StyleColor {
    /// The layer's colour.
    ByLayer,
    /// A colour index 1–255.
    Index(u8),
    /// No colour.
    NoColor,
    /// A true colour (red, green, blue).
    Rgb([u8; 3]),
}

impl StyleColor {
    /// The colour as the binary format records it: the method in the top byte, then red,
    /// green and blue.
    #[must_use]
    pub fn value(self) -> u32 {
        match self {
            Self::ByLayer => 0xc000_0000,
            Self::Index(i) => 0xc300_0000 | u32::from(i),
            Self::NoColor => 0xc800_0000,
            Self::Rgb([r, g, b]) => {
                0xc200_0000 | (u32::from(r) << 16) | (u32::from(g) << 8) | u32::from(b)
            }
        }
    }

    /// The colour index the text format records: 256 for the layer's colour, 257 for no
    /// colour, the nearest palette entry for a true colour.
    #[must_use]
    pub fn index(self) -> i32 {
        match self {
            Self::ByLayer => 256,
            Self::Index(i) => i32::from(i),
            Self::NoColor => 257,
            Self::Rgb(rgb) => i32::from(nearest_index(rgb)),
        }
    }

    /// The red, green and blue value the text format records after the index, for a true
    /// colour only.
    #[must_use]
    pub fn true_color(self) -> Option<u32> {
        match self {
            Self::Rgb([r, g, b]) => Some((u32::from(r) << 16) | (u32::from(g) << 8) | u32::from(b)),
            _ => None,
        }
    }
}

/// The value of one property.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StyleValue {
    /// A flag.
    Bool(bool),
    /// A whole number (also bit sets).
    Int(i32),
    /// A real number.
    Real(f64),
    /// A colour.
    Color(StyleColor),
    /// A text (a file name).
    Text(&'static str),
}

impl StyleValue {
    /// The whole number of an integer property; 0 for any other kind.
    #[must_use]
    pub fn int(self) -> i32 {
        match self {
            Self::Int(v) => v,
            _ => 0,
        }
    }

    /// The real number of a real property; 0 for any other kind.
    #[must_use]
    pub fn real(self) -> f64 {
        match self {
            Self::Real(v) => v,
            _ => 0.0,
        }
    }

    /// The flag of a flag property; false for any other kind.
    #[must_use]
    pub fn flag(self) -> bool {
        matches!(self, Self::Bool(true))
    }

    /// The colour of a colour property; the layer's colour for any other kind.
    #[must_use]
    pub fn color(self) -> StyleColor {
        match self {
            Self::Color(c) => c,
            _ => StyleColor::ByLayer,
        }
    }
}

/// One visual style: its name, type, whether it is for internal use, and its properties
/// with their operations.
#[derive(Clone, Debug, PartialEq)]
pub struct VisualStyleDef {
    /// The name (the dictionary key).
    pub name: &'static str,
    /// The style type.
    pub style_type: i32,
    /// Whether the style is for internal use only (not listed for the user).
    pub internal_use: bool,
    /// The recorded properties, in property order.
    pub props: [StyleValue; RECORDED_PROPERTIES],
    /// The operation recorded with each property: 0 inherit, 1 set, 2 disable.
    pub ops: [i16; RECORDED_PROPERTIES],
}

impl VisualStyleDef {
    /// The style of a type with its name, as a new drawing creates it.
    #[must_use]
    pub fn new(name: &'static str, style_type: i32) -> Self {
        let (props, ops) = preset(style_type);
        Self {
            name,
            style_type,
            internal_use: internal_use(style_type),
            props,
            ops,
        }
    }
}

/// The visual styles of a new drawing, in the order it creates them.
pub static DEFAULT_VISUAL_STYLES: LazyLock<Vec<VisualStyleDef>> = LazyLock::new(|| {
    [
        ("Flat", 0),
        ("FlatWithEdges", 1),
        ("Gouraud", 2),
        ("GouraudWithEdges", 3),
        ("Basic", 7),
        ("2dWireframe", 4),
        ("Wireframe", 5),
        ("Hidden", 6),
        ("Conceptual", 9),
        ("Realistic", 8),
        ("Dim", 11),
        ("Brighten", 12),
        ("Thicken", 13),
        ("Linepattern", 14),
        ("Facepattern", 15),
        ("ColorChange", 16),
        ("Shades of Gray", 23),
        ("Sketchy", 24),
        ("X-Ray", 25),
        ("Shaded with edges", 26),
        ("Shaded", 27),
        ("JitterOff", 20),
        ("OverhangOff", 21),
        ("EdgeColorOff", 22),
    ]
    .into_iter()
    .map(|(n, t)| VisualStyleDef::new(n, t))
    .collect()
});

/// Whether a style of a type is for internal use only: the flat and smooth shading
/// styles, the basic style and the effect styles.
fn internal_use(style_type: i32) -> bool {
    matches!(style_type, 0..=3 | 7 | 11..=16 | 20..=22)
}

/// The value every property starts from.
fn default_value(i: usize) -> StyleValue {
    use StyleColor as C;
    use StyleValue::{Bool, Color, Int, Real, Text};
    match i {
        0 | 1 | 19 | 53 => Int(2),
        2 | 3 | 22 | 23 | 27 | 40 | 58 => Int(0),
        4 => Real(0.6),
        5 => Real(30.0),
        6 | 61 => Color(C::Rgb([255, 255, 255])),
        7 | 11 | 12 | 17 | 25 => Int(1),
        8 => Int(4),
        9 | 15 | 20 => Color(C::Index(7)),
        10 => Color(C::NoColor),
        13 | 16 | 39 | 52 | 56 | 57 => Real(1.0),
        14 => Int(8),
        18 => Int(6),
        21 => Int(5),
        26 | 38 | 60 => Real(0.0),
        // The draw-order flag starts off and the lighting flag on.
        28 => Bool(false),
        29 | 30 => Bool(true),
        37 | 42 | 46 | 47 | 48 | 50 => Int(50),
        41 | 62 => Color(C::Rgb([0, 0, 0])),
        43 => Int(3),
        44 => Color(C::Rgb([0, 0, 255])),
        51 => Color(C::ByLayer),
        54 => Text("strokes_ogs.tif"),
        59 => Real(20.0),
        _ => Bool(false),
    }
}

/// The properties and operations of a style type.
fn preset(
    style_type: i32,
) -> (
    [StyleValue; RECORDED_PROPERTIES],
    [i16; RECORDED_PROPERTIES],
) {
    let mut s = Preset {
        p: std::array::from_fn(default_value),
        ops: std::array::from_fn(|i| if i == 51 || i == 52 { 0 } else { 1 }),
    };
    s.apply(style_type);
    (s.p, s.ops)
}

struct Preset {
    p: [StyleValue; RECORDED_PROPERTIES],
    ops: [i16; RECORDED_PROPERTIES],
}

impl Preset {
    fn int(&mut self, i: usize, v: i32) {
        self.p[i] = StyleValue::Int(v);
    }

    fn real(&mut self, i: usize, v: f64) {
        self.p[i] = StyleValue::Real(v);
    }

    fn flag(&mut self, i: usize, v: bool) {
        self.p[i] = StyleValue::Bool(v);
    }

    fn color(&mut self, i: usize, c: StyleColor) {
        self.p[i] = StyleValue::Color(c);
    }

    /// Sets or clears bits of a bit-set property.
    fn bits(&mut self, i: usize, bits: i32, on: bool) {
        let v = self.p[i].int();
        self.p[i] = StyleValue::Int(if on { v | bits } else { v & !bits });
    }

    fn flat(&mut self) {
        self.bits(3, 2, true);
        self.int(0, 2);
        self.int(1, 1);
        self.int(2, 1);
        self.int(7, 0);
        self.bits(25, 0xc, true);
        self.bits(8, 4, false);
    }

    fn gouraud(&mut self) {
        self.bits(3, 2, true);
        self.int(0, 2);
        self.int(1, 2);
        self.int(2, 1);
        self.int(7, 0);
        self.bits(14, 8, false);
        self.bits(25, 0xc, true);
        self.bits(8, 4, false);
    }

    /// The edges the "with edges" styles add to their shading.
    fn with_edges(&mut self) {
        self.int(7, 1);
        self.color(15, StyleColor::NoColor);
        self.bits(14, 8, false);
        self.color(10, StyleColor::NoColor);
        self.bits(8, 4, false);
    }

    fn wireframe_2d(&mut self) {
        self.int(0, 0);
        self.color(15, StyleColor::NoColor);
        self.bits(14, 8, false);
        self.flag(28, true);
        self.flag(30, false);
    }

    fn apply(&mut self, style_type: i32) {
        let grey = |v| StyleColor::Rgb([v, v, v]);
        match style_type {
            0 => self.flat(),
            1 => {
                self.flat();
                self.with_edges();
            }
            2 => self.gouraud(),
            3 => {
                self.gouraud();
                self.with_edges();
            }
            4 => self.wireframe_2d(),
            5 => {
                self.wireframe_2d();
                self.int(21, 3);
                self.flag(28, false);
                self.flag(30, true);
            }
            6 => {
                self.int(0, 1);
                self.int(2, 2);
                self.int(7, 2);
                self.bits(8, 4, false);
                self.bits(8, 2, true);
                self.int(21, 3);
                self.real(13, 40.0);
                self.int(11, 2);
                self.bits(14, 8, false);
                self.color(15, StyleColor::NoColor);
            }
            7 => {
                self.int(0, 1);
                self.int(1, 0);
                self.int(2, 1);
                self.int(7, 0);
            }
            8 => {
                self.bits(8, 4, false);
                self.int(1, 3);
                self.bits(3, 2, true);
                self.int(7, 0);
                self.color(15, StyleColor::NoColor);
                self.bits(25, 0xc, true);
                self.int(21, 3);
            }
            9 => {
                self.int(0, 3);
                self.int(7, 2);
                self.bits(8, 4, false);
                self.bits(8, 2, true);
                self.real(13, 179.0);
                self.int(21, 3);
            }
            11 => self.real(26, -50.0),
            12 => self.real(26, 50.0),
            13 => {
                self.int(17, 1);
                self.bits(14, 4, true);
            }
            14 => {
                self.int(11, 7);
                self.int(12, 7);
            }
            16 => {
                self.int(2, 3);
                self.int(14, 8);
                self.color(6, grey(128));
                self.color(15, grey(128));
            }
            20..=22 => {
                // Only the edge modifiers are recorded, with the disable operation.
                self.ops = [0; RECORDED_PROPERTIES];
                self.ops[14] = 2;
                let bit = match style_type {
                    20 => 2,
                    21 => 1,
                    _ => 8,
                };
                self.bits(14, bit, true);
            }
            23 => {
                self.int(2, 3);
                self.int(7, 2);
                self.real(13, 40.0);
                self.int(8, 2);
                self.int(21, 3);
                self.color(10, StyleColor::Index(7));
            }
            24 => {
                self.int(0, 1);
                self.int(2, 2);
                self.int(7, 2);
                self.int(8, 2);
                self.bits(14, 3, true);
                self.int(21, 6);
                self.real(13, 40.0);
                self.color(10, StyleColor::Index(7));
            }
            25 => {
                self.int(3, 1);
                self.real(4, 0.5);
                self.int(2, 1);
                self.bits(25, 0xc, true);
                self.int(7, 1);
                self.bits(8, 4, false);
                self.int(21, 3);
            }
            26 => {
                self.int(2, 1);
                self.int(7, 1);
                self.bits(8, 2, true);
                self.color(15, StyleColor::NoColor);
                self.color(10, StyleColor::NoColor);
                self.int(21, 3);
                self.int(11, 2);
                self.bits(25, 4, true);
                self.bits(3, 2, true);
                self.bits(8, 4, false);
            }
            27 => {
                self.int(2, 1);
                self.bits(25, 4, true);
                self.int(7, 0);
                self.int(21, 3);
                self.color(20, grey(120));
                self.color(15, StyleColor::NoColor);
                self.bits(3, 2, true);
            }
            // Face pattern keeps the defaults.
            _ => {}
        }
    }
}

/// The red, green and blue of a palette entry 0–255, against a dark background: the six
/// primaries and white, two greys at 8 and 9, 24 hues in five shades each with a pale
/// variant (10–249), and six greys (250–255).
#[must_use]
pub fn palette_rgb(index: u8) -> [u8; 3] {
    const SHADES: [f64; 5] = [1.0, 0.8, 0.6, 0.5, 0.3];
    let (r, g, b, v) = match index {
        0 => return [0, 0, 0],
        1 => (1.0, 0.0, 0.0, 1.0),
        2 => (1.0, 1.0, 0.0, 1.0),
        3 => (0.0, 1.0, 0.0, 1.0),
        4 => (0.0, 1.0, 1.0, 1.0),
        5 => (0.0, 0.0, 1.0, 1.0),
        6 => (1.0, 0.0, 1.0, 1.0),
        7 => return [255, 255, 255],
        8 => return [128, 128, 128],
        9 => return [192, 192, 192],
        10..=249 => {
            let i = i32::from(index);
            let hue = f64::from((i - 10) / 10) * 0.25;
            let sector = hue as i32;
            let frac = hue - f64::from(sector);
            let s = if (i % 10) & 1 == 0 { 1.0 } else { 0.5 };
            let v = SHADES[((i % 10) >> 1) as usize];
            let (r, g, b) = match sector {
                0 => (1.0, 1.0 - (1.0 - frac) * s, 1.0 - s),
                1 => (1.0 - s * frac, 1.0, 1.0 - s),
                2 => (1.0 - s, 1.0, 1.0 - (1.0 - frac) * s),
                3 => (1.0 - s, 1.0 - s * frac, 1.0),
                4 => (1.0 - (1.0 - frac) * s, 1.0 - s, 1.0),
                _ => (1.0, 1.0 - s, 1.0 - s * frac),
            };
            (r, g, b, v)
        }
        _ => {
            let v = 0.8 / 5.0 * f64::from(i32::from(index) - 250) + 0.2;
            (1.0, 1.0, 1.0, v)
        }
    };
    let channel = |c: f64| if c > 0.0 { (c * 255.0 * v) as u8 } else { 0 };
    [channel(r), channel(g), channel(b)]
}

/// The palette entry 1–255 nearest a true colour by squared distance; the first exact
/// match, else the first of the nearest.
#[must_use]
pub fn nearest_index(rgb: [u8; 3]) -> u8 {
    static PALETTE: LazyLock<[[u8; 3]; 256]> =
        LazyLock::new(|| std::array::from_fn(|i| palette_rgb(i as u8)));
    let mut best = (0x80000_i32, 0u8);
    for i in 1..=255u8 {
        let c = PALETTE[usize::from(i)];
        let d = |a: u8, b: u8| (i32::from(a) - i32::from(b)).pow(2);
        let dist = d(rgb[0], c[0]) + d(rgb[1], c[1]) + d(rgb[2], c[2]);
        if dist < best.0 {
            best = (dist, i);
            if dist == 0 {
                break;
            }
        }
    }
    best.1
}

/// The style names in dictionary order, for the writers' tests.
#[cfg(test)]
pub(crate) const SORTED_KEYS: [&str; 24] = [
    "2dWireframe",
    "Basic",
    "Brighten",
    "ColorChange",
    "Conceptual",
    "Dim",
    "EdgeColorOff",
    "Facepattern",
    "Flat",
    "FlatWithEdges",
    "Gouraud",
    "GouraudWithEdges",
    "Hidden",
    "JitterOff",
    "Linepattern",
    "OverhangOff",
    "Realistic",
    "Shaded",
    "Shaded with edges",
    "Shades of Gray",
    "Sketchy",
    "Thicken",
    "Wireframe",
    "X-Ray",
];

#[cfg(test)]
mod tests {
    use super::*;

    fn style(name: &str) -> &'static VisualStyleDef {
        DEFAULT_VISUAL_STYLES
            .iter()
            .find(|v| v.name == name)
            .unwrap()
    }

    #[test]
    fn palette_entries() {
        assert_eq!(palette_rgb(1), [255, 0, 0]);
        assert_eq!(palette_rgb(5), [0, 0, 255]);
        assert_eq!(palette_rgb(10), [255, 0, 0]);
        assert_eq!(palette_rgb(11), [255, 127, 127]);
        assert_eq!(palette_rgb(12), [204, 0, 0]);
        assert_eq!(palette_rgb(18), [76, 0, 0]);
        assert_eq!(palette_rgb(30), [255, 127, 0]);
        assert_eq!(palette_rgb(140), [0, 191, 255]);
        assert_eq!(palette_rgb(250), [51, 51, 51]);
        assert_eq!(palette_rgb(251), [91, 91, 91]);
        assert_eq!(palette_rgb(254), [214, 214, 214]);
        assert_eq!(palette_rgb(255), [255, 255, 255]);
    }

    #[test]
    fn nearest_palette_index() {
        assert_eq!(nearest_index([255, 255, 255]), 7);
        assert_eq!(nearest_index([0, 0, 255]), 5);
        assert_eq!(nearest_index([128, 128, 128]), 8);
        assert_eq!(nearest_index([120, 120, 120]), 8);
        assert_eq!(nearest_index([0, 0, 0]), 18);
        assert_eq!(StyleColor::NoColor.index(), 257);
        assert_eq!(StyleColor::ByLayer.index(), 256);
        assert_eq!(StyleColor::Rgb([1, 2, 3]).true_color(), Some(0x010203));
        assert_eq!(StyleColor::Rgb([1, 2, 3]).value(), 0xc201_0203);
    }

    #[test]
    fn styles_in_creation_order() {
        let names: Vec<_> = DEFAULT_VISUAL_STYLES.iter().map(|v| v.name).collect();
        assert_eq!(names.len(), 24);
        assert_eq!(
            &names[..6],
            [
                "Flat",
                "FlatWithEdges",
                "Gouraud",
                "GouraudWithEdges",
                "Basic",
                "2dWireframe"
            ]
        );
        assert_eq!(names[10], "Dim");
        assert_eq!(names[23], "EdgeColorOff");
        assert!(style("Flat").internal_use && !style("Realistic").internal_use);
        assert!(style("JitterOff").internal_use && !style("Shaded").internal_use);
    }

    #[test]
    fn preset_values() {
        use StyleValue::{Bool, Int, Real};
        let f = style("Flat");
        assert_eq!(
            (f.props[0], f.props[1], f.props[3], f.props[7]),
            (Int(2), Int(1), Int(2), Int(0))
        );
        assert_eq!((f.props[8], f.props[25]), (Int(0), Int(13)));
        let w = style("2dWireframe");
        assert_eq!(
            (w.props[0], w.props[28], w.props[30]),
            (Int(0), Bool(true), Bool(false))
        );
        assert_eq!(w.props[15], StyleValue::Color(StyleColor::NoColor));
        assert_eq!(w.props[14], Int(0));
        let h = style("Hidden");
        assert_eq!(
            (h.props[8], h.props[13], h.props[21]),
            (Int(2), Real(40.0), Int(3))
        );
        let c = style("Conceptual");
        assert_eq!((c.props[0], c.props[13]), (Int(3), Real(179.0)));
        assert_eq!(style("Dim").props[26], Real(-50.0));
        assert_eq!(style("Thicken").props[14], Int(12));
        assert_eq!(style("Sketchy").props[14], Int(11));
        let j = style("JitterOff");
        assert_eq!(j.props[14], Int(10));
        assert_eq!(j.ops.iter().filter(|&&o| o != 0).count(), 1);
        assert_eq!(j.ops[14], 2);
        assert_eq!(style("OverhangOff").props[14], Int(9));
        let x = style("X-Ray");
        assert_eq!((x.props[3], x.props[4]), (Int(1), Real(0.5)));
        let s = style("Shaded");
        assert_eq!(
            s.props[20],
            StyleValue::Color(StyleColor::Rgb([120, 120, 120]))
        );
        assert_eq!((s.props[25], s.props[3]), (Int(5), Int(2)));
        let se = style("Shaded with edges");
        assert_eq!((se.props[8], se.props[11]), (Int(2), Int(2)));
        // Colour and transparency are recorded with the inherit operation.
        assert_eq!((f.ops[51], f.ops[52], f.ops[50]), (0, 0, 1));
        assert_eq!(f.props[54], StyleValue::Text("strokes_ogs.tif"));
    }
}
