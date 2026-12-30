//! Export2D (translators-and-derivatives.md §11): layer templates, the 2D document the
//! DXF and DWG writers take, curve chaining and the spline sampler.
//!
//! A document holds layers, category mapping rules and entities. Geometry is kept in
//! centimetres (the model unit) and scaled to the document's unit by the writers. Curves
//! go in through [`Document::add_curves`]: lines and open circular arcs about the Z axis
//! are joined end to end into chains (one polyline each), everything else stays a single
//! entity, in input order after the chains.

use cw_geom::Curve3D;
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};

use crate::error::{Result, TranslatorError};
use crate::formats::dxf_nurbs::GLOBAL_KNOT_TOLERANCE;

/// `GeometryCategory`: what a piece of flat-pattern or sketch geometry is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum GeometryCategory {
    /// 0.
    OuterProfile,
    /// 1.
    InteriorProfile,
    /// 2.
    BendCenterFront,
    /// 3.
    BendCenterBack,
    /// 4.
    BendExtent,
    /// 5.
    ToolCenterFront,
    /// 6.
    ToolCenterBack,
    /// 7.
    ArcCenter,
    /// 8.
    FeatureProfileFront,
    /// 9.
    FeatureProfileBack,
    /// 10.
    AlternateRepFront,
    /// 11.
    AlternateRepBack,
    /// 12.
    UnconsumedSketch,
    /// 13.
    UnconsumedConstruction,
    /// 14.
    RollLine,
    /// 15.
    RollTangent,
    /// 16.
    Text,
    /// 17.
    MarkingStyle,
    /// 18.
    Construction,
    /// 19.
    Custom,
}

impl GeometryCategory {
    /// Every category in code order.
    pub const ALL: [GeometryCategory; 20] = [
        Self::OuterProfile,
        Self::InteriorProfile,
        Self::BendCenterFront,
        Self::BendCenterBack,
        Self::BendExtent,
        Self::ToolCenterFront,
        Self::ToolCenterBack,
        Self::ArcCenter,
        Self::FeatureProfileFront,
        Self::FeatureProfileBack,
        Self::AlternateRepFront,
        Self::AlternateRepBack,
        Self::UnconsumedSketch,
        Self::UnconsumedConstruction,
        Self::RollLine,
        Self::RollTangent,
        Self::Text,
        Self::MarkingStyle,
        Self::Construction,
        Self::Custom,
    ];

    /// The schema name.
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            Self::OuterProfile => "OuterProfile",
            Self::InteriorProfile => "InteriorProfile",
            Self::BendCenterFront => "BendCenterFront",
            Self::BendCenterBack => "BendCenterBack",
            Self::BendExtent => "BendExtent",
            Self::ToolCenterFront => "ToolCenterFront",
            Self::ToolCenterBack => "ToolCenterBack",
            Self::ArcCenter => "ArcCenter",
            Self::FeatureProfileFront => "FeatureProfileFront",
            Self::FeatureProfileBack => "FeatureProfileBack",
            Self::AlternateRepFront => "AlternateRepFront",
            Self::AlternateRepBack => "AlternateRepBack",
            Self::UnconsumedSketch => "UnconsumedSketch",
            Self::UnconsumedConstruction => "UnconsumedConstruction",
            Self::RollLine => "RollLine",
            Self::RollTangent => "RollTangent",
            Self::Text => "Text",
            Self::MarkingStyle => "MarkingStyle",
            Self::Construction => "Construction",
            Self::Custom => "Custom",
        }
    }

    /// The code (0–19).
    #[must_use]
    pub fn code(self) -> i32 {
        Self::ALL.iter().position(|&c| c == self).unwrap_or(0) as i32
    }

    /// The category of a schema name.
    #[must_use]
    pub fn from_name(name: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|c| c.name() == name)
    }

    /// The category of a code.
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        usize::try_from(code)
            .ok()
            .and_then(|i| Self::ALL.get(i).copied())
    }
}

/// A layer colour: RGB and an AutoCAD colour index (−1 for an explicit RGB colour).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LayerColor {
    /// Red.
    pub r: u8,
    /// Green.
    pub g: u8,
    /// Blue.
    pub b: u8,
    /// The colour index, −1…255.
    pub aci: i32,
}

/// A template layer.
#[derive(Clone, Debug, PartialEq)]
pub struct Layer {
    /// The name.
    pub name: String,
    /// The colour.
    pub color: LayerColor,
    /// The DXF/DWG linetype name.
    pub linetype: String,
    /// The line weight (mm).
    pub line_weight: f64,
    /// Shown by default.
    pub visible: bool,
}

impl Layer {
    /// The default layer `0`: white, colour 7, Continuous, 0.25 mm, shown.
    #[must_use]
    pub fn zero() -> Self {
        Self {
            name: DEFAULT_LAYER.into(),
            color: LayerColor {
                r: 255,
                g: 255,
                b: 255,
                aci: 7,
            },
            linetype: "Continuous".into(),
            line_weight: 0.25,
            visible: true,
        }
    }
}

/// The name of the default layer.
pub const DEFAULT_LAYER: &str = "0";

/// A mapping rule: geometry of a category goes on a layer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MappingRule {
    /// The category.
    pub category: GeometryCategory,
    /// The layer name.
    pub layer_name: String,
}

/// `mapLinetype`: the line style code of a linetype name (case-insensitive): DASHED and
/// HIDDEN 1, BORDER 2, DASHDOT 3, DOT 6, PHANTOM 8, CENTER 9, DIVIDE 11, anything else 0
/// (continuous).
#[must_use]
pub fn map_linetype(name: &str) -> i32 {
    match name.to_uppercase().as_str() {
        "DASHED" | "HIDDEN" => 1,
        "BORDER" => 2,
        "DASHDOT" => 3,
        "DOT" => 6,
        "PHANTOM" => 8,
        "CENTER" => 9,
        "DIVIDE" => 11,
        _ => 0,
    }
}

/// An Export2D layer template.
#[derive(Clone, Debug, PartialEq)]
pub struct LayerTemplate {
    /// The display name.
    pub name: String,
    /// The layers in order.
    pub layers: Vec<Layer>,
    /// The mapping rules in order.
    pub rules: Vec<MappingRule>,
}

/// The built-in template names.
pub const BUILTIN_TEMPLATES: [&str; 3] = ["Fusion Default", "CAM Generic", "Inventor Compatible"];

/// One built-in row: category code, layer name, colour index, linetype, line weight.
type Row = (i32, &'static str, i32, &'static str, f64);

/// The 0.13 mm weight as the templates hold it: a single-precision value widened.
const W13: f64 = 0.13f32 as f64;

const FUSION_DEFAULT: [Row; 5] = [
    (0, "OUTER_PROFILES", 7, "Continuous", 0.5),
    (1, "INTERIOR_PROFILES", 2, "Continuous", 0.5),
    (2, "BEND", 1, "CENTER", 0.25),
    (4, "BEND_EXTENT", 4, "DASHED", W13),
    (16, "TEXT", 3, "Continuous", W13),
];

const CAM_GENERIC: [Row; 19] = [
    (0, "Outer", 7, "Continuous", 0.5),
    (1, "Interior", 2, "Continuous", 0.5),
    (2, "Bend", 1, "CENTER", 0.25),
    (3, "Bend", 1, "CENTER", 0.25),
    (4, "Bend Extent", 4, "DASHED", W13),
    (5, "Tool Center", 6, "CENTER", 0.25),
    (6, "Tool Center", 6, "CENTER", 0.25),
    (7, "Arc Center", 3, "CENTER", W13),
    (8, "Feature", 5, "Continuous", 0.25),
    (9, "Feature", 5, "Continuous", 0.25),
    (10, "Alternate Rep", 4, "Continuous", 0.25),
    (11, "Alternate Rep", 4, "Continuous", 0.25),
    (12, "Sketch", 3, "Continuous", W13),
    (13, "Construction", 7, "DASHED", W13),
    (14, "Roll", 2, "DASHED", 0.25),
    (15, "Roll", 2, "DASHED", 0.25),
    (16, "Text", 3, "Continuous", W13),
    (17, "Text", 3, "Continuous", W13),
    (18, "Construction", 7, "DASHED", W13),
];

const INVENTOR_COMPATIBLE: [Row; 16] = [
    (0, "IV_OUTER_PROFILE", 7, "Continuous", 0.5),
    (1, "IV_INTERIOR_PROFILES", 2, "Continuous", 0.5),
    (2, "IV_BEND", 1, "CENTER", 0.25),
    (3, "IV_BEND_DOWN", 1, "CENTER", 0.25),
    (4, "IV_TANGENT", 4, "DASHED", W13),
    (5, "IV_TOOL_CENTER", 6, "CENTER", 0.25),
    (6, "IV_TOOL_CENTER_DOWN", 6, "CENTER", 0.25),
    (7, "IV_ARC_CENTERS", 3, "CENTER", W13),
    (8, "IV_FEATURE_PROFILES", 5, "Continuous", 0.25),
    (9, "IV_FEATURE_PROFILES_DOWN", 5, "Continuous", 0.25),
    (10, "IV_ALTREP_FRONT", 4, "Continuous", 0.25),
    (11, "IV_ALTREP_BACK", 4, "Continuous", 0.25),
    (12, "IV_UNCONSUMED_SKETCHES", 3, "Continuous", W13),
    (13, "IV_UNCONSUMED_SKETCH_CONSTRUCTION", 3, "DASHED", W13),
    (14, "IV_ROLL", 2, "DASHED", 0.25),
    (15, "IV_ROLL_TANGENT", 2, "DASHED", W13),
];

impl LayerTemplate {
    /// A built-in template by name.
    #[must_use]
    pub fn builtin(name: &str) -> Option<Self> {
        let rows: &[Row] = match name {
            "Fusion Default" => &FUSION_DEFAULT,
            "CAM Generic" => &CAM_GENERIC,
            "Inventor Compatible" => &INVENTOR_COMPATIBLE,
            _ => return None,
        };
        let mut layers: Vec<Layer> = Vec::new();
        let mut rules = Vec::new();
        for &(code, layer, aci, linetype, weight) in rows {
            if !layers.iter().any(|l| l.name == layer) {
                let [r, g, b] = aci_to_rgb(aci);
                layers.push(Layer {
                    name: layer.into(),
                    color: LayerColor { r, g, b, aci },
                    linetype: linetype.into(),
                    line_weight: weight,
                    visible: true,
                });
            }
            if let Some(category) = GeometryCategory::from_code(code) {
                rules.push(MappingRule {
                    category,
                    layer_name: layer.into(),
                });
            }
        }
        // CAM Generic lists its construction layer last.
        if name == "CAM Generic"
            && let Some(i) = layers.iter().position(|l| l.name == "Construction")
        {
            let l = layers.remove(i);
            layers.push(l);
        }
        Some(Self {
            name: name.into(),
            layers,
            rules,
        })
    }

    /// Reads a template from its JSON form. Keys match without regard to case. Missing or
    /// mistyped values take defaults: an empty name, a colour of 255 per channel (white
    /// and index 7 when the colour object is absent), index 7, `Continuous`, 0.25 mm,
    /// shown. Channels are integers cut to their low byte (256 reads 0, −1 reads 255);
    /// a fractional channel takes the default. Every element of the layer list makes a
    /// layer; a rule with an unknown category is dropped, one without a layer name keeps
    /// an empty name. Valid JSON that is not an object reads as an empty template.
    ///
    /// # Errors
    /// Text that is not JSON.
    pub fn from_json(text: &str) -> Result<Self> {
        let v: serde_json::Value = serde_json::from_str(text)
            .map_err(|e| TranslatorError::parse(format!("layer template: {e}")))?;
        let get = |o: &serde_json::Value, k: &str| -> Option<serde_json::Value> {
            o.as_object()?
                .iter()
                .find(|(key, _)| key.eq_ignore_ascii_case(k))
                .map(|(_, v)| v.clone())
        };
        let string = |o: &serde_json::Value, k: &str| {
            get(o, k)
                .and_then(|x| x.as_str().map(str::to_owned))
                .unwrap_or_default()
        };
        let integer = |x: &serde_json::Value| -> Option<i64> {
            if let Some(i) = x.as_i64() {
                return Some(i);
            }
            let f = x.as_f64()?;
            (f.fract() == 0.0 && f.is_finite()).then_some(f as i64)
        };
        let channel = |c: &serde_json::Value, k: &str| {
            get(c, k)
                .as_ref()
                .and_then(integer)
                .map_or(255, |i| i as u8)
        };
        let mut layers = Vec::new();
        if let Some(serde_json::Value::Array(items)) = get(&v, "layers") {
            for l in &items {
                let color = match get(l, "color") {
                    None => LayerColor {
                        r: 255,
                        g: 255,
                        b: 255,
                        aci: 7,
                    },
                    Some(c) => LayerColor {
                        r: channel(&c, "r"),
                        g: channel(&c, "g"),
                        b: channel(&c, "b"),
                        aci: get(&c, "aciIndex")
                            .as_ref()
                            .and_then(integer)
                            .map_or(7, |i| i as i32),
                    },
                };
                layers.push(Layer {
                    name: string(l, "name"),
                    color,
                    linetype: get(l, "linetype")
                        .and_then(|x| x.as_str().map(str::to_owned))
                        .unwrap_or_else(|| "Continuous".into()),
                    line_weight: get(l, "lineWeight")
                        .and_then(|x| x.as_f64())
                        .unwrap_or(0.25),
                    visible: get(l, "visible").and_then(|x| x.as_bool()).unwrap_or(true),
                });
            }
        }
        let mut rules = Vec::new();
        if let Some(serde_json::Value::Array(items)) = get(&v, "mappingRules") {
            for r in &items {
                if let Some(category) = GeometryCategory::from_name(&string(r, "category")) {
                    rules.push(MappingRule {
                        category,
                        layer_name: string(r, "layerName"),
                    });
                }
            }
        }
        Ok(Self {
            name: string(&v, "templateName"),
            layers,
            rules,
        })
    }

    /// The JSON form (the schema's keys).
    #[must_use]
    pub fn to_json(&self) -> String {
        let mut o = serde_json::Map::new();
        o.insert("templateName".into(), self.name.clone().into());
        let layers: Vec<serde_json::Value> = self
            .layers
            .iter()
            .map(|l| {
                serde_json::json!({
                    "name": l.name,
                    "color": {"r": l.color.r, "g": l.color.g, "b": l.color.b, "aciIndex": l.color.aci},
                    "linetype": l.linetype,
                    "lineWeight": l.line_weight,
                    "visible": l.visible,
                })
            })
            .collect();
        o.insert("layers".into(), layers.into());
        let rules: Vec<serde_json::Value> = self
            .rules
            .iter()
            .map(|r| serde_json::json!({"category": r.category.name(), "layerName": r.layer_name}))
            .collect();
        o.insert("mappingRules".into(), rules.into());
        serde_json::Value::Object(o).to_string()
    }
}

/// `aciToRgb`: the RGB of a colour index 1–255; any other value is white (index 7).
#[must_use]
pub fn aci_to_rgb(aci: i32) -> [u8; 3] {
    match usize::try_from(aci) {
        Ok(i @ 1..=255) => ACI_RGB[i],
        _ => ACI_RGB[7],
    }
}

/// The nearest colour index (1–255) to an RGB colour: the smallest weighted distance
/// 77·dR² + 150·dG² + 29·dB², the lowest index on a tie, an exact match at once.
#[must_use]
pub fn rgb_to_aci(rgb: [u8; 3]) -> i32 {
    let mut best = (u64::MAX, 7);
    for (i, c) in ACI_RGB.iter().enumerate().skip(1) {
        let d = |a: u8, b: u8| u64::from(a.abs_diff(b)).pow(2);
        let dist = 77 * d(rgb[0], c[0]) + 150 * d(rgb[1], c[1]) + 29 * d(rgb[2], c[2]);
        if dist == 0 {
            return i as i32;
        }
        if dist < best.0 {
            best = (dist, i as i32);
        }
    }
    best.1
}

/// The colour of a layer as the DWG/DXF writer records it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum WrittenColor {
    /// A colour index.
    Index(i32),
    /// A true colour.
    Rgb([u8; 3]),
}

/// The DWG writer's rule for an entity's explicit RGB colour: black is index 250
/// and white 7; greys (saturation at most 0.2) go by average brightness to 7, 254, 253,
/// 252, 251, 250 or 8; other colours take the index of their hue sector (24 sectors, red
/// first), brightness band and paleness, the six pure-hue row starts read as indices 1–6.
/// Only indices 1–7 and 250 are kept; anything else is written as the true colour.
/// (Export2D entities carry no explicit colour: their layer's colour is never written.)
#[must_use]
pub fn written_color(rgb: [u8; 3]) -> WrittenColor {
    if rgb == [0, 0, 0] {
        return WrittenColor::Index(250);
    }
    if rgb == [255, 255, 255] {
        return WrittenColor::Index(7);
    }
    let [r, g, b] = rgb.map(|c| f64::from(c) / 255.0 * 100.0);
    let max = r.max(g).max(b);
    let min = r.min(g).min(b);
    let sat = if max > 0.0 { 1.0 - min / max } else { 0.0 };
    let code = if sat <= 0.2 {
        let avg = (r + g + b) / 3.0;
        if avg > 93.0 {
            7
        } else if avg > 79.0 {
            254
        } else if avg > 66.0 {
            253
        } else if avg > 52.0 {
            252
        } else if avg > 39.0 {
            251
        } else if avg > 16.0 {
            250
        } else {
            8
        }
    } else {
        let band = if max > 82.0 {
            0
        } else if max > 57.0 {
            2
        } else if max > 40.0 {
            4
        } else if max > 17.0 {
            6
        } else {
            8
        };
        let (hue, pale) = if max <= 7.0 {
            (0, 0)
        } else {
            let h = (3f64.sqrt() * (g - b)).atan2(2.0 * r - g - b);
            let mut i = (h * 24.0 / std::f64::consts::TAU + 25.5).floor() as i32;
            if i >= 25 {
                i -= 24;
            }
            (i, i32::from(sat < 0.75))
        };
        match band + 10 * hue + pale {
            10 => 1,
            50 => 2,
            90 => 3,
            130 => 4,
            170 => 5,
            210 => 6,
            c => c,
        }
    };
    if (1..=7).contains(&code) || code == 250 {
        WrittenColor::Index(code)
    } else {
        WrittenColor::Rgb(rgb)
    }
}

/// A layer name as the writer records it: an empty name becomes the layer's number; a
/// name the format refuses has each character that is not allowed in a name (`<>/\":;?*|,=`
/// backquote and control characters) replaced by `$`.
#[must_use]
pub fn layer_name(name: &str, number: usize) -> String {
    if name.is_empty() {
        return number.to_string();
    }
    let bad = |c: char| "<>/\\\":;?*|,=`".contains(c) || c.is_control();
    if name.chars().any(bad) {
        name.chars().map(|c| if bad(c) { '$' } else { c }).collect()
    } else {
        name.to_owned()
    }
}

/// Whether the format takes a layer name once its characters are repaired: no space may
/// come before the first other character or after the last (a name of spaces only is
/// refused).
#[must_use]
pub fn layer_name_is_valid(name: &str) -> bool {
    !name.starts_with(' ') && !name.ends_with(' ')
}

/// The length unit of an Export2D document.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Export2DUnit {
    /// 0.
    Millimeter,
    /// 1.
    Centimeter,
    /// 2.
    Meter,
    /// 3.
    Inch,
    /// 4.
    Foot,
    /// 5.
    Yard,
    /// 6 (refused by the flat-pattern export).
    Micron,
    /// 7.
    Hectometer,
    /// 8.
    Mile,
    /// 9.
    Mil,
}

impl Export2DUnit {
    /// Every unit in code order.
    pub const ALL: [Export2DUnit; 10] = [
        Self::Millimeter,
        Self::Centimeter,
        Self::Meter,
        Self::Inch,
        Self::Foot,
        Self::Yard,
        Self::Micron,
        Self::Hectometer,
        Self::Mile,
        Self::Mil,
    ];

    /// The code.
    #[must_use]
    pub fn code(self) -> i32 {
        Self::ALL.iter().position(|&u| u == self).unwrap_or(0) as i32
    }

    /// The unit of a unit-system id (`MmMKS`, `CmMKS`, `MMKS`, `InchImperial`, `Imperial`,
    /// `Yard`, `Micron`, `Hectometer`, `Mile`, `Mil`), matched without regard to case.
    #[must_use]
    pub fn from_unit_system(id: &str) -> Option<Self> {
        const IDS: [&str; 10] = [
            "MmMKS",
            "CmMKS",
            "MMKS",
            "InchImperial",
            "Imperial",
            "Yard",
            "Micron",
            "Hectometer",
            "Mile",
            "Mil",
        ];
        IDS.iter()
            .position(|i| i.eq_ignore_ascii_case(id))
            .map(|k| Self::ALL[k])
    }

    /// The unit-system id of a `Custom` unit system from its active length unit name:
    /// millimeter, centimeter, meter, inch and foot by their systems, a nautical mile and
    /// anything missing as centimetres, other names passed on as they are.
    #[must_use]
    pub fn custom_system_id(length_unit: Option<&str>) -> String {
        match length_unit {
            Some("millimeter") => "MmMKS".into(),
            Some("centimeter") | Some("nauticalMile") | None => "CmMKS".into(),
            Some("meter") => "MMKS".into(),
            Some("inch") => "InchImperial".into(),
            Some("foot") => "Imperial".into(),
            Some(other) => other.into(),
        }
    }

    /// The `$INSUNITS` code written (micron writes 0, unitless).
    #[must_use]
    pub fn insunits(self) -> i32 {
        match self {
            Self::Millimeter => 4,
            Self::Centimeter => 5,
            Self::Meter => 6,
            Self::Inch => 1,
            Self::Foot => 2,
            Self::Yard => 10,
            Self::Micron => 0,
            Self::Hectometer => 16,
            Self::Mile => 3,
            Self::Mil => 9,
        }
    }

    /// Metres per unit, as the exporter's unit table holds them (it holds 1e-5 for the
    /// micron, so micron output is a tenth of the true size).
    #[must_use]
    pub fn metres(self) -> f64 {
        match self {
            Self::Millimeter => 0.001,
            Self::Centimeter => 0.01,
            Self::Meter => 1.0,
            Self::Inch => 0.0254,
            Self::Foot => 0.3048,
            Self::Yard => 0.9144,
            Self::Micron => 1e-5,
            Self::Hectometer => 100.0,
            Self::Mile => 1609.344,
            Self::Mil => 0.00025400000000000005,
        }
    }

    /// The factor geometry is scaled by on the way out of the document's centimetres:
    /// `None` for centimetres, which are written untransformed, otherwise
    /// `0.01 / metres`.
    #[must_use]
    pub fn scale(self) -> Option<f64> {
        (self != Self::Centimeter).then(|| 0.01 / self.metres())
    }

    /// Centimetres per unit.
    #[must_use]
    pub fn cm(self) -> f64 {
        match self {
            Self::Millimeter => 0.1,
            Self::Centimeter => 1.0,
            Self::Meter => 100.0,
            Self::Inch => 2.54,
            Self::Foot => 30.48,
            Self::Yard => 91.44,
            Self::Micron => 1e-4,
            Self::Hectometer => 10_000.0,
            Self::Mile => 160_934.4,
            Self::Mil => 0.00254,
        }
    }
}

/// One vertex of a chain: the point and the bulge of the piece that leaves it (the
/// tangent of a quarter of the arc's sweep, positive counter-clockwise about +Z; 0 for a
/// straight piece).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ChainVertex {
    /// The point (cm).
    pub point: Point3,
    /// The bulge to the next vertex.
    pub bulge: f64,
}

/// An entity of a document.
#[derive(Clone, Debug, PartialEq)]
pub enum Entity {
    /// A single curve (line, arc, circle, ellipse, elliptical arc, polyline or spline).
    Curve(Curve3D),
    /// Lines and arcs joined end to end at one height: one 2D polyline with bulges.
    Chain {
        /// The vertices; the last piece of a closed chain runs back to the first vertex.
        vertices: Vec<ChainVertex>,
        /// Closes on itself.
        closed: bool,
    },
    /// Lines joined end to end through space: one 3D polyline.
    Chain3d {
        /// The vertices.
        points: Vec<Point3>,
        /// Closes on itself.
        closed: bool,
    },
    /// A point.
    Point(Point3),
}

/// An entity on a layer.
#[derive(Clone, Debug, PartialEq)]
pub struct DocumentEntity {
    /// The layer index.
    pub layer: usize,
    /// The entity.
    pub entity: Entity,
}

/// A layer the writer makes from a template layer.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct MadeLayer {
    /// The name it is made under ([`layer_name`]).
    pub name: String,
    /// The template layer's own name.
    pub original: String,
    /// Shown.
    pub visible: bool,
}

/// An Export2D document.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Document {
    /// The length unit of the written file; centimetres when unset.
    pub units: Option<Export2DUnit>,
    /// The layers.
    pub layers: Vec<Layer>,
    /// The mapping rules.
    pub rules: Vec<MappingRule>,
    /// The entities in writing order.
    pub entities: Vec<DocumentEntity>,
}

impl Document {
    /// Applies a template: clears layers, rules and entities, copies the template's
    /// layers and rules in order, and adds the default layer `0` (white, index 7,
    /// Continuous, 0.25 mm) when the template has none.
    pub fn apply_template(&mut self, t: &LayerTemplate) {
        self.layers.clone_from(&t.layers);
        self.rules.clone_from(&t.rules);
        self.entities.clear();
        if !self.layers.iter().any(|l| l.name == DEFAULT_LAYER) {
            self.layers.push(Layer::zero());
        }
    }

    /// The layer for a category: none when there are no rules at all; otherwise the
    /// layer named by the first rule for the category, or the default layer when no rule
    /// names the category or the first such rule names no layer.
    #[must_use]
    pub fn layer_for_category(&self, category: GeometryCategory) -> Option<usize> {
        if self.rules.is_empty() {
            return None;
        }
        let default = self.layers.iter().position(|l| l.name == DEFAULT_LAYER);
        let Some(rule) = self.rules.iter().find(|r| r.category == category) else {
            return default;
        };
        self.layers
            .iter()
            .position(|l| l.name == rule.layer_name)
            .or(default)
    }

    /// Adds curves on a layer: lines and open arcs about ±Z whose ends meet within
    /// [`CHAIN_TOLERANCE`] are chained (pieces turned to run on, arcs about −Z turned to
    /// run about +Z), each closed chain one entity, in the order the chains are found.
    /// Every curve not in such a chain then follows on its own, in input order.
    ///
    /// # Errors
    /// A layer index out of range or an unbounded line.
    pub fn add_curves(&mut self, curves: &[Curve3D], layer: usize) -> Result<()> {
        if layer >= self.layers.len() {
            return Err(TranslatorError::invalid("no such layer"));
        }
        let tol = CHAIN_TOLERANCE;
        let mut pieces: Vec<Piece> = Vec::new();
        for (input, c) in curves.iter().enumerate() {
            match c {
                Curve3D::InfiniteLine(_) => {
                    return Err(TranslatorError::unsupported(
                        "an unbounded line cannot be exported",
                    ));
                }
                Curve3D::Line(l) => pieces.push(Piece {
                    a: l.start_point(),
                    b: l.end_point(),
                    bulge: 0.0,
                    input,
                }),
                Curve3D::Arc(a) => {
                    let normal = a.normal();
                    if normal.x.abs() <= 1e-12 && normal.y.abs() <= 1e-12 {
                        let q = (a.sweep() / 4.0).tan();
                        pieces.push(Piece {
                            a: a.start_point(),
                            b: a.end_point(),
                            bulge: if normal.z > 0.0 { q } else { -q },
                            input,
                        });
                    }
                }
                _ => {}
            }
        }
        let curves: Vec<Curve3D> = curves.iter().map(document_curve).collect();
        let mut taken = vec![false; curves.len()];
        let mut used = vec![false; pieces.len()];
        for first in 0..pieces.len() {
            if used[first] {
                continue;
            }
            used[first] = true;
            let mut chain = vec![pieces[first].clone()];
            // Forward from the end, then backward from the start.
            loop {
                let end = chain[chain.len() - 1].b;
                let Some((i, rev)) = find_next(&pieces, &used, end, tol) else {
                    break;
                };
                used[i] = true;
                let p = if rev {
                    pieces[i].reversed()
                } else {
                    pieces[i].clone()
                };
                chain.push(p);
            }
            loop {
                let start = chain[0].a;
                let Some((i, rev)) = find_prev(&pieces, &used, start, tol) else {
                    break;
                };
                used[i] = true;
                let p = if rev {
                    pieces[i].reversed()
                } else {
                    pieces[i].clone()
                };
                chain.insert(0, p);
            }
            if let Some(entity) = closed_chain(&chain, tol) {
                for p in &chain {
                    taken[p.input] = true;
                }
                self.entities.push(DocumentEntity { layer, entity });
            }
        }
        for (c, taken) in curves.iter().zip(taken) {
            if taken {
                continue;
            }
            // A polyline goes in as the chain of its straight pieces.
            if let Curve3D::Polyline(pl) = c {
                self.add_polyline(pl.points(), layer)?;
                continue;
            }
            self.entities.push(DocumentEntity {
                layer,
                entity: Entity::Curve(c.clone()),
            });
        }
        Ok(())
    }

    /// Adds a point.
    pub fn add_point(&mut self, p: Point3, layer: usize) {
        self.entities.push(DocumentEntity {
            layer,
            entity: Entity::Point(p),
        });
    }

    /// Adds the polyline approximating a spline: a LINE for two points, otherwise one
    /// polyline of straight pieces (2D when flat, else 3D), closed when its last point
    /// meets its first. It takes no part in loop chaining.
    pub fn add_polyline(&mut self, points: &[Point3], layer: usize) -> Result<()> {
        if layer >= self.layers.len() {
            return Err(TranslatorError::invalid("no such layer"));
        }
        let tol = CHAIN_TOLERANCE;
        match points {
            [] | [_] => return Err(TranslatorError::invalid("a polyline needs two points")),
            [a, b] => {
                let line = cw_geom::Line3D::create(*a, *b)
                    .map_err(|_| TranslatorError::invalid("a degenerate polyline"))?;
                self.entities.push(DocumentEntity {
                    layer,
                    entity: Entity::Curve(Curve3D::Line(line)),
                });
                return Ok(());
            }
            _ => {}
        }
        let closed = points[0].distance_to(points[points.len() - 1]) <= tol;
        let kept = if closed {
            &points[..points.len() - 1]
        } else {
            points
        };
        let z = points[0].z;
        let entity = if points.iter().all(|p| (p.z - z).abs() <= tol) {
            Entity::Chain {
                vertices: kept
                    .iter()
                    .map(|&point| ChainVertex { point, bulge: 0.0 })
                    .collect(),
                closed,
            }
        } else {
            Entity::Chain3d {
                points: kept.to_vec(),
                closed,
            }
        };
        self.entities.push(DocumentEntity { layer, entity });
        Ok(())
    }
}

/// A curve as the document stores it: an ellipse or elliptical arc goes in through the
/// document's ellipse call ([`super::export2d_curves::document_ellipse`]); anything else
/// as it is.
fn document_curve(c: &Curve3D) -> Curve3D {
    use super::export2d_curves::document_ellipse;
    match c {
        Curve3D::Ellipse(e) => {
            let (center, _, _, ra, rb) = e.get_data();
            let (x, y, ra, rb) = document_ellipse(e.major_axis(), e.minor_axis(), ra, rb);
            Curve3D::EllipticalArc(cw_geom::EllipticalArc3D::from_frame(
                center,
                x.cross(y),
                x,
                y,
                ra,
                rb,
                0.0,
                std::f64::consts::TAU,
            ))
        }
        Curve3D::EllipticalArc(e) => {
            let (center, _, _, ra, rb, s, end) = e.get_data();
            let (x, y, ra, rb) = document_ellipse(e.major_axis(), e.minor_axis(), ra, rb);
            Curve3D::EllipticalArc(cw_geom::EllipticalArc3D::from_frame(
                center,
                x.cross(y),
                x,
                y,
                ra,
                rb,
                s,
                end,
            ))
        }
        other => other.clone(),
    }
}

/// The entity a chain makes: a closed chain at one height a bulged polyline, a closed
/// chain of lines through space a 3D polyline; nothing for an open chain or a closed one
/// through space with arcs.
fn closed_chain(chain: &[Piece], tol: f64) -> Option<Entity> {
    let closed = chain.len() > 1 && chain[0].a.distance_to(chain[chain.len() - 1].b) <= tol;
    if !closed {
        return None;
    }
    let z = chain[0].a.z;
    let flat = chain
        .iter()
        .all(|p| (p.a.z - z).abs() <= tol && (p.b.z - z).abs() <= tol);
    let has_arcs = chain.iter().any(|p| p.bulge != 0.0);
    if flat {
        Some(Entity::Chain {
            vertices: chain
                .iter()
                .map(|p| ChainVertex {
                    point: p.a,
                    bulge: p.bulge,
                })
                .collect(),
            closed: true,
        })
    } else if !has_arcs {
        Some(Entity::Chain3d {
            points: chain.iter().map(|p| p.a).collect(),
            closed: true,
        })
    } else {
        None
    }
}

/// A chainable piece: its ends in running order, the bulge of an arc about +Z and the
/// curve's place in the input.
#[derive(Clone, Debug)]
struct Piece {
    a: Point3,
    b: Point3,
    bulge: f64,
    input: usize,
}

impl Piece {
    fn reversed(&self) -> Self {
        Self {
            a: self.b,
            b: self.a,
            bulge: -self.bulge,
            input: self.input,
        }
    }
}

fn find_next(pieces: &[Piece], used: &[bool], at: Point3, tol: f64) -> Option<(usize, bool)> {
    (0..pieces.len()).filter(|&i| !used[i]).find_map(|i| {
        if pieces[i].a.distance_to(at) <= tol {
            Some((i, false))
        } else if pieces[i].b.distance_to(at) <= tol {
            Some((i, true))
        } else {
            None
        }
    })
}

fn find_prev(pieces: &[Piece], used: &[bool], at: Point3, tol: f64) -> Option<(usize, bool)> {
    (0..pieces.len()).filter(|&i| !used[i]).find_map(|i| {
        if pieces[i].b.distance_to(at) <= tol {
            Some((i, false))
        } else if pieces[i].a.distance_to(at) <= tol {
            Some((i, true))
        } else {
            None
        }
    })
}

/// The distance (cm) within which chained pieces meet: the kernel's absolute resolution.
pub const CHAIN_TOLERANCE: f64 = 1e-6;

/// The sample fractions checked besides the midpoint.
pub const SAMPLE_FRACTIONS: [f64; 2] = [0.31026371807130004, 0.6897362819287];

/// Spans deeper than this are accepted without a test.
pub const SAMPLE_DEPTH_LIMIT: u32 = 20;

/// Samples a curve over `[t0, t1]` into a polyline within `tol` of it: both ends, then
/// each span split at its parameter midpoint unless the curve stays strictly within
/// `tol` of the chord at the midpoint and at both [`SAMPLE_FRACTIONS`]; a span below
/// [`SAMPLE_DEPTH_LIMIT`] levels of splitting is accepted untested. A closed curve repeats
/// its first point at the end.
#[must_use]
pub fn sample_curve(curve: &Curve3D, t0: f64, t1: f64, tol: f64) -> Vec<Point3> {
    let at = |t: f64| {
        curve
            .evaluate(t, 0)
            .map_or(Point3::new(f64::NAN, f64::NAN, f64::NAN), |d| d.point)
    };
    let (p0, p1) = (at(t0), at(t1));
    let mut out = vec![p0];
    span(&at, (t0, p0), (t1, p1), tol, 0, &mut out);
    // A closed curve ends on its first point exactly.
    out.push(if p0.distance_to(p1) <= CHAIN_TOLERANCE {
        p0
    } else {
        p1
    });
    out
}

fn span(
    at: &dyn Fn(f64) -> Point3,
    (ta, pa): (f64, Point3),
    (tb, pb): (f64, Point3),
    tol: f64,
    depth: u32,
    out: &mut Vec<Point3>,
) {
    let depth = depth + 1;
    if depth > SAMPLE_DEPTH_LIMIT {
        return;
    }
    let lerp = |f: f64| pa + (pb - pa) * f;
    let err = |f: f64| at(ta + f * (tb - ta)).distance_to(lerp(f));
    // A NaN error fails every test and splits.
    let fine = err(0.5) < tol && SAMPLE_FRACTIONS.iter().all(|&f| err(f) < tol);
    if fine {
        return;
    }
    let tm = 0.5 * (ta + tb);
    let pm = at(tm);
    span(at, (ta, pa), (tm, pm), tol, depth, out);
    out.push(pm);
    span(at, (tm, pm), (tb, pb), tol, depth, out);
}

/// The colour-index palette (index 0 unused). It departs from the common palette at 8, 9
/// and 250–254.
static ACI_RGB: [[u8; 3]; 256] = [
    [255, 255, 255],
    [255, 0, 0],
    [255, 255, 0],
    [0, 255, 0],
    [0, 255, 255],
    [0, 0, 255],
    [255, 0, 255],
    [255, 255, 255],
    [65, 65, 65],
    [128, 128, 128],
    [255, 0, 0],
    [255, 127, 127],
    [165, 0, 0],
    [165, 82, 82],
    [127, 0, 0],
    [127, 63, 63],
    [76, 0, 0],
    [76, 38, 38],
    [38, 0, 0],
    [38, 19, 19],
    [255, 63, 0],
    [255, 159, 127],
    [165, 41, 0],
    [165, 103, 82],
    [127, 31, 0],
    [127, 79, 63],
    [76, 19, 0],
    [76, 47, 38],
    [38, 9, 0],
    [38, 23, 19],
    [255, 127, 0],
    [255, 191, 127],
    [165, 82, 0],
    [165, 124, 82],
    [127, 63, 0],
    [127, 95, 63],
    [76, 38, 0],
    [76, 57, 38],
    [38, 19, 0],
    [38, 28, 19],
    [255, 191, 0],
    [255, 223, 127],
    [165, 124, 0],
    [165, 145, 82],
    [127, 95, 0],
    [127, 111, 63],
    [76, 57, 0],
    [76, 66, 38],
    [38, 28, 0],
    [38, 33, 19],
    [255, 255, 0],
    [255, 255, 127],
    [165, 165, 0],
    [165, 165, 82],
    [127, 127, 0],
    [127, 127, 63],
    [76, 76, 0],
    [76, 76, 38],
    [38, 38, 0],
    [38, 38, 19],
    [191, 255, 0],
    [223, 255, 127],
    [124, 165, 0],
    [145, 165, 82],
    [95, 127, 0],
    [111, 127, 63],
    [57, 76, 0],
    [66, 76, 38],
    [28, 38, 0],
    [33, 38, 19],
    [127, 255, 0],
    [191, 255, 127],
    [82, 165, 0],
    [124, 165, 82],
    [63, 127, 0],
    [95, 127, 63],
    [38, 76, 0],
    [57, 76, 38],
    [19, 38, 0],
    [28, 38, 19],
    [63, 255, 0],
    [159, 255, 127],
    [41, 165, 0],
    [103, 165, 82],
    [31, 127, 0],
    [79, 127, 63],
    [19, 76, 0],
    [47, 76, 38],
    [9, 38, 0],
    [23, 38, 19],
    [0, 255, 0],
    [127, 255, 127],
    [0, 165, 0],
    [82, 165, 82],
    [0, 127, 0],
    [63, 127, 63],
    [0, 76, 0],
    [38, 76, 38],
    [0, 38, 0],
    [19, 38, 19],
    [0, 255, 63],
    [127, 255, 159],
    [0, 165, 41],
    [82, 165, 103],
    [0, 127, 31],
    [63, 127, 79],
    [0, 76, 19],
    [38, 76, 47],
    [0, 38, 9],
    [19, 38, 23],
    [0, 255, 127],
    [127, 255, 191],
    [0, 165, 82],
    [82, 165, 124],
    [0, 127, 63],
    [63, 127, 95],
    [0, 76, 38],
    [38, 76, 57],
    [0, 38, 19],
    [19, 38, 28],
    [0, 255, 191],
    [127, 255, 223],
    [0, 165, 124],
    [82, 165, 145],
    [0, 127, 95],
    [63, 127, 111],
    [0, 76, 57],
    [38, 76, 66],
    [0, 38, 28],
    [19, 38, 33],
    [0, 255, 255],
    [127, 255, 255],
    [0, 165, 165],
    [82, 165, 165],
    [0, 127, 127],
    [63, 127, 127],
    [0, 76, 76],
    [38, 76, 76],
    [0, 38, 38],
    [19, 38, 38],
    [0, 191, 255],
    [127, 223, 255],
    [0, 124, 165],
    [82, 145, 165],
    [0, 95, 127],
    [63, 111, 127],
    [0, 57, 76],
    [38, 66, 76],
    [0, 28, 38],
    [19, 33, 38],
    [0, 127, 255],
    [127, 191, 255],
    [0, 82, 165],
    [82, 124, 165],
    [0, 63, 127],
    [63, 95, 127],
    [0, 38, 76],
    [38, 57, 76],
    [0, 19, 38],
    [19, 28, 38],
    [0, 63, 255],
    [127, 159, 255],
    [0, 41, 165],
    [82, 103, 165],
    [0, 31, 127],
    [63, 79, 127],
    [0, 19, 76],
    [38, 47, 76],
    [0, 9, 38],
    [19, 23, 38],
    [0, 0, 255],
    [127, 127, 255],
    [0, 0, 165],
    [82, 82, 165],
    [0, 0, 127],
    [63, 63, 127],
    [0, 0, 76],
    [38, 38, 76],
    [0, 0, 38],
    [19, 19, 38],
    [63, 0, 255],
    [159, 127, 255],
    [41, 0, 165],
    [103, 82, 165],
    [31, 0, 127],
    [79, 63, 127],
    [19, 0, 76],
    [47, 38, 76],
    [9, 0, 38],
    [23, 19, 38],
    [127, 0, 255],
    [191, 127, 255],
    [82, 0, 165],
    [124, 82, 165],
    [63, 0, 127],
    [95, 63, 127],
    [38, 0, 76],
    [57, 38, 76],
    [19, 0, 38],
    [28, 19, 38],
    [191, 0, 255],
    [223, 127, 255],
    [124, 0, 165],
    [145, 82, 165],
    [95, 0, 127],
    [111, 63, 127],
    [57, 0, 76],
    [66, 38, 76],
    [28, 0, 38],
    [33, 19, 38],
    [255, 0, 255],
    [255, 127, 255],
    [165, 0, 165],
    [165, 82, 165],
    [127, 0, 127],
    [127, 63, 127],
    [76, 0, 76],
    [76, 38, 76],
    [38, 0, 38],
    [38, 19, 38],
    [255, 0, 191],
    [255, 127, 223],
    [165, 0, 124],
    [165, 82, 145],
    [127, 0, 95],
    [127, 63, 111],
    [76, 0, 57],
    [76, 38, 66],
    [38, 0, 28],
    [38, 19, 33],
    [255, 0, 127],
    [255, 127, 191],
    [165, 0, 82],
    [165, 82, 124],
    [127, 0, 63],
    [127, 63, 95],
    [76, 0, 38],
    [76, 38, 57],
    [38, 0, 19],
    [38, 19, 28],
    [255, 0, 63],
    [255, 127, 159],
    [165, 0, 41],
    [165, 82, 103],
    [127, 0, 31],
    [127, 63, 79],
    [76, 0, 19],
    [76, 38, 47],
    [38, 0, 9],
    [38, 19, 23],
    [84, 84, 84],
    [118, 118, 118],
    [152, 152, 152],
    [186, 186, 186],
    [220, 220, 220],
    [255, 255, 255],
];

/// Why an Export2D write failed (`WriteError`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum WriteError {
    /// 1: the target folder does not exist or is not a folder.
    FolderNotFound,
    /// 2: a file cannot be created in the target folder.
    FolderNotWritable,
    /// 3: an existing target cannot be removed.
    FileInUse,
    /// 4: the translation failed.
    TranslationFailed,
    /// 5: an entity could not be expressed and was dropped.
    GeometryDropped,
    /// 6: the output is missing or empty after a successful translation.
    OutputMissing,
}

impl WriteError {
    /// The code.
    #[must_use]
    pub fn code(self) -> i32 {
        match self {
            Self::FolderNotFound => 1,
            Self::FolderNotWritable => 2,
            Self::FileInUse => 3,
            Self::TranslationFailed => 4,
            Self::GeometryDropped => 5,
            Self::OutputMissing => 6,
        }
    }

    /// The message id the flat-pattern export posts for this error (none for 4 and 5,
    /// which take the generic export error).
    #[must_use]
    pub fn message_id(self) -> Option<&'static str> {
        match self {
            Self::FolderNotFound => Some("FPExportFolderNotFound"),
            Self::FolderNotWritable => Some("FPExportFolderNotWritable"),
            Self::FileInUse => Some("FPExportFileInUse"),
            Self::OutputMissing => Some("FPExportFileNotSaved"),
            Self::TranslationFailed | Self::GeometryDropped => None,
        }
    }

    /// The analytics id that goes with the message.
    #[must_use]
    pub fn analytics_id(self) -> Option<&'static str> {
        match self {
            Self::FolderNotFound => Some("Export2D.DestinationFolderMissing"),
            Self::FolderNotWritable => Some("Export2D.DestinationFolderNotWritable"),
            Self::FileInUse => Some("Export2D.DestinationFileInUse"),
            Self::OutputMissing => Some("Export2D.OutputIncomplete"),
            Self::TranslationFailed | Self::GeometryDropped => None,
        }
    }
}

/// The folder of a target path: the text before the last `/` or `\`; the current folder
/// when there is none.
#[must_use]
pub fn target_folder(path: &str) -> std::path::PathBuf {
    match path.rfind(['/', '\\']) {
        Some(0) => std::path::PathBuf::from(&path[..1]),
        Some(i) => std::path::PathBuf::from(&path[..i]),
        None => std::path::PathBuf::from("."),
    }
}

/// The checks before an Export2D write: the target folder must be a folder (else 1); a
/// probe file `.export2d_write_probe_<clock>` must be creatable in it (else 2; the probe
/// is removed again, a failed removal ignored); an existing target, even a folder, is
/// removed (else 3).
///
/// # Errors
/// The first check that fails.
pub fn prepare_target(path: &str) -> std::result::Result<(), WriteError> {
    let folder = target_folder(path);
    if !folder.is_dir() {
        return Err(WriteError::FolderNotFound);
    }
    let clock = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let probe = folder.join(format!(".export2d_write_probe_{clock}"));
    if std::fs::File::create(&probe).is_err() {
        return Err(WriteError::FolderNotWritable);
    }
    let _ = std::fs::remove_file(&probe);
    let target = std::path::Path::new(path);
    if target.symlink_metadata().is_ok() && std::fs::remove_file(target).is_err() {
        return Err(WriteError::FileInUse);
    }
    Ok(())
}

/// A chain's vertices as the modeler gives them back: each vertex that ends a straight
/// piece is that piece's end evaluated from its start, unit direction and length
/// ([`super::export2d_curves::line`]); the first vertex, and one after an arc, as given.
fn straight_ends(vertices: &[ChainVertex]) -> Vec<ChainVertex> {
    let mut out = vertices.to_vec();
    for i in 1..vertices.len() {
        if vertices[i - 1].bulge == 0.0 {
            out[i].point =
                super::export2d_curves::line(vertices[i - 1].point, vertices[i].point, None).1;
        }
    }
    out
}

/// The points of a chain through space as the modeler gives them back: each point after
/// the first is the end of the straight piece that reaches it.
fn straight_ends_3d(points: &[Point3]) -> Vec<Point3> {
    let mut out = points.to_vec();
    for i in 1..points.len() {
        out[i] = super::export2d_curves::line(points[i - 1], points[i], None).1;
    }
    out
}

/// Reverses a closed or open bulge polyline: the vertices in the opposite order, each
/// segment's bulge negated.
fn reverse_bulged(vertices: &[ChainVertex], closed: bool) -> Vec<ChainVertex> {
    let n = vertices.len();
    if n == 0 {
        return Vec::new();
    }
    // Segment i runs from vertex i to i + 1 (to 0 for the closing one).
    let seg = |i: usize| vertices[i].bulge;
    (0..n)
        .map(|j| {
            let i = n - 1 - j;
            let bulge = if closed {
                // From v_i back to v_{i-1}: segment i - 1 reversed; from v_0 the closing
                // segment n - 1.
                -seg(if i == 0 { n - 1 } else { i - 1 })
            } else if i == 0 {
                0.0
            } else {
                -seg(i - 1)
            };
            ChainVertex {
                point: vertices[i].point,
                bulge,
            }
        })
        .collect()
}

impl Document {
    /// The drawing database the DWG/DXF writer builds from the document:
    /// - units: `$INSUNITS` of the document's unit (centimetres when unset), geometry
    ///   scaled from centimetres to it; `$SURFU` and `$SURFV` 2; imperial measurement as a
    ///   new drawing has it;
    /// - layers in document order with only their (repaired) names and an off state for
    ///   hidden ones; colour, linetype and weight stay the drawing defaults; a layer that
    ///   already exists (`0`) is reused unchanged;
    /// - curves in their block reference's colour (ByBlock), points in their layer's;
    /// - a line is a LINE; an arc or circle about ±Z an ARC or CIRCLE about +Z (any
    ///   other normal is kept as the extrusion); a whole-turn arc a CIRCLE; an ellipse or
    ///   elliptical arc an ELLIPSE (a sweep within 1e-10 of a turn written whole); a NURBS
    ///   curve a SPLINE in control-point form; a polyline of two points a LINE, of more a
    ///   degree-1 SPLINE through them (a closed one ending on its first point again);
    /// - a chain a lightweight polyline at its height, run the other way when its first
    ///   piece is a clockwise arc (that arc is turned anticlockwise and the rest joined to
    ///   it); a chain through space a 3D polyline.
    ///
    /// # Errors
    /// [`WriteError::GeometryDropped`] for an entity that cannot be expressed: an
    /// unbounded line, a degenerate curve (a zero-length line, a polyline of fewer than two
    /// points, a chain of fewer than two vertices) or non-finite coordinates.
    pub fn to_database(&self) -> std::result::Result<super::cad::CadDatabase, WriteError> {
        use super::cad::{CadColor, CadDatabase, CadEntity, CadKind, LwVertex};
        let unit = self.units.unwrap_or(Export2DUnit::Centimeter);
        let scale = unit.scale();
        let sp = |p: Point3| super::export2d_curves::point(p, scale);
        let mut db = CadDatabase::new();
        db.insunits = unit.insunits() as i16;
        db.surfu = 2;
        db.surfv = 2;
        db.measurement = 0;
        let (made, layer_map) = self.layer_plan();
        for l in &made {
            let mut layer = super::cad::CadLayer::new(l.name.clone());
            layer.on = l.visible;
            db.layers.push(layer);
        }
        let z = Vector3::new(0.0, 0.0, 1.0);
        let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
        let dropped = WriteError::GeometryDropped;
        for e in &self.entities {
            let layer = *layer_map.get(e.layer).ok_or(dropped)?;
            let mut color = CadColor::ByBlock;
            let kind = match &e.entity {
                Entity::Point(p) => {
                    color = CadColor::ByLayer;
                    if !finite(*p) {
                        return Err(dropped);
                    }
                    CadKind::Point(sp(*p))
                }
                Entity::Curve(c) => {
                    let mut kinds = curve_kinds(c, scale, z)?;
                    // The modeler refused the edge; the export goes on without it.
                    let Some(last) = kinds.pop() else {
                        continue;
                    };
                    for kind in kinds {
                        db.entities.push(CadEntity {
                            layer,
                            color,
                            invisible: false,
                            linetype: None,
                            line_weight: None,
                            linetype_scale: 1.0,
                            kind,
                        });
                    }
                    last
                }
                Entity::Chain { vertices, closed } => {
                    if vertices.len() < 2
                        || !vertices
                            .iter()
                            .all(|v| finite(v.point) && v.bulge.is_finite())
                    {
                        return Err(dropped);
                    }
                    let vs = if vertices[0].bulge < 0.0 {
                        reverse_bulged(vertices, *closed)
                    } else {
                        vertices.clone()
                    };
                    let vs = straight_ends(&vs);
                    CadKind::LwPolyline {
                        vertices: vs
                            .iter()
                            .map(|v| {
                                let q = super::export2d_curves::body_point(v.point, scale);
                                LwVertex {
                                    x: q.x,
                                    y: q.y,
                                    bulge: v.bulge,
                                }
                            })
                            .collect(),
                        elevation: super::export2d_curves::body_point(vs[0].point, scale).z,
                        normal: z,
                        closed: *closed,
                    }
                }
                Entity::Chain3d { points, closed } => {
                    if points.len() < 2 || !points.iter().all(|p| finite(*p)) {
                        return Err(dropped);
                    }
                    CadKind::Polyline3d {
                        points: straight_ends_3d(points)
                            .iter()
                            .map(|p| super::export2d_curves::body_point(*p, scale))
                            .collect(),
                        closed: *closed,
                    }
                }
            };
            db.entities.push(CadEntity {
                layer,
                color,
                invisible: false,
                linetype: None,
                line_weight: None,
                linetype_scale: 1.0,
                kind,
            });
        }
        Ok(db)
    }

    /// The layers the writer makes after layer 0, in template order, and for each
    /// template layer the layer its geometry goes on: 0 for layer 0, `i + 1` for the
    /// made layer `i`. A template layer is made under its [`layer_name`]; one whose name
    /// the format refuses ([`layer_name_is_valid`]) or that matches, case aside, a layer
    /// already there (layer 0 included) is not made, and its geometry goes on layer 0.
    #[must_use]
    pub fn layer_plan(&self) -> (Vec<MadeLayer>, Vec<usize>) {
        let mut made: Vec<MadeLayer> = Vec::new();
        let mut map = Vec::with_capacity(self.layers.len());
        for (number, l) in self.layers.iter().enumerate() {
            let name = layer_name(&l.name, number);
            let taken = |n: &str| {
                let n = n.to_lowercase();
                DEFAULT_LAYER == n || made.iter().any(|m| m.name.to_lowercase() == n)
            };
            if !layer_name_is_valid(&name) || taken(&name) {
                map.push(0);
                continue;
            }
            made.push(MadeLayer {
                name,
                original: l.name.clone(),
                visible: l.visible,
            });
            map.push(made.len());
        }
        (made, map)
    }

    /// Writes the document to `path`, DXF when the name ends in `.dxf` (any case),
    /// otherwise DWG, both as the 2018 release: the target checks of [`prepare_target`],
    /// then the database, then the file, which must exist and not be empty. A failed
    /// write removes what it left behind.
    ///
    /// # Errors
    /// The [`WriteError`] of the step that failed.
    pub fn write(&self, path: &str) -> std::result::Result<(), WriteError> {
        use super::cad::CadVersion;
        prepare_target(path)?;
        let target = std::path::Path::new(path);
        let fail = |e: WriteError| {
            let _ = std::fs::remove_file(target);
            Err(e)
        };
        let db = match self.to_database() {
            Ok(db) => db,
            Err(e) => return fail(e),
        };
        let dxf = target
            .extension()
            .is_some_and(|e| e.eq_ignore_ascii_case("dxf"));
        let bytes = if dxf {
            match super::export2d_dxf::write(self, &super::export2d_dxf::Stamp::now()) {
                Ok(text) => text.into_bytes(),
                Err(e) => return fail(e),
            }
        } else {
            match super::dwg::write_dwg(&db, CadVersion::R2018) {
                Ok(b) => b,
                Err(_) => return fail(WriteError::TranslationFailed),
            }
        };
        if std::fs::write(target, &bytes).is_err() {
            return fail(WriteError::TranslationFailed);
        }
        match std::fs::metadata(target) {
            Ok(m) if m.is_file() && m.len() > 0 => Ok(()),
            _ => fail(WriteError::OutputMissing),
        }
    }
}

/// The tolerance the modeler's spline import passes to its form and kink repairs: the
/// larger of a tenth of the fit resolution (`1e-3`) and the translator's point tolerance,
/// which in the 2D export is the smaller (the recorded repairs ran at `1e-4`).
const IMPORT_FIT_TOLERANCE: f64 = 1e-3 / 10.0;

/// The spline after the modeler's import smooths its small kinks
/// ([`cw_geom::kernel::fix_non_g1`] within [`IMPORT_FIT_TOLERANCE`]); the spline itself when
/// nothing changed.
fn smoothed(c: cw_nurbs::NurbsCurve3) -> std::result::Result<cw_nurbs::NurbsCurve3, WriteError> {
    use cw_geom::kernel::fix_non_g1::fix_non_g1;
    use cw_geom::kernel::knot_removal::SplineData;
    let data = SplineData {
        degree: c.degree(),
        knots: c.knots().to_vec(),
        points: c.control_points().iter().map(|p| [p.x, p.y, p.z]).collect(),
        weights: if c.is_rational() { c.weights() } else { None },
    };
    let s = fix_non_g1(&data, IMPORT_FIT_TOLERANCE).spline;
    if s == data {
        return Ok(c);
    }
    let pts: Vec<Point3> = s
        .points
        .iter()
        .map(|q| Point3::new(q[0], q[1], q[2]))
        .collect();
    match &s.weights {
        Some(w) => cw_nurbs::NurbsCurve3::create_rational(&pts, s.degree, &s.knots, w, false),
        None => cw_nurbs::NurbsCurve3::create_non_rational(&pts, s.degree, &s.knots, false),
    }
    .map_err(|_| WriteError::GeometryDropped)
}

/// The cubic the modeler's spline import puts in place of an open spline of degree 1
/// with other than two control points that are not all on one line
/// ([`cw_geom::kernel::fit_polyline::smooth_degree1`]); `None` when the spline is kept. A
/// rational spline is fitted through its control points with the weights dropped, as the
/// modeler does.
fn smoothed_degree1(
    c: &cw_nurbs::NurbsCurve3,
) -> std::result::Result<Option<cw_nurbs::NurbsCurve3>, WriteError> {
    use cw_geom::kernel::fit_polyline::smooth_degree1;
    use cw_geom::kernel::knot_removal::SplineData;
    if c.degree() != 1 || c.is_periodic() {
        return Ok(None);
    }
    let data = SplineData {
        degree: 1,
        knots: c.knots().to_vec(),
        points: c.control_points().iter().map(|p| [p.x, p.y, p.z]).collect(),
        weights: None,
    };
    let Some(s) = smooth_degree1(&data) else {
        return Ok(None);
    };
    let pts: Vec<Point3> = s
        .points
        .iter()
        .map(|q| Point3::new(q[0], q[1], q[2]))
        .collect();
    cw_nurbs::NurbsCurve3::create_non_rational(&pts, s.degree, &s.knots, false)
        .map(Some)
        .map_err(|_| WriteError::GeometryDropped)
}

/// The database forms of a curve (see [`Document::to_database`]). A spline the modeler
/// refuses to build makes nothing. Otherwise the modeler takes out every knot it can
/// remove without moving the curve by more than 1e-11, smooths its small kinks
/// ([`smoothed`]) and cuts it at its corners; each
/// piece is written as [`spline_kind`] makes it, and when two or more of the pieces are
/// lines or arcs they are joined into a polyline ([`super::export2d_join`]).
fn curve_kinds(
    c: &Curve3D,
    scale: Option<f64>,
    z: Vector3,
) -> std::result::Result<Vec<super::cad::CadKind>, WriteError> {
    use super::cad::{CadKind, LwVertex};
    use super::export2d_join::{Joined, Piece, join};
    use super::export2d_simplify::legal_curve_data;
    use cw_geom::kernel::fix_at_knots::{FixAtKnots, fix_at_knots};
    use cw_geom::kernel::knot_removal::SplineData;
    let Curve3D::Nurbs(nc) = c else {
        return Ok(curve_kind(c, scale, z)?.into_iter().collect());
    };
    let weights = nc.weights();
    if !legal_curve_data(
        nc.degree(),
        nc.control_point_count(),
        nc.knots(),
        weights.as_deref(),
    ) {
        return Ok(Vec::new());
    }
    // The edge keeps the range of the spline it was made from, also when the import puts
    // a smoothed cubic in its place whose mapped knots end a rounding away from it.
    let edge = {
        let r = nc.parameter_range();
        (r.start, r.end)
    };
    let smoothed_line = smoothed_degree1(nc)?;
    let nc = smoothed_line.as_ref().unwrap_or(nc);
    let reduced = super::export2d_simplify::without_extra_knots(nc);
    let reduced = if reduced.is_periodic() {
        reduced
    } else {
        smoothed(reduced)?
    };
    // At a clamped end of a rational spline the modeler puts the point it evaluates there,
    // the weighted point multiplied by the reciprocal of its weight.
    let mut points: Vec<[f64; 3]> = reduced
        .control_points()
        .iter()
        .map(|p| [p.x, p.y, p.z])
        .collect();
    if reduced.is_rational() && !reduced.is_periodic() {
        let h = reduced.homogeneous_points();
        let n = points.len();
        for i in [0, n.saturating_sub(1)] {
            if i < h.len() {
                let r = 1.0 / h[i][3];
                points[i] = [h[i][0] * r, h[i][1] * r, h[i][2] * r];
            }
        }
    }
    let data = SplineData {
        degree: reduced.degree(),
        knots: reduced.knots().to_vec(),
        points,
        weights: if reduced.is_rational() {
            reduced.weights()
        } else {
            None
        },
    };
    // The healer first tries to simplify the whole edge; only an edge it keeps as a
    // spline is cut at its corners, and each piece is then simplified in turn.
    let whole = {
        let r = reduced.parameter_range();
        let near = |a: f64, b: f64| (a - b).abs() <= 1e-9;
        (
            if near(r.start, edge.0) {
                edge.0
            } else {
                r.start
            },
            if near(r.end, edge.1) { edge.1 } else { r.end },
        )
    };
    let simple = super::export2d_simplify::simplify(&reduced, whole).is_some();
    let mut split = false;
    let pieces: Vec<cw_nurbs::NurbsCurve3> =
        match (simple || reduced.is_periodic(), fix_at_knots(&data)) {
            (false, FixAtKnots::Pieces(pieces)) => {
                let mut out = Vec::with_capacity(pieces.len());
                for p in pieces {
                    let pts: Vec<Point3> = p
                        .points
                        .iter()
                        .map(|q| Point3::new(q[0], q[1], q[2]))
                        .collect();
                    let built = match &p.weights {
                        Some(w) => cw_nurbs::NurbsCurve3::create_rational(
                            &pts, p.degree, &p.knots, w, false,
                        ),
                        None => cw_nurbs::NurbsCurve3::create_non_rational(
                            &pts, p.degree, &p.knots, false,
                        ),
                    };
                    out.push(built.map_err(|_| WriteError::GeometryDropped)?);
                }
                split = true;
                out
            }
            _ => vec![reduced],
        };
    let mut kinds = Vec::with_capacity(pieces.len());
    // The pieces of a cut edge are scaled by the factor the modeler takes from the
    // transform's matrix, the cube root of its determinant, not by the factor itself.
    let piece_scale = if split {
        scale.map(|k| cw_math::libm::pow(k * k * k, 1.0 / 3.0))
    } else {
        scale
    };
    let mut prev_line_end: Option<Point3> = None;
    for p in &pieces {
        // A cut piece is evaluated on its own range; an edge kept whole on the edge's.
        let range = if split {
            let r = p.parameter_range();
            (r.start, r.end)
        } else {
            whole
        };
        let kind = spline_kind(p, range, piece_scale, !split)?;
        // Cut pieces share their vertices: a line starts where the line before it ended,
        // at the vertex that line's straight moved onto itself.
        let kind = match (kind, prev_line_end) {
            (Some(CadKind::Line { end, .. }), Some(start)) => Some(CadKind::Line { start, end }),
            (k, _) => k,
        };
        prev_line_end = match &kind {
            Some(CadKind::Line { end, .. }) => Some(*end),
            _ => None,
        };
        if let Some(k) = kind {
            kinds.push(k);
        }
    }
    if kinds.len() < 2 {
        return Ok(kinds);
    }
    let as_piece = |k: &CadKind| match k {
        CadKind::Line { start, end } => Piece::Line {
            start: [start.x, start.y, start.z],
            end: [end.x, end.y, end.z],
        },
        CadKind::Arc {
            center,
            radius,
            start_angle,
            end_angle,
            normal,
        } => Piece::Arc {
            centre: [center.x, center.y, center.z],
            radius: *radius,
            start: *start_angle,
            end: *end_angle,
            normal: [normal.x, normal.y, normal.z],
        },
        CadKind::Circle { .. } => Piece::Closed,
        CadKind::Spline {
            degree,
            knots,
            control_points,
            weighted_points,
            weights,
            rational,
            closed,
            periodic,
            ..
        } => {
            if *closed {
                Piece::Closed
            } else {
                let stored = if *rational && weighted_points.len() == control_points.len() {
                    weighted_points.iter().map(|p| [p.x, p.y, p.z]).collect()
                } else {
                    control_points.iter().map(|p| [p.x, p.y, p.z]).collect()
                };
                let curve = cw_geom::span_eval::Curve {
                    degree: *degree as usize,
                    knots: knots.clone(),
                    knot_tolerance: GLOBAL_KNOT_TOLERANCE,
                    stored,
                    weights: weights.clone(),
                    rational: *rational,
                    periodic: *periodic,
                };
                Piece::Other(Some(cw_geom::spline_polyline::vertices(&curve)))
            }
        }
        // The ellipse's conversion to a 3D polyline is not ported.
        _ => Piece::Other(None),
    };
    let ps: Vec<Piece> = kinds.iter().map(as_piece).collect();
    let Some(r) = join(&ps) else {
        return Ok(kinds);
    };
    let poly = match r.joined {
        Joined::Flat {
            normal,
            elevation,
            vertices,
            closed,
        } => CadKind::LwPolyline {
            vertices: vertices
                .iter()
                .map(|v| LwVertex {
                    x: v.x,
                    y: v.y,
                    bulge: v.bulge,
                })
                .collect(),
            elevation,
            normal: Vector3::new(normal[0], normal[1], normal[2]),
            closed,
        },
        Joined::Space { points, closed } => CadKind::Polyline3d {
            points: points
                .iter()
                .map(|p| Point3::new(p[0], p[1], p[2]))
                .collect(),
            closed,
        },
    };
    let mut out = vec![poly];
    for (i, k) in kinds.into_iter().enumerate() {
        if i != r.first && !r.taken.contains(&i) {
            out.push(k);
        }
    }
    Ok(out)
}
/// The database form of one spline edge the modeler made, once its knots were reduced and
/// it was split at its corners: a line, arc, circle or ellipse when the modeler simplifies
/// it to one, otherwise a spline. `None` when nothing is written for it. `repaired` is
/// false for a piece of a spline cut at its corners, which the modeler's repair pass never
/// saw. `range` is the edge's parameter range, where its ends are evaluated.
fn spline_kind(
    nc: &cw_nurbs::NurbsCurve3,
    range: (f64, f64),
    scale: Option<f64>,
    repaired: bool,
) -> std::result::Result<Option<super::cad::CadKind>, WriteError> {
    use super::cad::CadKind;
    use super::export2d_curves::{self as fx, WrittenArc};
    let dropped = WriteError::GeometryDropped;
    let sp = |p: Point3| fx::point(p, scale);
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    use super::export2d_simplify::{Simplified, simplify, spline_ends};
    let kind = {
        let weights = nc.weights();
        if let (Some(simple), Some((ps, pe))) = (simplify(nc, range), spline_ends(nc, range)) {
            return Ok(Some(match simple {
                Simplified::Line {
                    root,
                    direction,
                    far,
                    closed,
                    ..
                } => {
                    // A closed spline's one vertex sits at its start, so the line is
                    // written out to the far point the straight was made to.
                    let pe = if closed { far } else { pe };
                    let (start, end) = fx::simplified_line(root, direction, ps, pe, scale);
                    CadKind::Line { start, end }
                }
                Simplified::Conic {
                    centre,
                    normal,
                    major,
                    ratio: 1.0,
                    start,
                    end,
                    closed,
                } => {
                    let kept = fx::stored_normal(if closed {
                        fx::closed_circle_normal(normal, major)
                    } else {
                        normal
                    });
                    let (q, n) = fx::transformed_circle(centre, kept, scale);
                    let center = Point3::new(q[0], q[1], q[2]);
                    let normal_v = Vector3::new(n[0], n[1], n[2]);
                    match fx::simplified_circle(
                        centre,
                        normal,
                        major,
                        start,
                        end,
                        ps,
                        pe,
                        closed,
                        repaired,
                        scale,
                        (kept, n),
                    ) {
                        WrittenArc::Circle { radius, .. } => CadKind::Circle {
                            center,
                            radius,
                            normal: normal_v,
                        },
                        WrittenArc::Arc {
                            radius, start, end, ..
                        } => CadKind::Arc {
                            center,
                            radius,
                            start_angle: start,
                            end_angle: end,
                            normal: normal_v,
                        },
                        WrittenArc::Dropped => return Ok(None),
                    }
                }
                Simplified::Conic {
                    centre,
                    normal,
                    major,
                    ratio,
                    start,
                    end,
                    closed,
                } => {
                    let w = fx::simplified_ellipse(
                        centre, normal, major, ratio, start, end, closed, scale,
                    );
                    CadKind::Ellipse {
                        center: w.center,
                        major_axis: w.major_axis,
                        normal: w.normal,
                        ratio: w.ratio,
                        start: w.start,
                        end: w.end,
                    }
                }
            }));
        }
        // The modeler hands the edge's curve back split at the ends of its range, at
        // the points it evaluates there: a clamped end's control point becomes that
        // point. The drawing keeps a rational control point multiplied by its weight,
        // and scales it to the output unit as the point divided by the weight, scaled,
        // and multiplied by the weight again.
        let mut pts = nc.control_points();
        let (deg, knots) = (nc.degree(), nc.knots());
        if let (Some((a, b)), true) = (spline_ends(nc, range), 2 <= pts.len() && deg < knots.len())
        {
            let last = pts.len() - 1;
            if knots[..=deg].iter().all(|&k| k == knots[0]) {
                pts[0] = Point3::new(a[0], a[1], a[2]);
            }
            if knots[knots.len() - 1 - deg..]
                .iter()
                .all(|&k| k == knots[knots.len() - 1])
            {
                pts[last] = Point3::new(b[0], b[1], b[2]);
            }
        }
        let mut cps: Vec<Point3> = pts.iter().map(|p| sp(*p)).collect();
        if cps.len() < 2 || !cps.iter().all(|p| finite(*p)) {
            return Err(dropped);
        }
        let ws = if nc.is_rational() {
            weights.clone().unwrap_or_default()
        } else {
            Vec::new()
        };
        let weighted_points = if ws.len() == pts.len() {
            pts.iter()
                .zip(&ws)
                .map(|(p, &w)| {
                    let q = Point3::new(p.x * w, p.y * w, p.z * w);
                    match scale {
                        None => q,
                        Some(_) => {
                            let c = sp(Point3::new(q.x / w, q.y / w, q.z / w));
                            Point3::new(c.x * w, c.y * w, c.z * w)
                        }
                    }
                })
                .collect()
        } else {
            Vec::new()
        };
        // A rational control point is read back from the drawing as its weighted
        // point divided by its weight.
        if weighted_points.len() == cps.len() {
            for ((c, q), &w) in cps.iter_mut().zip(&weighted_points).zip(&ws) {
                *c = Point3::new(q.x / w, q.y / w, q.z / w);
            }
        }
        let rational = nc.is_rational() && nc.weights().is_some();
        // The drawing spline reports its closure from its own curve: closed when its
        // ends meet, and its ends matching when their first derivatives agree too.
        let (closed, ends_match) = cw_geom::spline_out::written_closure(&super::dxf::spline_curve(
            nc.degree() as u32,
            nc.knots(),
            &cps,
            &weighted_points,
            &ws,
            rational,
            GLOBAL_KNOT_TOLERANCE,
            nc.is_periodic(),
        ));
        CadKind::Spline {
            degree: nc.degree() as u32,
            knots: nc.knots().to_vec(),
            control_points: cps,
            weighted_points,
            weights: ws,
            rational,
            knot_tolerance: GLOBAL_KNOT_TOLERANCE,
            closed,
            periodic: nc.is_periodic(),
            ends_match,
            fit: None,
            control_hull: false,
        }
    };
    Ok(Some(kind))
}

/// The database form of a single curve (see [`Document::to_database`]): lines, arcs,
/// circles and ellipses carry the exporter's own rounding ([`super::export2d_curves`]).
/// `None` for an arc the modeler refuses, which is left out without an error.
fn curve_kind(
    c: &Curve3D,
    scale: Option<f64>,
    z: Vector3,
) -> std::result::Result<Option<super::cad::CadKind>, WriteError> {
    use super::cad::CadKind;
    use super::export2d_curves::{self as fx, WrittenArc};
    let dropped = WriteError::GeometryDropped;
    let sp = |p: Point3| fx::point(p, scale);
    let finite = |p: Point3| p.x.is_finite() && p.y.is_finite() && p.z.is_finite();
    let turn = std::f64::consts::TAU;
    let arc = |w: WrittenArc| match w {
        WrittenArc::Circle { center, radius } => Ok(Some(CadKind::Circle {
            center,
            radius,
            normal: z,
        })),
        WrittenArc::Arc {
            center,
            radius,
            start,
            end,
        } => Ok(Some(CadKind::Arc {
            center,
            radius,
            start_angle: start,
            end_angle: end,
            normal: z,
        })),
        WrittenArc::Dropped => Ok(None),
    };
    let ellipse = |w: Option<fx::WrittenEllipse>| {
        Ok(w.map(|w| CadKind::Ellipse {
            center: w.center,
            major_axis: w.major_axis,
            normal: w.normal,
            ratio: w.ratio,
            start: w.start,
            end: w.end,
        }))
    };
    let kind = match c {
        Curve3D::InfiniteLine(_) => return Err(dropped),
        Curve3D::Line(l) => {
            let (a, b) = (l.start_point(), l.end_point());
            if !finite(a) || !finite(b) || a.distance_to(b) <= 0.0 {
                return Err(dropped);
            }
            let (start, end) = fx::line(a, b, scale);
            CadKind::Line { start, end }
        }
        Curve3D::Circle(ci) => {
            let (center, _, r) = ci.get_data();
            return arc(fx::arc(center, r, 0.0, turn, scale));
        }
        Curve3D::Arc(a) => {
            let (center, _, _, r, s, e) = a.get_data();
            return arc(fx::arc(center, r, s, e, scale));
        }
        Curve3D::Ellipse(el) => {
            let (center, _, _, ra, rb) = el.get_data();
            return ellipse(fx::ellipse(
                center,
                el.major_axis(),
                el.minor_axis(),
                ra,
                rb,
                0.0,
                turn,
                scale,
            ));
        }
        Curve3D::EllipticalArc(el) => {
            let (center, _, _, ra, rb, s, e) = el.get_data();
            return ellipse(fx::ellipse(
                center,
                el.major_axis(),
                el.minor_axis(),
                ra,
                rb,
                s,
                e,
                scale,
            ));
        }
        Curve3D::Nurbs(_) => {
            // Splines go through `curve_kinds`, which may make several entities of one.
            return Err(dropped);
        }
        Curve3D::Polyline(pl) => {
            let pts: Vec<Point3> = pl.points().iter().map(|p| sp(*p)).collect();
            if pts.len() < 2 || !pts.iter().all(|p| finite(*p)) {
                return Err(dropped);
            }
            if pts.len() == 2 {
                CadKind::Line {
                    start: pts[0],
                    end: pts[1],
                }
            } else {
                let n = pts.len();
                let knots: Vec<f64> = std::iter::once(0.0)
                    .chain((0..n).map(|i| i as f64))
                    .chain(std::iter::once((n - 1) as f64))
                    .collect();
                CadKind::Spline {
                    degree: 1,
                    knots,
                    control_points: pts,
                    weighted_points: Vec::new(),
                    weights: Vec::new(),
                    rational: false,
                    knot_tolerance: GLOBAL_KNOT_TOLERANCE,
                    closed: false,
                    periodic: false,
                    ends_match: false,
                    fit: None,
                    control_hull: false,
                }
            }
        }
        // A curve kind this writer does not know cannot be expressed.
        _ => return Err(dropped),
    };
    Ok(Some(kind))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn categories_and_linetypes() {
        assert_eq!(GeometryCategory::ALL.len(), 20);
        assert_eq!(GeometryCategory::Text.code(), 16);
        assert_eq!(
            GeometryCategory::from_name("BendExtent"),
            Some(GeometryCategory::BendExtent)
        );
        assert_eq!(GeometryCategory::from_code(20), None);
        assert_eq!(map_linetype("hidden"), 1);
        assert_eq!(map_linetype("Center"), 9);
        assert_eq!(map_linetype("DIVIDE"), 11);
        assert_eq!(map_linetype("Continuous"), 0);
    }

    #[test]
    fn builtin_templates() {
        let f = LayerTemplate::builtin("Fusion Default").unwrap();
        let names: Vec<&str> = f.layers.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "OUTER_PROFILES",
                "INTERIOR_PROFILES",
                "BEND",
                "BEND_EXTENT",
                "TEXT"
            ]
        );
        assert_eq!(f.rules.len(), 5);
        assert_eq!(f.layers[3].line_weight.to_bits(), 0x3fc0_a3d7_0000_0000);
        let cam = LayerTemplate::builtin("CAM Generic").unwrap();
        // Shared names share one layer; Construction is listed last.
        assert_eq!(cam.layers.iter().filter(|l| l.name == "Bend").count(), 1);
        assert_eq!(cam.layers.last().unwrap().name, "Construction");
        assert_eq!(cam.rules.len(), 19);
        let inv = LayerTemplate::builtin("Inventor Compatible").unwrap();
        assert!(inv.layers.iter().all(|l| l.name.starts_with("IV_")));
        assert!(LayerTemplate::builtin("Nope").is_none());
    }

    #[test]
    fn template_json_and_fallbacks() {
        let t = LayerTemplate::from_json(
            r#"{"templateName":"T","layers":[{"name":"A","color":{"g":3,"aciIndex":0},"linetype":"DASHED","lineWeight":0.35,"visible":false}],
                "mappingRules":[{"category":"OuterProfile","layerName":"A"},{"category":"Bogus","layerName":"A"}]}"#,
        )
        .unwrap();
        assert_eq!(t.name, "T");
        let c = t.layers[0].color;
        // Missing channels read as 255; an index of zero stays zero.
        assert_eq!((c.r, c.g, c.b, c.aci), (255, 3, 255, 0));
        assert!(!t.layers[0].visible);
        assert_eq!(t.rules.len(), 1);
        let back = LayerTemplate::from_json(&t.to_json()).unwrap();
        assert_eq!(back, t);
        // Other JSON reads as an empty template; only text that is not JSON fails.
        assert_eq!(LayerTemplate::from_json("[]").unwrap().layers.len(), 0);
        assert!(LayerTemplate::from_json("{").is_err());
        // Keys without regard to case; channels cut to a byte; fractional channels and an
        // absent colour take their defaults; every layer element makes a layer.
        let t = LayerTemplate::from_json(
            r#"{"LAYERS":[{"Name":"B","COLOR":{"r":256,"g":-1,"b":2.5,"aciIndex":300},"lineweight":-1,"visible":"no"},
                7, {"name":"C"}],"mappingrules":[{"category":"Text"}]}"#,
        )
        .unwrap();
        assert_eq!(t.name, "");
        assert_eq!(t.layers.len(), 3);
        let c = t.layers[0].color;
        assert_eq!((c.r, c.g, c.b, c.aci), (0, 255, 255, 300));
        assert_eq!(t.layers[0].line_weight, -1.0);
        assert!(t.layers[0].visible);
        assert_eq!(t.layers[1].name, "");
        assert_eq!(t.layers[1].linetype, "Continuous");
        assert_eq!(t.layers[1].line_weight, 0.25);
        let c = t.layers[2].color;
        assert_eq!((c.r, c.g, c.b, c.aci), (255, 255, 255, 7));
        assert_eq!(t.rules[0].layer_name, "");
    }

    #[test]
    fn units_and_names() {
        assert_eq!(
            Export2DUnit::from_unit_system("inchimperial"),
            Some(Export2DUnit::Inch)
        );
        assert_eq!(Export2DUnit::from_unit_system("Kilometer"), None);
        assert_eq!(Export2DUnit::Micron.code(), 6);
        assert_eq!(Export2DUnit::Micron.insunits(), 0);
        assert_eq!(Export2DUnit::Hectometer.insunits(), 16);
        assert_eq!(Export2DUnit::custom_system_id(Some("foot")), "Imperial");
        assert_eq!(
            Export2DUnit::custom_system_id(Some("nauticalMile")),
            "CmMKS"
        );
        assert_eq!(Export2DUnit::custom_system_id(Some("mil")), "mil");
        assert_eq!(Export2DUnit::custom_system_id(None), "CmMKS");
        assert_eq!(layer_name("", 3), "3");
        assert_eq!(layer_name("A/B:C", 0), "A$B$C");
        assert_eq!(layer_name("Bend Extent", 0), "Bend Extent");
        // Spaces are not repaired, and a name that starts or ends with one is refused,
        // a name of spaces only included.
        assert_eq!(layer_name("Outer ", 0), "Outer ");
        assert!(!layer_name_is_valid("Outer "));
        assert!(!layer_name_is_valid("  Outer"));
        assert!(!layer_name_is_valid("   "));
        assert!(layer_name_is_valid("Bend Extent"));
    }

    #[test]
    fn layer_lookup_rules() {
        let mut d = Document::default();
        let mut t = LayerTemplate::builtin("Fusion Default").unwrap();
        d.apply_template(&t);
        // The default layer is added after the template's.
        assert_eq!(d.layers.last().unwrap().name, "0");
        assert_eq!(d.layer_for_category(GeometryCategory::BendExtent), Some(3));
        // No rule for the category: the default layer.
        assert_eq!(d.layer_for_category(GeometryCategory::Custom), Some(5));
        // The first rule decides even when it names no layer.
        t.rules.insert(
            0,
            MappingRule {
                category: GeometryCategory::OuterProfile,
                layer_name: "MISSING".into(),
            },
        );
        d.apply_template(&t);
        assert_eq!(
            d.layer_for_category(GeometryCategory::OuterProfile),
            Some(5)
        );
        // No rules at all: nothing.
        t.rules.clear();
        d.apply_template(&t);
        assert_eq!(d.layer_for_category(GeometryCategory::OuterProfile), None);
    }

    #[test]
    fn colours() {
        assert_eq!(aci_to_rgb(1), [255, 0, 0]);
        assert_eq!(aci_to_rgb(0), [255, 255, 255]);
        assert_eq!(aci_to_rgb(256), [255, 255, 255]);
        assert_eq!(rgb_to_aci([255, 0, 0]), 1);
        assert_eq!(rgb_to_aci([250, 2, 1]), 1);
        assert_eq!(written_color([0, 0, 0]), WrittenColor::Index(250));
        assert_eq!(written_color([255, 255, 255]), WrittenColor::Index(7));
        assert_eq!(written_color([255, 0, 0]), WrittenColor::Index(1));
        assert_eq!(written_color([255, 255, 0]), WrittenColor::Index(2));
        assert_eq!(written_color([0, 0, 255]), WrittenColor::Index(5));
        assert_eq!(
            written_color([128, 128, 128]),
            WrittenColor::Rgb([128, 128, 128])
        );
        // A dark grey maps to 8, which is not kept.
        assert_eq!(written_color([40, 40, 40]), WrittenColor::Rgb([40, 40, 40]));
        assert_eq!(written_color([100, 50, 0]), WrittenColor::Rgb([100, 50, 0]));
        // Greys between the kept indices are written as true colour; index 255 is kept.
        assert_eq!(
            written_color([220, 220, 220]),
            WrittenColor::Rgb([220, 220, 220])
        );
        assert_eq!(written_color([250, 250, 250]), WrittenColor::Index(7));
        assert_eq!(aci_to_rgb(8), [65, 65, 65]);
        assert_eq!(aci_to_rgb(250), [84, 84, 84]);
        assert_eq!(aci_to_rgb(121), [127, 255, 223]);
        assert_eq!(rgb_to_aci([84, 84, 84]), 250);
    }

    #[test]
    fn chaining() {
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let line = |a: Point3, b: Point3| Curve3D::Line(cw_geom::Line3D::create(a, b).unwrap());
        // A square given out of order and with one side reversed, a quarter arc
        // about -Z, and a circle.
        let arc = cw_geom::Arc3D::create_by_center(
            p(20.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(1.0, 0.0, 0.0),
            1.0,
            0.0,
            std::f64::consts::FRAC_PI_2,
        )
        .unwrap();
        let circle = cw_geom::Circle3D::create_by_center(p(5.0, 5.0), Vector3::Z, 1.0).unwrap();
        let curves = vec![
            line(p(0.0, 0.0), p(1.0, 0.0)),
            Curve3D::Circle(circle),
            line(p(1.0, 1.0), p(0.0, 1.0)),
            line(p(1.0, 1.0), p(1.0, 0.0)),
            Curve3D::Arc(arc),
            line(p(0.0, 1.0), p(0.0, 0.0)),
            line(p(21.0, 0.0), p(25.0, 0.0)),
            line(p(40.0, 0.0), p(41.0, 0.0)),
        ];
        let mut d = Document::default();
        d.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        d.add_curves(&curves, 0).unwrap();
        assert_eq!(d.entities.len(), 5);
        let Entity::Chain { vertices, closed } = &d.entities[0].entity else {
            panic!("square");
        };
        assert!(*closed);
        assert_eq!(vertices.len(), 4);
        assert_eq!(vertices[0].point, p(0.0, 0.0));
        assert_eq!(vertices[1].point, p(1.0, 0.0));
        assert_eq!(vertices[2].point, p(1.0, 1.0));
        assert!(vertices.iter().all(|v| v.bulge == 0.0));
        // The arc about -Z and the line meet but do not close: an open run is not
        // chained. Every curve outside the square follows in input order: the circle,
        // the arc, the line it meets, the lone line.
        assert!(matches!(
            d.entities[1].entity,
            Entity::Curve(Curve3D::Circle(_))
        ));
        assert!(matches!(
            d.entities[2].entity,
            Entity::Curve(Curve3D::Arc(_))
        ));
        assert!(matches!(
            d.entities[3].entity,
            Entity::Curve(Curve3D::Line(_))
        ));
        assert!(matches!(
            d.entities[4].entity,
            Entity::Curve(Curve3D::Line(_))
        ));
        // A closed loop of a line and a half circle about -Z keeps its arc as a
        // negative half-turn bulge.
        let half = cw_geom::Arc3D::create_by_center(
            p(51.0, 0.0),
            Vector3::new(0.0, 0.0, -1.0),
            Vector3::new(1.0, 0.0, 0.0),
            1.0,
            0.0,
            std::f64::consts::PI,
        )
        .unwrap();
        let mut d2 = Document::default();
        d2.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        d2.add_curves(&[Curve3D::Arc(half), line(p(50.0, 0.0), p(52.0, 0.0))], 0)
            .unwrap();
        assert_eq!(d2.entities.len(), 1);
        let Entity::Chain { vertices, closed } = &d2.entities[0].entity else {
            panic!("half disc");
        };
        assert!(*closed && vertices.len() == 2);
        assert!((vertices[0].bulge + 1.0).abs() < 1e-12);
        assert_eq!(vertices[1].bulge, 0.0);
        // Spline approximations: two points give a line, more give a polyline, closed
        // when the ends meet.
        let mut d3 = Document::default();
        d3.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        d3.add_polyline(&[p(0.0, 0.0), p(1.0, 0.0)], 0).unwrap();
        d3.add_polyline(&[p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0)], 0)
            .unwrap();
        d3.add_polyline(&[p(0.0, 0.0), p(1.0, 0.0), p(1.0, 1.0), p(0.0, 0.0)], 0)
            .unwrap();
        d3.add_polyline(&[p(0.0, 0.0), p(1.0, 0.0), Point3::new(1.0, 1.0, 1.0)], 0)
            .unwrap();
        assert!(d3.add_polyline(&[p(0.0, 0.0)], 0).is_err());
        assert!(matches!(
            d3.entities[0].entity,
            Entity::Curve(Curve3D::Line(_))
        ));
        assert!(
            matches!(&d3.entities[1].entity, Entity::Chain { vertices, closed: false } if vertices.len() == 3)
        );
        assert!(
            matches!(&d3.entities[2].entity, Entity::Chain { vertices, closed: true } if vertices.len() == 3)
        );
        assert!(
            matches!(&d3.entities[3].entity, Entity::Chain3d { points, closed: false } if points.len() == 3)
        );
        assert!(d.add_curves(&curves, 99).is_err());
    }

    #[test]
    fn sampler_follows_the_settled_rule() {
        let c = Curve3D::Circle(
            cw_geom::Circle3D::create_by_center(Point3::new(0.0, 0.0, 0.0), Vector3::Z, 10.0)
                .unwrap(),
        );
        let r = c.parameter_range();
        let pts = sample_curve(&c, r.start, r.end, 0.01);
        // Closed: the first point repeats at the end.
        assert_eq!(pts.first(), pts.last());
        // Every chord is within tolerance: sagitta of a segment of the circle.
        for w in pts.windows(2) {
            let half = w[0].distance_to(w[1]) / 2.0;
            let sag = 10.0 - (100.0 - half * half).sqrt();
            assert!(sag < 0.01, "{sag}");
        }
        // Splits halve parameter spans: 64 or 128 spans for this tolerance.
        assert!(matches!(pts.len() - 1, 64 | 128), "{}", pts.len());
        // A zero tolerance stops at the depth cap: 2^20 spans.
        let line = Curve3D::Line(
            cw_geom::Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 0.0, 0.0))
                .unwrap(),
        );
        let r = line.parameter_range();
        assert_eq!(
            sample_curve(&line, r.start, r.end, 0.0).len(),
            (1 << 20) + 1
        );
        // An infinite tolerance keeps the ends.
        assert_eq!(sample_curve(&c, 0.0, 1.0, f64::INFINITY).len(), 2);
    }

    #[test]
    fn bulged_polylines_reverse() {
        let v = |x: f64, bulge: f64| ChainVertex {
            point: Point3::new(x, 0.0, 0.0),
            bulge,
        };
        let open = [v(0.0, 0.5), v(1.0, -0.25), v(2.0, 0.0)];
        let r = reverse_bulged(&open, false);
        assert_eq!(r, vec![v(2.0, 0.25), v(1.0, -0.5), v(0.0, 0.0)]);
        let closed = [v(0.0, 0.5), v(1.0, -0.25), v(2.0, 0.125)];
        let r = reverse_bulged(&closed, true);
        // Segments 0→1 (0.5), 1→2 (−0.25), 2→0 (0.125) reversed: 2→1, 1→0, 0→2.
        assert_eq!(r, vec![v(2.0, 0.25), v(1.0, -0.5), v(0.0, -0.125)]);
        assert_eq!(reverse_bulged(&r, true), closed.to_vec());
    }

    #[test]
    fn database_of_a_document() {
        use crate::formats::cad::{CadColor, CadKind};
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let line = |a: Point3, b: Point3| Curve3D::Line(cw_geom::Line3D::create(a, b).unwrap());
        let minus_z = Vector3::new(0.0, 0.0, -1.0);
        let cw_arc = |c: Point3| {
            Curve3D::Arc(
                cw_geom::Arc3D::create_by_center(
                    c,
                    minus_z,
                    Vector3::new(1.0, 0.0, 0.0),
                    if c.x > 30.0 { 2.0 } else { 1.0 },
                    0.0,
                    std::f64::consts::FRAC_PI_2,
                )
                .unwrap(),
            )
        };
        let mut d = Document::default();
        d.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        d.units = Some(Export2DUnit::Millimeter);
        let bend = d.layers.iter().position(|l| l.name == "BEND").unwrap();
        d.layers[bend].visible = false;
        let outer = d
            .layer_for_category(GeometryCategory::OuterProfile)
            .unwrap();
        let text = d.layer_for_category(GeometryCategory::Text).unwrap();
        d.add_curves(
            &[
                line(p(0.0, 0.0), p(1.0, 0.0)),
                line(p(1.0, 0.0), p(1.0, 1.0)),
                line(p(1.0, 1.0), p(0.0, 1.0)),
                line(p(0.0, 1.0), p(0.0, 0.0)),
                cw_arc(p(20.0, 0.0)),
                line(p(20.0, -1.0), p(15.0, -1.0)),
            ],
            outer,
        )
        .unwrap();
        d.add_curves(&[cw_arc(p(40.0, 0.0))], bend).unwrap();
        let ellipse = cw_geom::EllipticalArc3D::create(
            p(0.0, 10.0),
            Vector3::Z,
            Vector3::new(1.0, 0.0, 0.0),
            2.0,
            1.0,
            0.0,
            std::f64::consts::TAU,
        )
        .unwrap();
        let poly = |pts: Vec<Point3>| Curve3D::Polyline(cw_geom::Polyline3D::create(pts).unwrap());
        d.add_curves(
            &[
                Curve3D::EllipticalArc(ellipse),
                poly(vec![p(0.0, 20.0), p(1.0, 20.0)]),
                poly(vec![p(0.0, 30.0), p(1.0, 31.0), p(2.0, 30.0)]),
            ],
            text,
        )
        .unwrap();
        d.add_point(p(5.0, 5.0), outer);
        let db = d.to_database().unwrap();
        assert_eq!(
            (db.insunits, db.surfu, db.surfv, db.measurement),
            (4, 2, 2, 0)
        );
        let names: Vec<&str> = db.layers.iter().map(|l| l.name.as_str()).collect();
        assert_eq!(
            names,
            [
                "0",
                "OUTER_PROFILES",
                "INTERIOR_PROFILES",
                "BEND",
                "BEND_EXTENT",
                "TEXT"
            ]
        );
        assert!(
            db.layers
                .iter()
                .all(|l| l.color == 7 && l.linetype == "Continuous" && l.line_weight == -3)
        );
        assert_eq!(db.layers.iter().filter(|l| !l.on).count(), 1);
        assert!(!db.layers[3].on);
        let kinds: Vec<&CadKind> = db.entities.iter().map(|e| &e.kind).collect();
        assert_eq!(kinds.len(), 8);
        // The square, in millimetres.
        let CadKind::LwPolyline {
            vertices,
            closed,
            normal,
            ..
        } = kinds[0]
        else {
            panic!()
        };
        assert!(*closed && vertices.len() == 4 && *normal == Vector3::Z);
        assert_eq!((vertices[2].x, vertices[2].y), (10.0, 10.0));
        // The arc and line meet but do not close: written one by one. The arc goes in
        // by its centre, radius and angles alone, about +Z whatever its own normal, as
        // the recorded exports of arcs about -Z show.
        let CadKind::Arc {
            center,
            start_angle,
            end_angle,
            normal,
            ..
        } = kinds[1]
        else {
            panic!()
        };
        assert_eq!(
            (*center, *normal),
            (Point3::new(200.0, 0.0, 0.0), Vector3::Z)
        );
        assert_eq!(
            (*start_angle, *end_angle),
            (0.0, std::f64::consts::FRAC_PI_2)
        );
        assert!(matches!(kinds[2], CadKind::Line { .. }));
        // A lone arc about -Z is written about +Z by its stored angles.
        let CadKind::Arc {
            center,
            radius,
            start_angle,
            end_angle,
            normal,
        } = kinds[3]
        else {
            panic!()
        };
        assert_eq!(
            (*center, *radius, *normal),
            (Point3::new(400.0, 0.0, 0.0), 20.0, Vector3::Z)
        );
        assert_eq!(
            (*start_angle, *end_angle),
            (0.0, std::f64::consts::FRAC_PI_2)
        );
        // A whole-turn elliptical arc is a whole ellipse, written from -pi to pi as
        // every recorded whole ellipse is.
        let CadKind::Ellipse {
            ratio,
            start,
            end,
            major_axis,
            ..
        } = kinds[4]
        else {
            panic!()
        };
        assert_eq!(
            (*ratio, *start, *end),
            (0.5, -std::f64::consts::PI, std::f64::consts::PI)
        );
        assert_eq!(*major_axis, Vector3::new(20.0, 0.0, 0.0));
        assert!(matches!(kinds[5], CadKind::Line { .. }));
        // A point list of three points is an open polyline, its vertices through the
        // body transform (so 1 cm becomes 9.999999999999998 mm).
        let CadKind::LwPolyline {
            vertices, closed, ..
        } = kinds[6]
        else {
            panic!("{:?}", kinds[6])
        };
        assert!(!*closed);
        let xy: Vec<(f64, f64)> = vertices.iter().map(|v| (v.x, v.y)).collect();
        assert_eq!(
            xy,
            [
                (0.0, 300.0),
                (9.999999999999998, 310.0),
                (19.999999999999996, 300.0)
            ]
        );
        assert_eq!(kinds[7], &CadKind::Point(Point3::new(50.0, 50.0, 0.0)));
        assert!(
            db.entities[..7]
                .iter()
                .all(|e| e.color == CadColor::ByBlock)
        );
        assert_eq!(db.entities[7].color, CadColor::ByLayer);
        // The DXF carries it all.
        let text = crate::formats::dxf::write_dxf(&db, crate::formats::cad::CadVersion::R2018);
        let (back, report) = crate::formats::dxf::read_dxf(text.as_bytes()).unwrap();
        assert!(report.skipped.is_empty());
        assert_eq!(back.entities.len(), 8);
        // Degenerate geometry is dropped.
        let mut bad = Document::default();
        bad.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        bad.add_curves(&[poly(vec![p(1.0, 1.0), p(1.0, 1.0)])], 0)
            .unwrap();
        bad.entities[0].entity = Entity::Chain {
            vertices: vec![],
            closed: false,
        };
        assert_eq!(bad.to_database(), Err(WriteError::GeometryDropped));
    }

    /// A layer whose name keeps trailing spaces is not made: its geometry goes on
    /// layer 0.
    #[test]
    fn a_refused_layer_name_puts_its_geometry_on_layer_zero() {
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let line = Curve3D::Line(cw_geom::Line3D::create(p(0.0, 0.0), p(1.0, 0.0)).unwrap());
        let mut d = Document::default();
        d.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        let outer = d
            .layer_for_category(GeometryCategory::OuterProfile)
            .unwrap();
        d.layers[outer].name = "OUTER ".into();
        d.add_curves(&[line], outer).unwrap();
        let db = d.to_database().unwrap();
        assert!(db.layers.iter().all(|l| l.name != "OUTER "));
        assert_eq!(db.layers[db.entities[0].layer].name, "0");
    }

    #[test]
    fn write_targets_are_checked() {
        assert_eq!(target_folder("a/b/c.dxf"), std::path::PathBuf::from("a/b"));
        assert_eq!(target_folder("a\\c.dwg"), std::path::PathBuf::from("a"));
        assert_eq!(target_folder("c.dxf"), std::path::PathBuf::from("."));
        assert_eq!(target_folder("/c.dxf"), std::path::PathBuf::from("/"));
        let root = std::env::temp_dir().join(format!("cw_export2d_targets_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        let at = |name: &str| root.join(name).to_string_lossy().into_owned();
        assert_eq!(
            prepare_target(&at("missing/x.dxf")),
            Err(WriteError::FolderNotFound)
        );
        std::fs::write(root.join("plain"), b"x").unwrap();
        assert_eq!(
            prepare_target(&at("plain/x.dxf")),
            Err(WriteError::FolderNotFound)
        );
        // An existing target is removed; the probe leaves nothing behind.
        std::fs::write(root.join("old.dxf"), b"old").unwrap();
        assert_eq!(prepare_target(&at("old.dxf")), Ok(()));
        assert!(!root.join("old.dxf").exists());
        let left: Vec<_> = std::fs::read_dir(&root)
            .unwrap()
            .map(|e| e.unwrap().file_name())
            .collect();
        assert_eq!(left, vec![std::ffi::OsString::from("plain")]);
        // A folder standing where the target goes cannot be removed as a file.
        std::fs::create_dir(root.join("taken.dxf")).unwrap();
        assert_eq!(prepare_target(&at("taken.dxf")), Err(WriteError::FileInUse));
        // A folder without write permission (unless permissions are not enforced here).
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let ro = root.join("ro");
            std::fs::create_dir(&ro).unwrap();
            std::fs::set_permissions(&ro, std::fs::Permissions::from_mode(0o555)).unwrap();
            let enforced = std::fs::File::create(ro.join("check")).is_err();
            let _ = std::fs::remove_file(ro.join("check"));
            let got = prepare_target(&at("ro/x.dxf"));
            assert_eq!(
                got,
                if enforced {
                    Err(WriteError::FolderNotWritable)
                } else {
                    Ok(())
                }
            );
            std::fs::set_permissions(&ro, std::fs::Permissions::from_mode(0o755)).unwrap();
        }
        assert_eq!(WriteError::OutputMissing.code(), 6);
        assert_eq!(
            WriteError::FileInUse.message_id(),
            Some("FPExportFileInUse")
        );
        assert_eq!(WriteError::GeometryDropped.message_id(), None);
        assert_eq!(
            WriteError::FolderNotFound.analytics_id(),
            Some("Export2D.DestinationFolderMissing")
        );
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn documents_are_written_as_dxf_or_dwg() {
        let root = std::env::temp_dir().join(format!("cw_export2d_write_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        std::fs::create_dir_all(&root).unwrap();
        let p = |x: f64, y: f64| Point3::new(x, y, 0.0);
        let line = |a: Point3, b: Point3| Curve3D::Line(cw_geom::Line3D::create(a, b).unwrap());
        let mut d = Document::default();
        d.apply_template(&LayerTemplate::builtin("Fusion Default").unwrap());
        d.add_curves(&[line(p(0.0, 0.0), p(1.0, 0.0))], 0).unwrap();
        let dxf = root.join("a.DXF").to_string_lossy().into_owned();
        d.write(&dxf).unwrap();
        let text = std::fs::read_to_string(&dxf).unwrap();
        assert!(text.contains("AC1032"));
        let dwg = root.join("a.dwg").to_string_lossy().into_owned();
        d.write(&dwg).unwrap();
        assert_eq!(&std::fs::read(&dwg).unwrap()[..6], b"AC1032");
        // A missing folder, and a document that cannot be written leaves no file.
        let missing = root.join("no/a.dxf").to_string_lossy().into_owned();
        assert_eq!(d.write(&missing), Err(WriteError::FolderNotFound));
        d.entities[0].entity = Entity::Chain {
            vertices: Vec::new(),
            closed: false,
        };
        assert_eq!(d.write(&dxf), Err(WriteError::GeometryDropped));
        assert!(!std::path::Path::new(&dxf).exists());
        let _ = std::fs::remove_dir_all(&root);
    }
}
