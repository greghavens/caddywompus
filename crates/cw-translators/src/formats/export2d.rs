//! Export2D (translators-and-derivatives.md §11): layer templates, the 2D document the
//! DXF and DWG writers take, curve chaining and the spline sampler.
//!
//! A document holds layers, category mapping rules and entities. Geometry is kept in
//! centimetres (the model unit) and scaled to the document's unit by the writers. Curves
//! go in through [`Document::add_curves`]: lines and open circular arcs about the Z axis
//! are joined end to end into chains (one polyline each), everything else stays a single
//! entity, in input order after the chains.

use cw_geom::Curve3D;
use cw_math::Point3;
use cw_math::eval::CurveEvaluator;

use crate::error::{Result, TranslatorError};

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

/// The writer's colour rule for an entity's RGB colour (its layer's): black is index 250
/// and white 7; greys (saturation at most 0.2) go by average brightness to 7, 254, 253,
/// 252, 251, 250 or 8; other colours take the index of their hue sector (24 sectors, red
/// first), brightness band and paleness, the six pure-hue row starts read as indices 1–6.
/// Only indices 1–7, 250 and 255 are kept; anything else is written as the true colour.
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
    if (1..=7).contains(&code) || code == 250 || code == 255 {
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
    /// run about +Z), each chain of two or more pieces one entity; a piece that joins
    /// nothing stays a single curve. The other curves follow one by one in input order.
    ///
    /// # Errors
    /// A layer index out of range or an unbounded line.
    pub fn add_curves(&mut self, curves: &[Curve3D], layer: usize) -> Result<()> {
        if layer >= self.layers.len() {
            return Err(TranslatorError::invalid("no such layer"));
        }
        let tol = CHAIN_TOLERANCE;
        let mut pieces: Vec<Piece> = Vec::new();
        let mut others = Vec::new();
        for c in curves {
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
                    curve: c.clone(),
                }),
                Curve3D::Arc(a) => {
                    let normal = a.normal();
                    if normal.x.abs() <= 1e-12 && normal.y.abs() <= 1e-12 {
                        let q = (a.sweep() / 4.0).tan();
                        pieces.push(Piece {
                            a: a.start_point(),
                            b: a.end_point(),
                            bulge: if normal.z > 0.0 { q } else { -q },
                            curve: c.clone(),
                        });
                    } else {
                        others.push(c.clone());
                    }
                }
                _ => others.push(c.clone()),
            }
        }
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
            self.push_chain(chain, layer, tol);
        }
        for c in others {
            self.entities.push(DocumentEntity {
                layer,
                entity: Entity::Curve(c),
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

    fn push_chain(&mut self, mut chain: Vec<Piece>, layer: usize, tol: f64) {
        if chain.len() < 2 {
            if let Some(p) = chain.pop() {
                self.entities.push(DocumentEntity {
                    layer,
                    entity: Entity::Curve(p.curve),
                });
            }
            return;
        }
        let closed = chain.len() > 1 && chain[0].a.distance_to(chain[chain.len() - 1].b) <= tol;
        let z = chain[0].a.z;
        let flat = chain
            .iter()
            .all(|p| (p.a.z - z).abs() <= tol && (p.b.z - z).abs() <= tol);
        let has_arcs = chain.iter().any(|p| p.bulge != 0.0);
        if flat {
            let mut vertices: Vec<ChainVertex> = chain
                .iter()
                .map(|p| ChainVertex {
                    point: p.a,
                    bulge: p.bulge,
                })
                .collect();
            if !closed {
                vertices.push(ChainVertex {
                    point: chain[chain.len() - 1].b,
                    bulge: 0.0,
                });
            }
            self.entities.push(DocumentEntity {
                layer,
                entity: Entity::Chain { vertices, closed },
            });
        } else if !has_arcs {
            let mut points: Vec<Point3> = chain.iter().map(|p| p.a).collect();
            if !closed {
                points.push(chain[chain.len() - 1].b);
            }
            self.entities.push(DocumentEntity {
                layer,
                entity: Entity::Chain3d { points, closed },
            });
        } else {
            // Arcs at different heights cannot share one 2D polyline: the pieces go
            // one by one.
            for p in chain {
                self.entities.push(DocumentEntity {
                    layer,
                    entity: Entity::Curve(p.curve),
                });
            }
        }
    }
}

/// A chainable piece: its ends in running order, the bulge of an arc about +Z and the
/// original curve.
#[derive(Clone, Debug)]
struct Piece {
    a: Point3,
    b: Point3,
    bulge: f64,
    curve: Curve3D,
}

impl Piece {
    fn reversed(&self) -> Self {
        Self {
            a: self.b,
            b: self.a,
            bulge: -self.bulge,
            curve: self.curve.clone(),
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

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Vector3;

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
        assert_eq!(d.entities.len(), 4);
        let Entity::Chain { vertices, closed } = &d.entities[0].entity else {
            panic!("square");
        };
        assert!(*closed);
        assert_eq!(vertices.len(), 4);
        assert_eq!(vertices[0].point, p(0.0, 0.0));
        assert_eq!(vertices[1].point, p(1.0, 0.0));
        assert_eq!(vertices[2].point, p(1.0, 1.0));
        assert!(vertices.iter().all(|v| v.bulge == 0.0));
        // The arc about -Z joined by a line before it: it runs clockwise, a negative
        // quarter-turn bulge.
        let Entity::Chain { vertices, closed } = &d.entities[1].entity else {
            panic!("arc");
        };
        assert!(!*closed && vertices.len() == 3);
        assert_eq!(vertices[0].point, p(25.0, 0.0));
        assert_eq!(vertices[0].bulge, 0.0);
        assert!((vertices[1].point.x - 21.0).abs() < 1e-12);
        assert!((vertices[1].bulge + (std::f64::consts::FRAC_PI_2 / 4.0).tan()).abs() < 1e-12);
        // A line that joins nothing stays a line; then the circle.
        assert!(matches!(
            d.entities[2].entity,
            Entity::Curve(Curve3D::Line(_))
        ));
        assert!(matches!(
            d.entities[3].entity,
            Entity::Curve(Curve3D::Circle(_))
        ));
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
}
