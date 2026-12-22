//! Tools, tool presets and tool libraries.
//!
//! A [`Tool`] holds its type, geometry (cm and degrees as noted per field), post-processing
//! numbers and presets (feeds and speeds). Tool libraries are JSON documents; a round trip
//! through [`Tool::to_json`] and [`Tool::from_json`] is lossless, keys this crate does not model
//! are carried along untouched. Libraries are written as version 36; a tool's unit must be
//! exactly `millimeters` or `inches`.

use serde_json::{Map, Value as Json, json};

use crate::error::{CamError, CamResult};

macro_rules! tool_types {
    ($( $variant:ident = $v:expr, $name:literal ;)+) => {
        /// Tool type, numbered as the NC/post tool types.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum ToolType {
            $(
                #[doc = $name]
                $variant
            ),+
        }

        impl ToolType {
            /// Every type in numeric order.
            pub const ALL: &'static [ToolType] = &[$(ToolType::$variant),+];

            /// Numeric type.
            #[must_use]
            pub const fn value(self) -> i32 {
                match self { $(ToolType::$variant => $v),+ }
            }

            /// Library type name.
            #[must_use]
            pub const fn type_name(self) -> &'static str {
                match self { $(ToolType::$variant => $name),+ }
            }

            /// Type with that number.
            #[must_use]
            pub fn from_value(v: i32) -> Option<ToolType> {
                ToolType::ALL.iter().copied().find(|t| t.value() == v)
            }

            /// Type with that library name.
            #[must_use]
            pub fn from_type_name(n: &str) -> Option<ToolType> {
                ToolType::ALL.iter().copied().find(|t| t.type_name() == n)
            }
        }
    };
}

tool_types! {
    Unspecified = 0, "unspecified";
    Drill = 1, "drill";
    CenterDrill = 2, "center drill";
    SpotDrill = 3, "spot drill";
    BlockDrill = 4, "block drill";
    FlatEndMill = 5, "flat end mill";
    BallEndMill = 6, "ball end mill";
    BullNoseEndMill = 7, "bull nose end mill";
    ChamferMill = 8, "chamfer mill";
    FaceMill = 9, "face mill";
    SlotMill = 10, "slot mill";
    RadiusMill = 11, "radius mill";
    DovetailMill = 12, "dovetail mill";
    TaperedMill = 13, "tapered mill";
    LollipopMill = 14, "lollipop mill";
    TapRightHand = 15, "tap right hand";
    TapLeftHand = 16, "tap left hand";
    Reamer = 17, "reamer";
    BoringBar = 18, "boring bar";
    CounterBore = 19, "counter bore";
    CounterSink = 20, "counter sink";
    Holder = 21, "holder";
    TurningGeneral = 22, "turning general";
    TurningThreading = 23, "turning threading";
    TurningGrooving = 24, "turning grooving";
    TurningBoring = 25, "turning boring";
    TurningCustom = 26, "turning custom";
    Probe = 27, "probe";
    Wire = 28, "wire";
    WaterJet = 29, "water jet";
    LaserCutter = 30, "laser cutter";
    Welder = 31, "welder";
    Grinder = 32, "grinder";
    FormMill = 33, "form mill";
    RotaryBroach = 34, "rotary broach";
    SlotBroach = 35, "slot broach";
    PlasmaCutter = 36, "plasma cutter";
    Marker = 37, "marker";
    ThreadMill = 38, "thread mill";
    LaserPowder = 39, "laser powder";
    LaserWire = 40, "laser wire";
    ElectricArcWire = 41, "electric arc wire";
    CircleSegmentTaper = 42, "circle segment taper";
    CircleSegmentBarrel = 43, "circle segment barrel";
    CircleSegmentOval = 44, "circle segment oval";
    CircleSegmentLens = 45, "circle segment lens";
    CornerChamferEndMill = 46, "corner chamfer end mill";
    ToolBlock = 47, "tool block";
    ToolStation = 48, "tool station";
}

impl ToolType {
    /// True for the turning types (22-26).
    #[must_use]
    pub fn is_turning(self) -> bool {
        (22..=26).contains(&self.value())
    }

    /// True only for the probe.
    #[must_use]
    pub fn is_probe(self) -> bool {
        self == ToolType::Probe
    }

    /// True for jet cutting heads.
    #[must_use]
    pub fn is_jet(self) -> bool {
        matches!(
            self,
            ToolType::WaterJet | ToolType::LaserCutter | ToolType::PlasmaCutter
        )
    }

    /// True for hole-making tools.
    #[must_use]
    pub fn is_hole_making(self) -> bool {
        matches!(
            self,
            ToolType::Drill
                | ToolType::CenterDrill
                | ToolType::SpotDrill
                | ToolType::BlockDrill
                | ToolType::TapRightHand
                | ToolType::TapLeftHand
                | ToolType::Reamer
                | ToolType::BoringBar
                | ToolType::CounterBore
                | ToolType::CounterSink
        )
    }
}

/// Length unit of a library entry (geometry in the file is in this unit).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ToolUnit {
    /// Millimetres.
    Millimeters,
    /// Inches.
    Inches,
}

impl ToolUnit {
    /// A file length in this unit, in cm.
    fn to_cm(self, v: f64) -> f64 {
        match self {
            ToolUnit::Millimeters => v / 10.0,
            ToolUnit::Inches => v * 2.54,
        }
    }

    /// A length in cm, in this unit. Of the doubles next to the plain product, the one with the
    /// shortest decimal form that maps back to `v` exactly is chosen, so a value read from a file
    /// is written back unchanged and a value set in cm is written without float noise.
    fn from_cm(self, v: f64) -> f64 {
        let c = match self {
            ToolUnit::Millimeters => v * 10.0,
            ToolUnit::Inches => v / 2.54,
        };
        let (d1, u1) = (c.next_down(), c.next_up());
        [c, d1, u1, d1.next_down(), u1.next_up()]
            .into_iter()
            .filter(|x| self.to_cm(*x) == v)
            .min_by_key(|x| format!("{x}").len())
            .unwrap_or(c)
    }

    /// The unit's file name (`millimeters` or `inches`).
    #[must_use]
    pub fn name(self) -> &'static str {
        match self {
            ToolUnit::Millimeters => "millimeters",
            ToolUnit::Inches => "inches",
        }
    }
}

/// Parametric tool geometry. Lengths in cm, angles in degrees.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolGeometry {
    /// Cutter diameter.
    pub cutter_diameter: f64,
    /// Corner radius.
    pub corner_radius: f64,
    /// Taper or tip angle (degrees).
    pub taper_angle: f64,
    /// Second length (center drill tip length; radius mill straight side).
    pub second_length: f64,
    /// Second taper angle (degrees).
    pub second_taper_angle: f64,
    /// Flute length.
    pub flute_length: f64,
    /// Shoulder length.
    pub shoulder_length: f64,
    /// Shoulder diameter.
    pub shoulder_diameter: f64,
    /// Base shaft diameter.
    pub shaft_diameter: f64,
    /// Body length (tip to holder).
    pub body_length: f64,
    /// Overall length.
    pub overall_length: f64,
    /// Number of teeth (default 1).
    pub number_of_flutes: u32,
    /// Tip diameter.
    pub tip_diameter: f64,
    /// Thread profile angle (degrees, default 60).
    pub thread_profile_angle: f64,
    /// Thread pitch.
    pub thread_pitch: f64,
    /// Upper radius (face mill and circle-segment tools).
    pub upper_radius: f64,
    /// Maximum cutter diameter (face mill).
    pub maximum_diameter: f64,
    /// Shaft sections (diameter, length) from the shoulder up.
    pub shaft_sections: Vec<(f64, f64)>,
    /// Holder sections (diameter, length) from the body length up.
    pub holder_sections: Vec<(f64, f64)>,
}

impl Default for ToolGeometry {
    fn default() -> Self {
        ToolGeometry {
            cutter_diameter: 0.6,
            corner_radius: 0.0,
            taper_angle: 0.0,
            second_length: 0.0,
            second_taper_angle: 0.0,
            flute_length: 2.0,
            shoulder_length: 2.2,
            shoulder_diameter: 0.6,
            shaft_diameter: 0.6,
            body_length: 3.0,
            overall_length: 5.0,
            number_of_flutes: 1,
            tip_diameter: 0.0,
            thread_profile_angle: 60.0,
            thread_pitch: 0.0,
            upper_radius: 0.0,
            maximum_diameter: 0.0,
            shaft_sections: Vec::new(),
            holder_sections: Vec::new(),
        }
    }
}

/// Feeds and speeds of a preset. Feeds in mm/min, spindle speed rpm.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolPreset {
    /// Preset id.
    pub id: String,
    /// Display name.
    pub name: String,
    /// Spindle speed (rpm).
    pub spindle_speed: f64,
    /// Cutting feed (mm/min).
    pub cutting_feed: f64,
    /// Plunge feed (mm/min).
    pub plunge_feed: f64,
    /// Ramp feed (mm/min).
    pub ramp_feed: f64,
    /// Lead-in feed (mm/min).
    pub entry_feed: f64,
    /// Lead-out feed (mm/min).
    pub exit_feed: f64,
    /// Coolant name.
    pub coolant: String,
    /// Stock-material names this preset suits (only names are stored).
    pub stock_materials: Vec<String>,
    extra: Map<String, Json>,
}

impl ToolPreset {
    fn from_tool(id: String, name: &str) -> Self {
        ToolPreset {
            id,
            name: name.to_string(),
            spindle_speed: 5000.0,
            cutting_feed: 1000.0,
            plunge_feed: 333.0,
            ramp_feed: 333.0,
            entry_feed: 1000.0,
            exit_feed: 1000.0,
            coolant: "flood".to_string(),
            stock_materials: Vec::new(),
            extra: Map::new(),
        }
    }
}

/// A tool.
#[derive(Clone, Debug, PartialEq)]
pub struct Tool {
    /// Unique id (`guid` in the library).
    pub guid: String,
    /// Type.
    pub tool_type: ToolType,
    /// Unit the library writes geometry in.
    pub unit: ToolUnit,
    /// Geometry (cm / degrees).
    pub geometry: ToolGeometry,
    /// Tool number.
    pub number: i32,
    /// Length offset register.
    pub length_offset: i32,
    /// Diameter offset register.
    pub diameter_offset: i32,
    /// Free description.
    pub description: String,
    /// Vendor.
    pub vendor: String,
    /// Product id.
    pub product_id: String,
    /// Post comment.
    pub comment: String,
    presets: Vec<ToolPreset>,
    extra: Map<String, Json>,
    extra_geometry: Map<String, Json>,
    extra_post: Map<String, Json>,
    extra_start_values: Map<String, Json>,
    next_preset: u32,
}

impl Tool {
    /// A new tool of `tool_type` with default geometry and one preset.
    #[must_use]
    pub fn new(guid: &str, tool_type: ToolType) -> Self {
        let mut t = Tool {
            guid: guid.to_string(),
            tool_type,
            unit: ToolUnit::Millimeters,
            geometry: ToolGeometry::default(),
            number: 1,
            length_offset: 1,
            diameter_offset: 1,
            description: String::new(),
            vendor: String::new(),
            product_id: String::new(),
            comment: String::new(),
            presets: Vec::new(),
            extra: Map::new(),
            extra_geometry: Map::new(),
            extra_post: Map::new(),
            extra_start_values: Map::new(),
            next_preset: 0,
        };
        t.add_preset();
        t
    }

    /// Presets.
    #[must_use]
    pub fn presets(&self) -> &[ToolPreset] {
        &self.presets
    }

    /// Mutable preset at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn preset_mut(&mut self, index: usize) -> CamResult<&mut ToolPreset> {
        let n = self.presets.len();
        self.presets
            .get_mut(index)
            .ok_or_else(|| CamError::bad_call(format!("preset index {index} is out of range (count {n})")))
    }

    /// Preset with that id.
    #[must_use]
    pub fn preset_by_id(&self, id: &str) -> Option<&ToolPreset> {
        self.presets.iter().find(|p| p.id == id)
    }

    /// The default preset (the first).
    #[must_use]
    pub fn default_preset(&self) -> Option<&ToolPreset> {
        self.presets.first()
    }

    /// Adds a preset at the end, initialized from the tool's values (the first preset's
    /// feeds when present).
    pub fn add_preset(&mut self) -> &mut ToolPreset {
        self.next_preset += 1;
        let id = format!("{}-preset-{}", self.guid, self.next_preset);
        let mut p = ToolPreset::from_tool(id, &format!("Preset {}", self.next_preset));
        if let Some(first) = self.presets.first() {
            p.spindle_speed = first.spindle_speed;
            p.cutting_feed = first.cutting_feed;
            p.plunge_feed = first.plunge_feed;
            p.ramp_feed = first.ramp_feed;
            p.entry_feed = first.entry_feed;
            p.exit_feed = first.exit_feed;
            p.coolant = first.coolant.clone();
        }
        self.presets.push(p);
        self.presets.last_mut().unwrap()
    }

    /// Removes the preset at `index`; a tool always keeps one preset.
    ///
    /// # Errors
    /// Code 3 for a bad index or when it is the last preset.
    pub fn remove_preset(&mut self, index: usize) -> CamResult<()> {
        if index >= self.presets.len() {
            return Err(CamError::bad_call(format!("preset index {index} is out of range")));
        }
        if self.presets.len() == 1 {
            return Err(CamError::bad_call("a tool always keeps at least one preset"));
        }
        self.presets.remove(index);
        Ok(())
    }

    /// Presets whose name matches a pattern (case-insensitive; `*` any sequence, `?` one
    /// character).
    #[must_use]
    pub fn presets_by_name(&self, pattern: &str) -> Vec<&ToolPreset> {
        self.presets
            .iter()
            .filter(|p| wildcard_match(&pattern.to_lowercase(), &p.name.to_lowercase()))
            .collect()
    }

    /// Summary text: number, geometry and description.
    #[must_use]
    pub fn summary(&self) -> String {
        let d_mm = self.geometry.cutter_diameter * 10.0;
        let mut s = format!("T{} D{}mm {}", self.number, trim_float(d_mm), self.tool_type.type_name());
        if !self.description.is_empty() {
            s.push_str(" - ");
            s.push_str(&self.description);
        }
        s
    }

    /// The tool as a library JSON object.
    #[must_use]
    pub fn to_json(&self) -> Json {
        let u = self.unit;
        let g = &self.geometry;
        let mut geometry = self.extra_geometry.clone();
        let put = |m: &mut Map<String, Json>, key: &str, v: Json| {
            m.insert(key.to_string(), v);
        };
        put(&mut geometry, "DC", json!(u.from_cm(g.cutter_diameter)));
        put(&mut geometry, "RE", json!(u.from_cm(g.corner_radius)));
        put(&mut geometry, "SIG", json!(g.taper_angle));
        put(&mut geometry, "tip-length", json!(u.from_cm(g.second_length)));
        put(&mut geometry, "TA2", json!(g.second_taper_angle));
        put(&mut geometry, "LCF", json!(u.from_cm(g.flute_length)));
        put(&mut geometry, "shoulder-length", json!(u.from_cm(g.shoulder_length)));
        put(&mut geometry, "shoulder-diameter", json!(u.from_cm(g.shoulder_diameter)));
        put(&mut geometry, "SFDM", json!(u.from_cm(g.shaft_diameter)));
        put(&mut geometry, "LB", json!(u.from_cm(g.body_length)));
        put(&mut geometry, "OAL", json!(u.from_cm(g.overall_length)));
        put(&mut geometry, "NOF", json!(g.number_of_flutes));
        put(&mut geometry, "tip-diameter", json!(u.from_cm(g.tip_diameter)));
        put(&mut geometry, "thread-profile-angle", json!(g.thread_profile_angle));
        put(&mut geometry, "TP", json!(u.from_cm(g.thread_pitch)));
        put(&mut geometry, "upper-radius", json!(u.from_cm(g.upper_radius)));
        put(&mut geometry, "maximum-diameter", json!(u.from_cm(g.maximum_diameter)));
        let sections = |s: &[(f64, f64)]| -> Json {
            Json::Array(
                s.iter()
                    .map(|(d, l)| json!({"diameter": u.from_cm(*d), "length": u.from_cm(*l)}))
                    .collect(),
            )
        };
        if !g.shaft_sections.is_empty() {
            put(&mut geometry, "shaft-sections", sections(&g.shaft_sections));
        }
        if !g.holder_sections.is_empty() {
            put(&mut geometry, "holder-sections", sections(&g.holder_sections));
        }
        let mut post = self.extra_post.clone();
        put(&mut post, "number", json!(self.number));
        put(&mut post, "length-offset", json!(self.length_offset));
        put(&mut post, "diameter-offset", json!(self.diameter_offset));
        put(&mut post, "comment", json!(self.comment));
        let presets: Vec<Json> = self
            .presets
            .iter()
            .map(|p| {
                let mut m = p.extra.clone();
                put(&mut m, "guid", json!(p.id));
                put(&mut m, "name", json!(p.name));
                put(&mut m, "n", json!(p.spindle_speed));
                put(&mut m, "v_f", json!(p.cutting_feed));
                put(&mut m, "v_f_plunge", json!(p.plunge_feed));
                put(&mut m, "v_f_ramp", json!(p.ramp_feed));
                put(&mut m, "v_f_leadIn", json!(p.entry_feed));
                put(&mut m, "v_f_leadOut", json!(p.exit_feed));
                put(&mut m, "tool-coolant", json!(p.coolant));
                if !p.stock_materials.is_empty() {
                    put(&mut m, "materials", json!(p.stock_materials));
                }
                Json::Object(m)
            })
            .collect();
        let mut root = self.extra.clone();
        put(&mut root, "guid", json!(self.guid));
        put(&mut root, "type", json!(self.tool_type.type_name()));
        put(&mut root, "unit", json!(self.unit.name()));
        put(&mut root, "description", json!(self.description));
        put(&mut root, "vendor", json!(self.vendor));
        put(&mut root, "product-id", json!(self.product_id));
        put(&mut root, "geometry", Json::Object(geometry));
        put(&mut root, "post-process", Json::Object(post));
        let mut start_values = self.extra_start_values.clone();
        put(&mut start_values, "presets", Json::Array(presets));
        put(&mut root, "start-values", Json::Object(start_values));
        Json::Object(root)
    }

    /// Reads a tool from a library JSON object. When the JSON holds several tools (a library
    /// with a `data` array) only the first is loaded.
    ///
    /// # Errors
    /// Code 3 for empty text, a JSON syntax error, JSON without a tool, or an unknown type.
    pub fn from_json_text(text: &str) -> CamResult<Tool> {
        if text.trim().is_empty() {
            return Err(CamError::bad_call("the tool JSON is empty"));
        }
        let v: Json = serde_json::from_str(text)
            .map_err(|e| CamError::bad_call(format!("the tool JSON does not parse: {e}")))?;
        let tool = match v.get("data").and_then(Json::as_array) {
            Some(arr) => arr
                .first()
                .cloned()
                .ok_or_else(|| CamError::bad_call("the JSON holds no tool"))?,
            None => v,
        };
        Tool::from_json(&tool)
    }

    /// Reads a tool from a JSON object.
    ///
    /// # Errors
    /// Code 3 when the object is not a tool (no `type`) or the type is unknown.
    pub fn from_json(v: &Json) -> CamResult<Tool> {
        let obj = v
            .as_object()
            .ok_or_else(|| CamError::bad_call("the JSON holds no tool"))?;
        let ty_name = obj
            .get("type")
            .and_then(Json::as_str)
            .ok_or_else(|| CamError::bad_call("the JSON holds no tool"))?;
        let tool_type = ToolType::from_type_name(ty_name)
            .ok_or_else(|| CamError::bad_call(format!("unknown tool type '{ty_name}'")))?;
        let unit = match obj.get("unit").and_then(Json::as_str) {
            Some("inches") => ToolUnit::Inches,
            _ => ToolUnit::Millimeters,
        };
        let mut extra = obj.clone();
        let take_str = |m: &mut Map<String, Json>, key: &str| -> String {
            m.remove(key)
                .and_then(|v| v.as_str().map(str::to_string))
                .unwrap_or_default()
        };
        let guid = take_str(&mut extra, "guid");
        extra.remove("type");
        extra.remove("unit");
        let description = take_str(&mut extra, "description");
        let vendor = take_str(&mut extra, "vendor");
        let product_id = take_str(&mut extra, "product-id");
        let mut geometry_map = match extra.remove("geometry") {
            Some(Json::Object(m)) => m,
            _ => Map::new(),
        };
        let d = ToolGeometry::default();
        let num = |m: &mut Map<String, Json>, key: &str, default: f64, length: bool| -> f64 {
            m.remove(key)
                .and_then(|v| v.as_f64())
                .map_or(default, |v| if length { unit.to_cm(v) } else { v })
        };
        let sections = |m: &mut Map<String, Json>, key: &str| -> Vec<(f64, f64)> {
            m.remove(key)
                .and_then(|v| v.as_array().cloned())
                .unwrap_or_default()
                .iter()
                .filter_map(|s| {
                    Some((
                        unit.to_cm(s.get("diameter")?.as_f64()?),
                        unit.to_cm(s.get("length")?.as_f64()?),
                    ))
                })
                .collect()
        };
        let geometry = ToolGeometry {
            cutter_diameter: num(&mut geometry_map, "DC", d.cutter_diameter, true),
            corner_radius: num(&mut geometry_map, "RE", d.corner_radius, true),
            taper_angle: num(&mut geometry_map, "SIG", d.taper_angle, false),
            second_length: num(&mut geometry_map, "tip-length", d.second_length, true),
            second_taper_angle: num(&mut geometry_map, "TA2", d.second_taper_angle, false),
            flute_length: num(&mut geometry_map, "LCF", d.flute_length, true),
            shoulder_length: num(&mut geometry_map, "shoulder-length", d.shoulder_length, true),
            shoulder_diameter: num(&mut geometry_map, "shoulder-diameter", d.shoulder_diameter, true),
            shaft_diameter: num(&mut geometry_map, "SFDM", d.shaft_diameter, true),
            body_length: num(&mut geometry_map, "LB", d.body_length, true),
            overall_length: num(&mut geometry_map, "OAL", d.overall_length, true),
            number_of_flutes: num(&mut geometry_map, "NOF", 1.0, false) as u32,
            tip_diameter: num(&mut geometry_map, "tip-diameter", d.tip_diameter, true),
            thread_profile_angle: num(&mut geometry_map, "thread-profile-angle", 60.0, false),
            thread_pitch: num(&mut geometry_map, "TP", d.thread_pitch, true),
            upper_radius: num(&mut geometry_map, "upper-radius", d.upper_radius, true),
            maximum_diameter: num(&mut geometry_map, "maximum-diameter", d.maximum_diameter, true),
            shaft_sections: sections(&mut geometry_map, "shaft-sections"),
            holder_sections: sections(&mut geometry_map, "holder-sections"),
        };
        let mut post = match extra.remove("post-process") {
            Some(Json::Object(m)) => m,
            _ => Map::new(),
        };
        let int = |m: &mut Map<String, Json>, key: &str, default: i32| -> i32 {
            m.remove(key)
                .and_then(|v| v.as_i64())
                .map_or(default, |v| v as i32)
        };
        let number = int(&mut post, "number", 1);
        let length_offset = int(&mut post, "length-offset", number);
        let diameter_offset = int(&mut post, "diameter-offset", number);
        let comment = take_str(&mut post, "comment");
        let mut presets = Vec::new();
        let mut extra_start_values = Map::new();
        if let Some(Json::Object(mut sv)) = extra.remove("start-values") {
            if let Some(Json::Array(list)) = sv.remove("presets") {
                for p in list {
                    let Json::Object(mut m) = p else { continue };
                    let mut f = |key: &str, default: f64| -> f64 {
                        m.remove(key).and_then(|v| v.as_f64()).unwrap_or(default)
                    };
                    let spindle_speed = f("n", 0.0);
                    let cutting_feed = f("v_f", 0.0);
                    let plunge_feed = f("v_f_plunge", 0.0);
                    let ramp_feed = f("v_f_ramp", 0.0);
                    let entry_feed = f("v_f_leadIn", cutting_feed);
                    let exit_feed = f("v_f_leadOut", cutting_feed);
                    let id = take_str(&mut m, "guid");
                    let name = take_str(&mut m, "name");
                    let coolant = take_str(&mut m, "tool-coolant");
                    let stock_materials = m
                        .remove("materials")
                        .and_then(|v| v.as_array().cloned())
                        .unwrap_or_default()
                        .iter()
                        .filter_map(|v| v.as_str().map(str::to_string))
                        .collect();
                    presets.push(ToolPreset {
                        id,
                        name,
                        spindle_speed,
                        cutting_feed,
                        plunge_feed,
                        ramp_feed,
                        entry_feed,
                        exit_feed,
                        coolant,
                        stock_materials,
                        extra: m,
                    });
                }
            }
            extra_start_values = sv;
        }
        Ok(Tool {
            guid,
            tool_type,
            unit,
            geometry,
            number,
            length_offset,
            diameter_offset,
            description,
            vendor,
            product_id,
            comment,
            next_preset: presets.len() as u32,
            presets,
            extra,
            extra_geometry: geometry_map,
            extra_post: post,
            extra_start_values,
        })
    }
}

fn trim_float(v: f64) -> String {
    let s = format!("{v:.4}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// Case-sensitive wildcard match (`*` any sequence, `?` one character).
fn wildcard_match(pattern: &str, text: &str) -> bool {
    let p: Vec<char> = pattern.chars().collect();
    let t: Vec<char> = text.chars().collect();
    let (mut pi, mut ti) = (0usize, 0usize);
    let (mut star, mut mark) = (None, 0usize);
    while ti < t.len() {
        if pi < p.len() && (p[pi] == '?' || p[pi] == t[ti]) {
            pi += 1;
            ti += 1;
        } else if pi < p.len() && p[pi] == '*' {
            star = Some(pi);
            mark = ti;
            pi += 1;
        } else if let Some(s) = star {
            pi = s + 1;
            mark += 1;
            ti = mark;
        } else {
            return false;
        }
    }
    while pi < p.len() && p[pi] == '*' {
        pi += 1;
    }
    pi == p.len()
}

/// A tool library.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToolLibrary {
    tools: Vec<Tool>,
    /// Location the library was loaded from (needed for `update_tool`).
    pub url: Option<String>,
}

impl ToolLibrary {
    /// An empty library.
    #[must_use]
    pub fn create_empty() -> Self {
        ToolLibrary::default()
    }

    /// Reads a library (`{"data": [tool, ...]}`).
    ///
    /// # Errors
    /// Code 3 for invalid JSON or an invalid tool.
    pub fn from_json_text(text: &str) -> CamResult<Self> {
        let v: Json = serde_json::from_str(text)
            .map_err(|e| CamError::bad_call(format!("the library JSON does not parse: {e}")))?;
        let data = v
            .get("data")
            .and_then(Json::as_array)
            .ok_or_else(|| CamError::bad_call("the library JSON has no tool list"))?;
        let tools = data.iter().map(Tool::from_json).collect::<CamResult<Vec<_>>>()?;
        Ok(ToolLibrary { tools, url: None })
    }

    /// The library as JSON text.
    #[must_use]
    pub fn to_json_text(&self) -> String {
        let data: Vec<Json> = self.tools.iter().map(Tool::to_json).collect();
        serde_json::to_string_pretty(&json!({ "data": data, "version": 2 }))
            .unwrap_or_default()
    }

    /// Number of tools.
    #[must_use]
    pub fn count(&self) -> usize {
        self.tools.len()
    }

    /// Tool at `index`.
    ///
    /// # Errors
    /// Code 3 for an index out of range.
    pub fn item(&self, index: usize) -> CamResult<&Tool> {
        self.tools
            .get(index)
            .ok_or_else(|| CamError::bad_call(format!("tool index {index} is out of range")))
    }

    /// All tools.
    #[must_use]
    pub fn tools(&self) -> &[Tool] {
        &self.tools
    }

    /// Appends a tool; true.
    pub fn add(&mut self, tool: Tool) -> bool {
        self.tools.push(tool);
        true
    }

    /// Removes the tool at `index`; false when out of range.
    pub fn remove(&mut self, index: usize) -> bool {
        if index < self.tools.len() {
            self.tools.remove(index);
            true
        } else {
            false
        }
    }

    /// Tool with that guid.
    #[must_use]
    pub fn tool_by_guid(&self, guid: &str) -> Option<&Tool> {
        self.tools.iter().find(|t| t.guid == guid)
    }

    /// Replaces the tool with the same guid.
    ///
    /// # Errors
    /// Code 3 when the library was not loaded from a location or the tool is absent.
    pub fn update_tool(&mut self, tool: Tool) -> CamResult<()> {
        if self.url.is_none() {
            return Err(CamError::bad_call(
                "the library was not loaded from a location and cannot be updated",
            ));
        }
        let slot = self
            .tools
            .iter_mut()
            .find(|t| t.guid == tool.guid)
            .ok_or_else(|| CamError::bad_call("the tool is not in this library"))?;
        *slot = tool;
        Ok(())
    }

    /// Query: tools whose numeric criteria lie within bounds. A criterion key ending in
    /// `.min` or `.max` bounds the named quantity (`diameter`, `number`, `flutes`); a key
    /// without suffix must match exactly; `type` matches the type name. Returns matching
    /// indices.
    #[must_use]
    pub fn query(&self, vendor: &str, criteria: &[(&str, Json)]) -> Vec<usize> {
        self.tools
            .iter()
            .enumerate()
            .filter(|(_, t)| vendor.is_empty() || t.vendor.eq_ignore_ascii_case(vendor))
            .filter(|(_, t)| {
                criteria.iter().all(|(key, val)| {
                    let (base, bound) = match key.rsplit_once('.') {
                        Some((b, "min")) => (b, Some(true)),
                        Some((b, "max")) => (b, Some(false)),
                        _ => (*key, None),
                    };
                    if base == "type" {
                        return val.as_str() == Some(t.tool_type.type_name());
                    }
                    let actual = match base {
                        "diameter" => t.geometry.cutter_diameter,
                        "number" => f64::from(t.number),
                        "flutes" => f64::from(t.geometry.number_of_flutes),
                        "fluteLength" => t.geometry.flute_length,
                        _ => return false,
                    };
                    let Some(v) = val.as_f64() else { return false };
                    match bound {
                        Some(true) => actual >= v,
                        Some(false) => actual <= v,
                        None => actual == v,
                    }
                })
            })
            .map(|(i, _)| i)
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;

    #[test]
    fn type_numbering() {
        assert_eq!(ToolType::ALL.len(), 49);
        for (i, t) in ToolType::ALL.iter().enumerate() {
            assert_eq!(t.value() as usize, i);
        }
        assert!(ToolType::Probe.is_probe());
        assert!(ToolType::TurningBoring.is_turning());
        assert_eq!(ToolType::from_type_name("ball end mill"), Some(ToolType::BallEndMill));
    }

    #[test]
    fn json_round_trip_is_lossless() {
        let mut t = Tool::new("t1", ToolType::BullNoseEndMill);
        t.geometry.cutter_diameter = 1.0;
        t.geometry.corner_radius = 0.1;
        t.geometry.shaft_sections = vec![(1.2, 2.0)];
        t.number = 7;
        t.description = "bull".into();
        t.add_preset().name = "Aluminium".into();
        let back = Tool::from_json(&t.to_json()).unwrap();
        assert_eq!(back.to_json(), t.to_json());
        assert_eq!(back.geometry, t.geometry);
        assert_eq!(t.to_json()["geometry"]["SFDM"], 6.0);
        assert_eq!(back.number, 7);
        assert_eq!(back.presets().len(), 2);
        assert!((back.geometry.cutter_diameter - 1.0).abs() < 1e-12);
    }

    #[test]
    fn unknown_keys_survive() {
        let text = r#"{"type":"flat end mill","unit":"inches","guid":"g","geometry":{"DC":0.25,"custom":5},
            "holder":{"x":1},"post-process":{"number":3,"live":true},
            "start-values":{"presets":[{"guid":"p","name":"n","n":1000,"v_f":50,"x":1}]}}"#;
        let t = Tool::from_json_text(text).unwrap();
        assert!((t.geometry.cutter_diameter - 0.635).abs() < 1e-12);
        let out = t.to_json();
        assert_eq!(out["holder"]["x"], 1);
        assert_eq!(out["geometry"]["custom"], 5);
        assert_eq!(out["post-process"]["live"], true);
        assert_eq!(out["start-values"]["presets"][0]["x"], 1);
        assert_eq!(out["geometry"]["DC"], 0.25);
    }

    #[test]
    fn json_errors() {
        assert_eq!(Tool::from_json_text("").unwrap_err().code, ErrorCode::BadApiCall);
        assert!(Tool::from_json_text("{").is_err());
        assert!(Tool::from_json_text("{}").is_err());
        assert!(Tool::from_json_text(r#"{"type":"spork"}"#).is_err());
        let two = r#"{"data":[{"type":"drill","guid":"a"},{"type":"reamer","guid":"b"}]}"#;
        assert_eq!(Tool::from_json_text(two).unwrap().guid, "a");
    }

    #[test]
    fn presets() {
        let mut t = Tool::new("t", ToolType::FlatEndMill);
        assert_eq!(t.remove_preset(0).unwrap_err().code, ErrorCode::BadApiCall);
        t.add_preset().name = "Steel roughing".into();
        t.add_preset().name = "Steel finishing".into();
        assert_eq!(t.presets_by_name("STEEL*").len(), 2);
        assert_eq!(t.presets_by_name("steel ?inishing").len(), 1);
        t.remove_preset(0).unwrap();
        assert_eq!(t.presets().len(), 2);
    }

    #[test]
    fn library_round_trip_and_query() {
        let mut lib = ToolLibrary::create_empty();
        let mut a = Tool::new("a", ToolType::FlatEndMill);
        a.geometry.cutter_diameter = 0.6;
        let mut b = Tool::new("b", ToolType::Drill);
        b.geometry.cutter_diameter = 0.8;
        b.number = 2;
        lib.add(a);
        lib.add(b);
        let back = ToolLibrary::from_json_text(&lib.to_json_text()).unwrap();
        assert_eq!(back.count(), 2);
        assert_eq!(back.query("", &[("diameter.min", json!(0.7))]), vec![1]);
        assert_eq!(back.query("", &[("type", json!("flat end mill"))]), vec![0]);
        let mut lib2 = back.clone();
        assert!(lib2.update_tool(Tool::new("a", ToolType::Reamer)).is_err());
        lib2.url = Some("file:lib.json".into());
        lib2.update_tool(Tool::new("a", ToolType::Reamer)).unwrap();
        assert_eq!(lib2.item(0).unwrap().tool_type, ToolType::Reamer);
        assert!(lib2.item(9).is_err());
    }
}
