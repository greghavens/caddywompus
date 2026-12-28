//! Tools, tool presets and tool libraries.
//!
//! A [`Tool`] holds its type, geometry (cm and degrees as noted per field), post-processing
//! numbers and presets (feeds and speeds). Tool libraries are JSON documents; a round trip
//! through [`Tool::to_json`] and [`Tool::from_json`] is lossless, keys this crate does not model
//! are carried along untouched. Libraries are written as version 36; a tool's unit must be
//! exactly `millimeters` or `inches`.

pub mod project_import;
use serde_json::{Map, Value as Json, json};

use crate::error::{CamError, CamResult};

macro_rules! tool_types {
    ($( $variant:ident = $v:expr, $name:literal ;)+) => {
        /// Tool type, numbered as the NC/post tool types.
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        #[derive(serde::Serialize, serde::Deserialize)]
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
    WaterJet = 29, "waterjet";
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

    /// True for the tools that spin about their own axis: every mill (including thread mills,
    /// form mills and the circle-segment and corner-chamfer cutters) and every hole tool
    /// (drills, taps, reamer, boring bar, counter bore and counter sink).
    #[must_use]
    pub fn is_spinning(self) -> bool {
        matches!(self.value(), 1..=20 | 33 | 38 | 42..=46)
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
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
pub enum ToolUnit {
    /// Millimetres.
    Millimeters,
    /// Inches.
    Inches,
}

impl ToolUnit {
    /// A file length in this unit, in cm.
    pub(crate) fn to_cm(self, v: f64) -> f64 {
        match self {
            ToolUnit::Millimeters => v / 10.0,
            ToolUnit::Inches => v * 2.54,
        }
    }

    /// A length in cm, in this unit. Of the doubles next to the plain product, the one with the
    /// shortest decimal form that maps back to `v` exactly is chosen, so a value read from a file
    /// is written back unchanged and a value set in cm is written without float noise.
    pub(crate) fn to_file(self, v: f64) -> f64 {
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
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
pub struct ToolGeometry {
    /// Cutter diameter.
    pub cutter_diameter: f64,
    /// Corner radius.
    pub corner_radius: f64,
    /// Taper angle (degrees): the side taper, chamfer or dovetail angle (`TA`), or the
    /// point angle of point tools (`SIG`).
    pub taper_angle: f64,
    /// Second length (center drill tip length; radius mill straight side).
    pub second_length: f64,
    /// Second taper angle (degrees): the body taper of a center drill (`TA`).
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
    /// Number of flutes.
    pub number_of_flutes: u32,
    /// Tip diameter.
    pub tip_diameter: f64,
    /// Thread profile angle (degrees, default 60).
    pub thread_profile_angle: f64,
    /// Thread pitch.
    pub thread_pitch: f64,
    /// Upper radius (face mill and circle-segment tools).
    pub upper_radius: f64,
    /// Maximum cutter diameter (`DCX`, face mills only).
    pub maximum_diameter: f64,
    /// Shaft segments, from the cutting end up.
    pub shaft_sections: Vec<Segment>,
    /// Holder segments, from the tool end up.
    pub holder_sections: Vec<Segment>,
}

/// One shaft or holder segment: its own height and its lower and upper diameters (cm).
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, Default, PartialEq)]
pub struct Segment {
    /// Height of this segment.
    pub height: f64,
    /// Diameter at the lower end.
    pub lower_diameter: f64,
    /// Diameter at the upper end.
    pub upper_diameter: f64,
}

impl ToolType {
    /// Point tools whose tip angle is stored as `SIG` (drills, spot and center drills,
    /// counter sinks, taps, and thread mills, which carry neither key).
    #[must_use]
    pub fn angle_is_point_angle(self) -> bool {
        matches!(
            self,
            ToolType::Drill
                | ToolType::SpotDrill
                | ToolType::CenterDrill
                | ToolType::CounterSink
                | ToolType::TapRightHand
                | ToolType::TapLeftHand
                | ToolType::ThreadMill
        )
    }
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
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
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
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, PartialEq)]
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
    extra_shaft: Map<String, Json>,
    extra_holder: Map<String, Json>,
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
            extra_shaft: Map::new(),
            extra_holder: Map::new(),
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
        self.presets.get_mut(index).ok_or_else(|| {
            CamError::bad_call(format!("preset index {index} is out of range (count {n})"))
        })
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
        let id = loop {
            self.next_preset = self.next_preset.wrapping_add(1);
            let id = format!("{}-preset-{}", self.guid, self.next_preset);
            if self.preset_by_id(&id).is_none() {
                break id;
            }
        };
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
            return Err(CamError::bad_call(format!(
                "preset index {index} is out of range"
            )));
        }
        if self.presets.len() == 1 {
            return Err(CamError::bad_call(
                "a tool always keeps at least one preset",
            ));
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
        let mut s = format!(
            "T{} D{}mm {}",
            self.number,
            trim_float(d_mm),
            self.tool_type.type_name()
        );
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
        put(&mut geometry, "DC", json!(u.to_file(g.cutter_diameter)));
        put(&mut geometry, "RE", json!(u.to_file(g.corner_radius)));
        if self.tool_type == ToolType::CenterDrill {
            put(&mut geometry, "SIG", json!(g.taper_angle));
            put(&mut geometry, "TA", json!(g.second_taper_angle));
        } else if self.tool_type == ToolType::ThreadMill {
        } else if self.tool_type.angle_is_point_angle() {
            put(&mut geometry, "SIG", json!(g.taper_angle));
        } else {
            put(&mut geometry, "TA", json!(g.taper_angle));
        }
        put(
            &mut geometry,
            "tip-length",
            json!(u.to_file(g.second_length)),
        );
        put(&mut geometry, "LCF", json!(u.to_file(g.flute_length)));
        put(
            &mut geometry,
            "shoulder-length",
            json!(u.to_file(g.shoulder_length)),
        );
        put(
            &mut geometry,
            "shoulder-diameter",
            json!(u.to_file(g.shoulder_diameter)),
        );
        put(&mut geometry, "SFDM", json!(u.to_file(g.shaft_diameter)));
        put(&mut geometry, "LB", json!(u.to_file(g.body_length)));
        put(&mut geometry, "OAL", json!(u.to_file(g.overall_length)));
        put(&mut geometry, "NOF", json!(g.number_of_flutes));
        put(
            &mut geometry,
            "tip-diameter",
            json!(u.to_file(g.tip_diameter)),
        );
        put(
            &mut geometry,
            "thread-profile-angle",
            json!(g.thread_profile_angle),
        );
        put(&mut geometry, "TP", json!(u.to_file(g.thread_pitch)));
        put(
            &mut geometry,
            "upper-radius",
            json!(u.to_file(g.upper_radius)),
        );
        if self.tool_type == ToolType::FaceMill {
            put(&mut geometry, "DCX", json!(u.to_file(g.maximum_diameter)));
        }
        let segments = |s: &[Segment]| -> Json {
            Json::Array(
                s.iter()
                    .map(|x| {
                        json!({
                            "height": u.to_file(x.height),
                            "lower-diameter": u.to_file(x.lower_diameter),
                            "upper-diameter": u.to_file(x.upper_diameter),
                        })
                    })
                    .collect(),
            )
        };
        let mut shaft = self.extra_shaft.clone();
        if !g.shaft_sections.is_empty() || !shaft.is_empty() {
            put(&mut shaft, "type", json!("shaft"));
            put(&mut shaft, "segments", segments(&g.shaft_sections));
        }
        let mut holder = self.extra_holder.clone();
        if !g.holder_sections.is_empty() || !holder.is_empty() {
            let gauge: f64 = g.holder_sections.iter().map(|x| x.height).sum();
            put(&mut holder, "segments", segments(&g.holder_sections));
            put(&mut holder, "gaugeLength", json!(u.to_file(gauge)));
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
        if !shaft.is_empty() {
            put(&mut root, "shaft", Json::Object(shaft));
        }
        if !holder.is_empty() {
            put(&mut root, "holder", Json::Object(holder));
        }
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
            Some("millimeters") => ToolUnit::Millimeters,
            _ => {
                return Err(CamError::bad_call(
                    "the tool unit must be millimeters or inches",
                ));
            }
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
        let num = |m: &mut Map<String, Json>, key: &str, default: f64, length: bool| -> f64 {
            m.remove(key)
                .and_then(|v| v.as_f64())
                .map_or(default, |v| if length { unit.to_cm(v) } else { v })
        };
        let segments = |m: &mut Map<String, Json>| -> Vec<Segment> {
            let len =
                |s: &Json, k: &str| unit.to_cm(s.get(k).and_then(Json::as_f64).unwrap_or(0.0));
            m.remove("segments")
                .and_then(|v| v.as_array().cloned())
                .unwrap_or_default()
                .iter()
                .map(|s| Segment {
                    height: len(s, "height"),
                    lower_diameter: len(s, "lower-diameter"),
                    upper_diameter: len(s, "upper-diameter"),
                })
                .collect()
        };
        let mut extra_shaft = match extra.remove("shaft") {
            Some(Json::Object(m)) => m,
            _ => Map::new(),
        };
        let shaft_sections = segments(&mut extra_shaft);
        extra_shaft.remove("type");
        let mut extra_holder = match extra.remove("holder") {
            Some(Json::Object(m)) => m,
            _ => Map::new(),
        };
        let holder_sections = segments(&mut extra_holder);
        extra_holder.remove("gaugeLength");
        let sig = num(&mut geometry_map, "SIG", 0.0, false);
        let ta = num(&mut geometry_map, "TA", 0.0, false);
        let (taper_angle, second_taper_angle) = if tool_type == ToolType::CenterDrill {
            (sig, ta)
        } else if tool_type.angle_is_point_angle() {
            (sig, 0.0)
        } else {
            (ta, 0.0)
        };
        let geometry = ToolGeometry {
            cutter_diameter: num(&mut geometry_map, "DC", 0.0, true),
            corner_radius: num(&mut geometry_map, "RE", 0.0, true),
            taper_angle,
            second_length: num(&mut geometry_map, "tip-length", 0.0, true),
            second_taper_angle,
            flute_length: num(&mut geometry_map, "LCF", 0.0, true),
            shoulder_length: num(&mut geometry_map, "shoulder-length", 0.0, true),
            shoulder_diameter: num(&mut geometry_map, "shoulder-diameter", 0.0, true),
            shaft_diameter: num(&mut geometry_map, "SFDM", 0.0, true),
            body_length: num(&mut geometry_map, "LB", 0.0, true),
            overall_length: num(&mut geometry_map, "OAL", 0.0, true),
            number_of_flutes: num(&mut geometry_map, "NOF", 0.0, false) as u32,
            tip_diameter: num(&mut geometry_map, "tip-diameter", 0.0, true),
            thread_profile_angle: num(&mut geometry_map, "thread-profile-angle", 0.0, false),
            thread_pitch: num(&mut geometry_map, "TP", 0.0, true),
            upper_radius: num(&mut geometry_map, "upper-radius", 0.0, true),
            maximum_diameter: if tool_type == ToolType::FaceMill {
                num(&mut geometry_map, "DCX", 0.0, true)
            } else {
                0.0
            },
            shaft_sections,
            holder_sections,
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
        let number = int(&mut post, "number", 0);
        let length_offset = int(&mut post, "length-offset", 0);
        let diameter_offset = int(&mut post, "diameter-offset", 0);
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
            extra_shaft,
            extra_holder,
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
#[derive(serde::Serialize, serde::Deserialize, Clone, Debug, Default, PartialEq)]
pub struct ToolLibrary {
    tools: Vec<Tool>,
    /// Location the library was loaded from (needed for `update_tool`).
    pub url: Option<String>,
}

/// Library format version written.
pub const LIBRARY_VERSION: u32 = 36;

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
        let tools = data
            .iter()
            .map(Tool::from_json)
            .collect::<CamResult<Vec<_>>>()?;
        Ok(ToolLibrary { tools, url: None })
    }

    /// The library as JSON text.
    #[must_use]
    pub fn to_json_text(&self) -> String {
        let data: Vec<Json> = self.tools.iter().map(Tool::to_json).collect();
        serde_json::to_string_pretty(&json!({ "data": data, "version": LIBRARY_VERSION }))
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

    pub(crate) fn replace_matching(&mut self, tool: Tool) -> CamResult<()> {
        let slot = self
            .tools
            .iter_mut()
            .find(|t| t.guid == tool.guid && !tool.guid.is_empty())
            .ok_or_else(|| CamError::bad_call("the tool is not in this library"))?;
        *slot = tool;
        Ok(())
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
        self.replace_matching(tool)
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

    #[test]
    fn spinning_types_are_mills_and_hole_tools() {
        let spinning: Vec<i32> = (0..=48)
            .filter_map(ToolType::from_value)
            .filter(|t| t.is_spinning())
            .map(ToolType::value)
            .collect();
        let mut want: Vec<i32> = (1..=20).collect();
        want.extend([33, 38, 42, 43, 44, 45, 46]);
        assert_eq!(spinning, want);
        assert!(!ToolType::TurningGeneral.is_spinning());
        assert!(!ToolType::Probe.is_spinning());
        assert!(!ToolType::Holder.is_spinning());
    }
    use crate::error::ErrorCode;

    #[test]
    fn type_numbering() {
        assert_eq!(ToolType::ALL.len(), 49);
        for (i, t) in ToolType::ALL.iter().enumerate() {
            assert_eq!(t.value() as usize, i);
        }
        assert!(ToolType::Probe.is_probe());
        assert!(ToolType::TurningBoring.is_turning());
        assert_eq!(
            ToolType::from_type_name("ball end mill"),
            Some(ToolType::BallEndMill)
        );
    }

    #[test]
    fn json_round_trip_is_lossless() {
        let mut t = Tool::new("t1", ToolType::BullNoseEndMill);
        t.geometry.cutter_diameter = 1.0;
        t.geometry.corner_radius = 0.1;
        t.geometry.shaft_sections = vec![Segment {
            height: 2.0,
            lower_diameter: 1.2,
            upper_diameter: 1.2,
        }];
        t.geometry.holder_sections = vec![
            Segment {
                height: 1.0,
                lower_diameter: 2.0,
                upper_diameter: 3.0,
            },
            Segment {
                height: 4.0,
                lower_diameter: 3.0,
                upper_diameter: 3.0,
            },
        ];
        t.number = 7;
        t.description = "bull".into();
        t.add_preset().name = "Aluminium".into();
        let back = Tool::from_json(&t.to_json()).unwrap();
        assert_eq!(back.to_json(), t.to_json());
        assert_eq!(back.geometry, t.geometry);
        assert_eq!(t.to_json()["geometry"]["SFDM"], 6.0);
        assert_eq!(t.to_json()["holder"]["gaugeLength"], 50.0);
        assert_eq!(t.to_json()["shaft"]["type"], "shaft");
        assert_eq!(t.to_json()["shaft"]["segments"][0]["height"], 20.0);
        assert_eq!(back.number, 7);
        assert_eq!(back.presets().len(), 2);
        assert!((back.geometry.cutter_diameter - 1.0).abs() < 1e-12);
    }

    #[test]
    fn unknown_keys_survive() {
        let text = r#"{"type":"flat end mill","unit":"inches","guid":"g","geometry":{"DC":0.25,"custom":5},
            "holder":{"x":1,"gaugeLength":0},"post-process":{"number":3,"live":true},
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
    fn angles_defaults_and_units() {
        let drill = Tool::from_json_text(
            r#"{"type":"drill","unit":"millimeters","geometry":{"SIG":118,"TA":5}}"#,
        )
        .unwrap();
        assert_eq!(drill.geometry.taper_angle, 118.0);
        let center = Tool::from_json_text(
            r#"{"type":"center drill","unit":"millimeters","geometry":{"SIG":118,"TA":60}}"#,
        )
        .unwrap();
        assert_eq!(
            (
                center.geometry.taper_angle,
                center.geometry.second_taper_angle
            ),
            (118.0, 60.0)
        );
        let chamfer = Tool::from_json_text(
            r#"{"type":"chamfer mill","unit":"millimeters","geometry":{"SIG":118,"TA":45}}"#,
        )
        .unwrap();
        assert_eq!(chamfer.geometry.taper_angle, 45.0);
        assert_eq!(chamfer.to_json()["geometry"]["TA"], 45.0);
        assert!(chamfer.to_json()["geometry"].get("SIG").is_none());
        let face = Tool::from_json_text(
            r#"{"type":"face mill","unit":"millimeters","geometry":{"DC":50,"DCX":63}}"#,
        )
        .unwrap();
        assert!((face.geometry.maximum_diameter - 6.3).abs() < 1e-12);
        let flat = Tool::from_json_text(
            r#"{"type":"flat end mill","unit":"millimeters","geometry":{"DCX":63}}"#,
        )
        .unwrap();
        assert_eq!(flat.geometry.maximum_diameter, 0.0);
        // Missing values read as 0, offsets do not fall back to the number.
        let bare = Tool::from_json_text(
            r#"{"type":"flat end mill","unit":"inches","post-process":{"number":5}}"#,
        )
        .unwrap();
        assert_eq!(bare.geometry.number_of_flutes, 0);
        assert_eq!(bare.geometry.thread_profile_angle, 0.0);
        assert_eq!(
            (bare.number, bare.length_offset, bare.diameter_offset),
            (5, 0, 0)
        );
        assert!(Tool::from_json_text(r#"{"type":"drill","unit":"Millimeters"}"#).is_err());
        assert!(Tool::from_json_text(r#"{"type":"drill"}"#).is_err());
        let lib =
            ToolLibrary::from_json_text(&format!("{{\"data\":[{}]}}", drill.to_json())).unwrap();
        let v: Json = serde_json::from_str(&lib.to_json_text()).unwrap();
        assert_eq!(v["version"], 36);
    }

    #[test]
    fn json_errors() {
        assert_eq!(
            Tool::from_json_text("").unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert!(Tool::from_json_text("{").is_err());
        assert!(Tool::from_json_text("{}").is_err());
        assert!(Tool::from_json_text(r#"{"type":"spork"}"#).is_err());
        let two = r#"{"data":[{"type":"drill","guid":"a","unit":"millimeters"},{"type":"reamer","guid":"b","unit":"millimeters"}]}"#;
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
