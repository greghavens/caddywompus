//! Tool records of the Compact NCI stream.
//!
//! A tool is written as: the optional extension records (0x411-0x417), the kind tag and its
//! block, the 0x9c-byte core, the shaft and holder section pairs, the turning block (turning
//! types only), the tool-block record with its frames and strings, the tool string
//! parameters, then the optional faceted holder and tool-block geometry.
//!
//! The reader starts a tool at a kind tag, applies extension records that came before it,
//! consumes the tail records (0x418, 0x419 and wide string parameters) and ends the tool at
//! the first other tag, which is then read as an ordinary record.

use std::io;

use super::{Cursor, NciError, NciWriter};

/// Tool record tags.
pub mod tag {
    /// Legacy tool with float geometry and no type.
    pub const LEGACY_F32: u32 = 0x15;
    /// Legacy tool with a type and float geometry.
    pub const LEGACY_F32_TYPED: u32 = 0x16;
    /// Legacy tool with double geometry.
    pub const LEGACY_F64: u32 = 0x17;
    /// Legacy tool with a boring-bar orientation.
    pub const LEGACY_F64_ORIENTATION: u32 = 0x19;
    /// Legacy tool with a thread pitch.
    pub const LEGACY_F64_PITCH: u32 = 0x1a;
    /// Legacy tool with shaft sections.
    pub const LEGACY_F64_SHAFT: u32 = 0x1b;
    /// Legacy tool followed by the short turning block and the tail records.
    pub const LEGACY_FULL: u32 = 0x406;
    /// Plain tool (no kind block).
    pub const PLAIN: u32 = 0x409;
    /// Tool with the 0x68 kind block.
    pub const EXTENDED: u32 = 0x40b;
    /// Turning tool with the 0x68 kind block.
    pub const TURNING: u32 = 0x40e;
    /// Depositing tool.
    pub const DEPOSITING: u32 = 0x40f;
    /// Jet tool.
    pub const JET: u32 = 0x410;
    /// Holder and assembly gauge lengths.
    pub const EXT_GAUGE: u32 = 0x411;
    /// Second taper angle and tip length.
    pub const EXT_SECOND_TAPER: u32 = 0x412;
    /// Teeth and thread profile angle.
    pub const EXT_THREAD: u32 = 0x413;
    /// Profile radii.
    pub const EXT_PROFILE: u32 = 0x414;
    /// Shoulder diameter.
    pub const EXT_SHOULDER: u32 = 0x415;
    /// Maximum cutter diameter.
    pub const EXT_MAX_DIAMETER: u32 = 0x416;
    /// Chamfer width and angle.
    pub const EXT_CHAMFER: u32 = 0x417;
    /// Tool-block data.
    pub const TOOL_BLOCK: u32 = 0x418;
    /// Faceted geometry header.
    pub const GEOMETRY: u32 = 0x419;
    /// Faceted geometry payload.
    pub const GEOMETRY_DATA: u32 = 0x41a;
    /// Faceted geometry end.
    pub const GEOMETRY_END: u32 = 0x41b;
}

/// True for tags that start a tool.
#[must_use]
pub fn is_tool_tag(t: u32) -> bool {
    matches!(
        t,
        tag::LEGACY_F32
            | tag::LEGACY_F32_TYPED
            | tag::LEGACY_F64
            | tag::LEGACY_F64_ORIENTATION
            | tag::LEGACY_F64_PITCH
            | tag::LEGACY_F64_SHAFT
            | tag::LEGACY_FULL
            | tag::PLAIN
            | tag::EXTENDED
            | tag::TURNING
            | tag::DEPOSITING
            | tag::JET
    )
}

/// True for the extension tags (0x411-0x417).
#[must_use]
pub fn is_extension_tag(t: u32) -> bool {
    (tag::EXT_GAUGE..=tag::EXT_CHAMFER).contains(&t)
}

/// Prefix of the tool string parameter names.
pub const STRING_PREFIX: &str =
    "http://www.cimco-software.com/namespace/nc/format/compact-nci/parameter/";

/// Names of the frames a tool can carry, by id.
pub const FRAME_NAMES: [&str; 16] = [
    "INSERT_REFERENCE",
    "INSERT_COMPENSATION",
    "INSERT_CENTER",
    "TIP",
    "REFERENCE_TIP",
    "TIP_CENTER",
    "REFERENCE_TIP_CENTER",
    "HOLDER_REFERENCE",
    "HOLDER_ATTACH_FOR_INSERT",
    "CUTTING_DIRECTION",
    "LEFT",
    "RIGHT",
    "HEAD_LEFT",
    "HEAD_RIGHT",
    "TOOL_BLOCK_REFERENCE",
    "TOOL_BLOCK_ATTACH_FOR_HOLDER",
];

/// Optional extension values (written only when set).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToolExtensions {
    /// Holder gauge length, assembly gauge length.
    pub gauge_lengths: Option<(f64, f64)>,
    /// Second taper angle, second tip length.
    pub second_taper: Option<(f64, f64)>,
    /// Number of teeth, thread profile angle (degrees).
    pub thread: Option<(u32, f64)>,
    /// Profile radius, lower radius, axial distance, upper radius.
    pub profile: Option<[f64; 4]>,
    /// Shoulder diameter.
    pub shoulder_diameter: Option<f64>,
    /// Maximum cutter diameter.
    pub max_cutter_diameter: Option<f64>,
    /// Chamfer width, chamfer angle (degrees, 0-360).
    pub chamfer: Option<(f64, f64)>,
}

impl ToolExtensions {
    /// Copies every set value of `other` over this one.
    pub fn merge_from(&mut self, other: &ToolExtensions) {
        macro_rules! take {
            ($($f:ident),+) => { $( if other.$f.is_some() { self.$f = other.$f; } )+ };
        }
        take!(
            gauge_lengths,
            second_taper,
            thread,
            profile,
            shoulder_diameter,
            max_cutter_diameter,
            chamfer
        );
    }
}

/// The 0x68-byte block after 0x40b and 0x40e.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct KindBlock {
    /// Manual tool change.
    pub manual_tool_change: bool,
    /// Break control.
    pub break_control: bool,
    /// Secondary length offset.
    pub secondary_length_offset: u32,
    /// Secondary compensation offset.
    pub secondary_compensation_offset: u32,
    /// Not a live tool.
    pub not_live: bool,
    /// Maximum spindle speed.
    pub max_spindle_speed: f64,
    /// Jet diameter.
    pub jet_diameter: f64,
    /// Jet distance.
    pub jet_distance: f64,
}

impl KindBlock {
    /// True when any value that makes the writer use 0x40b is set (with a non-empty tool id).
    #[must_use]
    pub fn is_needed(&self, tool_id: &str) -> bool {
        self.manual_tool_change
            || self.break_control
            || self.not_live
            || self.secondary_length_offset != 0
            || self.secondary_compensation_offset != 0
            || self.max_spindle_speed > 0.0
            || !tool_id.is_empty()
    }
}

/// The numeric form of a tool id: the whole id must be ASCII digits fitting 32 bits,
/// otherwise 0.
#[must_use]
pub fn numeric_tool_id(id: &str) -> u32 {
    if id.is_empty() || !id.bytes().all(|b| b.is_ascii_digit()) {
        return 0;
    }
    id.parse::<u32>().unwrap_or(0)
}

/// The depositing block (0x40f).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DepositingBlock {
    /// Bead width.
    pub bead_width: f64,
    /// Layer thickness.
    pub layer_thickness: f64,
    /// Standoff.
    pub standoff: f64,
}

/// The jet block (0x410).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct JetBlock {
    /// Kerf width.
    pub kerf_width: f64,
    /// Jet diameter.
    pub jet_diameter: f64,
    /// Cut height.
    pub cut_height: f64,
    /// Pierce height.
    pub pierce_height: f64,
    /// Pressure.
    pub pressure: f64,
    /// Pierce time.
    pub pierce_time: f64,
    /// Abrasive flow rate.
    pub abrasive_flow_rate: f64,
    /// Cut power.
    pub cut_power: f64,
    /// Pierce power.
    pub pierce_power: f64,
    /// Assist gas.
    pub assist_gas: String,
    /// Machine quality control.
    pub machine_quality_control: String,
}

/// The 0x9c-byte core of every modern tool.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ToolCore {
    /// Tool type.
    pub tool_type: u32,
    /// Cutter diameter.
    pub cutter_diameter: f64,
    /// Tip diameter.
    pub tip_diameter: f64,
    /// Corner radius.
    pub corner_radius: f64,
    /// Taper angle.
    pub taper_angle: f64,
    /// Flute length.
    pub flute_length: f64,
    /// Shoulder length.
    pub shoulder_length: f64,
    /// Shaft diameter.
    pub shaft_diameter: f64,
    /// Body length.
    pub body_length: f64,
    /// Tool number.
    pub number: u32,
    /// Turret.
    pub turret: u32,
    /// Spindle speed.
    pub rpm: f64,
    /// Clockwise spindle.
    pub clockwise: bool,
    /// Ramping spindle speed.
    pub ramping_rpm: f64,
    /// Surface speed.
    pub surface_speed: f64,
    /// Diameter offset.
    pub diameter_offset: u32,
    /// Length offset.
    pub length_offset: u32,
    /// Compensation offset.
    pub compensation_offset: u32,
    /// Coolant.
    pub coolant: u32,
    /// Number of flutes.
    pub flutes: u32,
    /// Capabilities.
    pub capabilities: u32,
    /// Unit (0 inch, 1 mm).
    pub unit: u32,
    /// Boring bar orientation.
    pub boring_bar_orientation: f64,
    /// Thread pitch.
    pub thread_pitch: f64,
}

/// The turning block (0xdc bytes after 0x40e, the first 0x80 bytes elsewhere).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TurningBlock {
    /// Spindle mode (0 or 1).
    pub spindle_mode: u32,
    /// Insert type.
    pub insert_type: u32,
    /// Insert angle.
    pub insert_angle: f64,
    /// Inscribed circle size.
    pub inscribed_size: f64,
    /// Nose radius.
    pub nose_radius: f64,
    /// Relief angle.
    pub relief_angle: f64,
    /// Tolerance character.
    pub tolerance: u32,
    /// Cross-section character.
    pub cross_section: u32,
    /// Thickness.
    pub thickness: f64,
    /// Holder type.
    pub holder_type: u32,
    /// Clamping character.
    pub clamping: u32,
    /// Hand character.
    pub hand: u32,
    /// Overall length.
    pub overall_length: f64,
    /// Head length.
    pub head_length: f64,
    /// Shank height.
    pub shank_height: f64,
    /// Shank width.
    pub shank_width: f64,
    /// Cutting width.
    pub cutting_width: f64,
    /// Compensation mode.
    pub compensation_mode: u32,
    /// Tool angle.
    pub tool_angle: f64,
    /// Flag.
    pub flag: u32,
    /// Constant field (1).
    pub constant: u32,
    /// Groove width.
    pub groove_width: f64,
    /// Insert width.
    pub insert_width: f64,
    /// Thread pitch.
    pub thread_pitch: f64,
    /// Internal thread.
    pub internal_thread: bool,
    /// Shaft-axis angle.
    pub shaft_axis_angle: f32,
    /// Holder overall length.
    pub holder_overall_length: f64,
    /// Holder head length.
    pub holder_head_length: f64,
    /// Round shank.
    pub round_shank: bool,
    /// Five holder values (the third is the side leading angle).
    pub holder_values: [f64; 5],
}

impl Default for TurningBlock {
    fn default() -> Self {
        TurningBlock {
            spindle_mode: 0,
            insert_type: 0,
            insert_angle: 0.0,
            inscribed_size: 0.0,
            nose_radius: 0.0,
            relief_angle: 0.0,
            tolerance: 0,
            cross_section: 0,
            thickness: 0.0,
            holder_type: 0,
            clamping: 0,
            hand: 0,
            overall_length: 0.0,
            head_length: 0.0,
            shank_height: 0.0,
            shank_width: 0.0,
            cutting_width: 0.0,
            compensation_mode: 1,
            tool_angle: 0.0,
            flag: 0,
            constant: 1,
            groove_width: 0.0,
            insert_width: 0.0,
            thread_pitch: 0.0,
            internal_thread: false,
            shaft_axis_angle: 0.0,
            holder_overall_length: 0.0,
            holder_head_length: 0.0,
            round_shank: false,
            holder_values: [0.0; 5],
        }
    }
}

/// Size of the turning block after 0x40e.
pub const TURNING_BLOCK_FULL: usize = 0xdc;
/// Size of the turning block after the other kind tags.
pub const TURNING_BLOCK_SHORT: usize = 0x80;

/// A named frame: origin, x axis, z axis.
pub type NamedFrame = (String, [[f64; 3]; 3]);

/// Tool-block data (0x418) with its frames and strings.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct ToolBlock {
    /// Has a tool block.
    pub attached: bool,
    /// Half index (0 or 1).
    pub half_index: u32,
    /// Station number.
    pub station: u32,
    /// Spindle inversion.
    pub spindle_inversion: bool,
    /// Maximum rotational speed.
    pub max_rotational_speed: f64,
    /// Stickout.
    pub stickout: f64,
    /// Orientation type.
    pub orientation_type: u32,
    /// Adaptive item size.
    pub adaptive_item_size: f64,
    /// Number of tool attachment points.
    pub tool_attachment_points: i32,
    /// Live tool block.
    pub live: bool,
    /// Gear ratio.
    pub gear_ratio: f64,
    /// Attachment frames (their count is written as the number of attachment points).
    pub frames: Vec<NamedFrame>,
    /// Description.
    pub description: String,
    /// Comment.
    pub comment: String,
    /// Vendor.
    pub vendor: String,
    /// Product id.
    pub product_id: String,
    /// Product link.
    pub product_link: String,
    /// Machine-side connection (written only when set and not the placeholder).
    pub machine_side_connection: String,
}

/// The tool's descriptive strings.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct ToolStrings {
    /// Description.
    pub description: String,
    /// Comment.
    pub comment: String,
    /// Vendor.
    pub vendor: String,
    /// Product id.
    pub product_id: String,
    /// Holder description.
    pub holder_description: String,
    /// Holder comment.
    pub holder_comment: String,
    /// Holder vendor.
    pub holder_vendor: String,
    /// Holder product id.
    pub holder_product_id: String,
    /// Aggregate id (written only when set).
    pub aggregate_id: String,
}

/// One segment of faceted geometry.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MeshSegment {
    /// Class: 0 milling, 1 turning, 2 generic.
    pub class: u32,
    /// Sub-kind within the class.
    pub sub_kind: u32,
    /// Facets: three vertices of normal then position.
    pub facets: Vec<[[f32; 6]; 3]>,
}

/// Faceted holder or tool-block geometry.
#[derive(Clone, Debug, PartialEq)]
pub enum MeshPayload {
    /// The data.
    Data {
        /// To insert centre, to holder MCS, to tool-block MCS (column by column).
        matrices: Box<[[f64; 16]; 3]>,
        /// Segments.
        segments: Vec<MeshSegment>,
        /// Embedded frames by id (ascending): origin, x axis, z axis.
        frames: Vec<(u32, [f64; 9])>,
    },
    /// A reference to geometry of the same kind and name already in the stream.
    Reference,
}

/// A faceted geometry record.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolMesh {
    /// 0 holder, 1 tool block.
    pub kind: u32,
    /// Tolerance (0.01 mm in the tool unit).
    pub tolerance: f64,
    /// Name (never empty).
    pub name: String,
    /// Payload.
    pub payload: MeshPayload,
}

/// Faceting tolerance for a tool unit (0 inch, 1 mm): 0.01 mm.
#[must_use]
pub fn mesh_tolerance(unit: u32) -> f64 {
    if unit == 0 { 0.01 / 25.4 } else { 0.01 }
}

/// A tool of the stream.
#[derive(Clone, Debug, PartialEq)]
pub struct NciTool {
    /// Extension values.
    pub extensions: ToolExtensions,
    /// The 0x40b/0x40e block values.
    pub kind_block: KindBlock,
    /// Depositing values (depositing types).
    pub depositing: DepositingBlock,
    /// Jet values (jet types).
    pub jet: JetBlock,
    /// The tag the tool was read from (0 for a tool built in memory).
    pub source_tag: u32,
    /// Core.
    pub core: ToolCore,
    /// Shaft sections: axial offset, diameter.
    pub shaft: Vec<(f32, f32)>,
    /// Holder sections: axial offset, diameter.
    pub holder: Vec<(f32, f32)>,
    /// Turning block (present exactly for turning types).
    pub turning: Option<TurningBlock>,
    /// Tool block.
    pub tool_block: Option<ToolBlock>,
    /// Strings.
    pub strings: ToolStrings,
    /// Faceted geometry.
    pub meshes: Vec<ToolMesh>,
    /// Tool id.
    pub tool_id: String,
}

impl NciTool {
    /// A milling tool with a core.
    #[must_use]
    pub fn new(core: ToolCore) -> Self {
        NciTool {
            extensions: ToolExtensions::default(),
            kind_block: KindBlock::default(),
            depositing: DepositingBlock::default(),
            jet: JetBlock::default(),
            source_tag: 0,
            core,
            shaft: Vec::new(),
            holder: Vec::new(),
            turning: None,
            tool_block: None,
            strings: ToolStrings::default(),
            meshes: Vec::new(),
            tool_id: String::new(),
        }
    }

    /// The kind tag the writer uses, chosen by the tool type: turning, then depositing,
    /// then jet, then 0x40b when its block or the tool id carries anything, else 0x409.
    #[must_use]
    pub fn kind_tag(&self) -> u32 {
        let t = self.core.tool_type;
        if is_turning_type(t) {
            tag::TURNING
        } else if DEPOSITING_TYPES.contains(&t) {
            tag::DEPOSITING
        } else if JET_TYPES.contains(&t) {
            tag::JET
        } else if self.kind_block.is_needed(&self.tool_id) {
            tag::EXTENDED
        } else {
            tag::PLAIN
        }
    }
}

/// Turning tool types.
pub const TURNING_TYPES: [u32; 5] = [0x16, 0x17, 0x18, 0x19, 0x1a];
/// Depositing tool types (written under 0x40f).
pub const DEPOSITING_TYPES: [u32; 3] = [0x27, 0x28, 0x29];
/// Jet tool types (written under 0x410).
pub const JET_TYPES: [u32; 3] = [0x1d, 0x1e, 0x24];
/// The tool-block-only type, which always carries a 0x418 record.
pub const TOOL_BLOCK_ONLY_TYPE: u32 = 0x2f;

/// True for the turning tool types.
#[must_use]
pub fn is_turning_type(t: u32) -> bool {
    TURNING_TYPES.contains(&t)
}

/// A milling type picked from the geometry, for types the reader does not take as stored:
/// tapered (0x0d) when the taper angle is positive, ball (6) when twice the corner radius
/// exceeds the diameter, bull nose (7) with a corner radius, flat (5) otherwise. "Positive"
/// means at least 1e-9; NaN never is.
#[must_use]
pub fn type_from_geometry(diameter: f64, corner_radius: f64, taper: f64) -> u32 {
    const TOL: f64 = 1e-9;
    if taper >= TOL {
        0x0d
    } else if 2.0 * corner_radius - diameter >= TOL {
        6
    } else if corner_radius >= TOL {
        7
    } else {
        5
    }
}

fn remap(t: u32, threshold: u32, core: &ToolCore) -> u32 {
    if t > threshold {
        type_from_geometry(core.cutter_diameter, core.corner_radius, core.taper_angle)
    } else {
        t
    }
}

fn bool32(b: bool) -> u32 {
    u32::from(b)
}

impl NciWriter {
    fn zeros(&mut self, n: usize) {
        self.buf.extend(std::iter::repeat_n(0u8, n));
    }

    fn wide_param(&mut self, name: &str, value: &str) -> io::Result<()> {
        self.u32(super::tag::PARAM_WSTR);
        self.narrow(&format!("{STRING_PREFIX}{name}"))?;
        self.wide(value)
    }

    fn write_extensions(&mut self, e: &ToolExtensions) {
        if let Some((a, b)) = e.gauge_lengths {
            self.u32(tag::EXT_GAUGE);
            self.f64(a);
            self.f64(b);
        }
        if let Some((a, b)) = e.second_taper {
            self.u32(tag::EXT_SECOND_TAPER);
            self.f64(a);
            self.f64(b);
        }
        if let Some((n, a)) = e.thread {
            self.u32(tag::EXT_THREAD);
            self.u32(n);
            self.f64(a);
        }
        if let Some(p) = e.profile {
            self.u32(tag::EXT_PROFILE);
            for v in p {
                self.f64(v);
            }
        }
        if let Some(v) = e.shoulder_diameter {
            self.u32(tag::EXT_SHOULDER);
            self.f64(v);
        }
        if let Some(v) = e.max_cutter_diameter {
            self.u32(tag::EXT_MAX_DIAMETER);
            self.f64(v);
        }
        if let Some((w, a)) = e.chamfer {
            self.u32(tag::EXT_CHAMFER);
            self.f64(w);
            self.f64(a);
        }
    }

    fn write_kind_block(&mut self, b: &KindBlock, numeric: u32) {
        self.u32(bool32(b.manual_tool_change));
        self.u32(bool32(b.break_control));
        self.u32(b.secondary_length_offset);
        self.u32(b.secondary_compensation_offset);
        self.u32(bool32(b.not_live));
        self.u32(numeric);
        self.zeros(16);
        self.f64(b.max_spindle_speed);
        self.f64(b.jet_diameter);
        self.f64(b.jet_distance);
        self.zeros(40);
    }

    fn write_core(&mut self, c: &ToolCore, shafts: usize, holders: usize) {
        self.u32(c.tool_type);
        for v in [
            c.cutter_diameter,
            c.tip_diameter,
            c.corner_radius,
            c.taper_angle,
            c.flute_length,
            c.shoulder_length,
            c.shaft_diameter,
            c.body_length,
        ] {
            self.f64(v);
        }
        self.u32(c.number);
        self.u32(c.turret);
        self.f64(c.rpm);
        self.u32(bool32(c.clockwise));
        self.f64(c.ramping_rpm);
        self.f64(c.surface_speed);
        self.u32(c.diameter_offset);
        self.u32(c.length_offset);
        self.u32(c.compensation_offset);
        self.u32(c.coolant);
        self.u32(c.flutes);
        self.u32(shafts as u32);
        self.u32(holders as u32);
        self.u32(c.capabilities);
        self.u32(c.unit);
        self.f64(c.boring_bar_orientation);
        self.f64(c.thread_pitch);
    }

    fn write_turning(&mut self, t: &TurningBlock) {
        self.u32(t.spindle_mode);
        self.u32(t.insert_type);
        self.f64(t.insert_angle);
        self.f64(t.inscribed_size);
        self.f64(t.nose_radius);
        self.f64(t.relief_angle);
        self.u32(t.tolerance);
        self.u32(t.cross_section);
        self.f64(t.thickness);
        self.u32(t.holder_type);
        self.u32(t.clamping);
        self.u32(t.hand);
        self.f64(t.overall_length);
        self.f64(t.head_length);
        self.f64(t.shank_height);
        self.f64(t.shank_width);
        self.f64(t.cutting_width);
        self.u32(t.compensation_mode);
        self.f64(t.tool_angle);
        self.u32(t.flag);
        self.u32(t.constant);
        self.f64(t.groove_width);
        self.f64(t.insert_width);
        self.f64(t.thread_pitch);
        self.u32(bool32(t.internal_thread));
        self.f32(t.shaft_axis_angle);
        self.f64(t.holder_overall_length);
        self.f64(t.holder_head_length);
        self.u32(bool32(t.round_shank));
        for v in t.holder_values {
            self.f64(v);
        }
    }

    fn write_tool_block(&mut self, b: &ToolBlock) -> io::Result<()> {
        self.u32(tag::TOOL_BLOCK);
        self.u32(bool32(b.attached));
        self.u32(b.half_index);
        self.u32(b.station);
        self.u32(bool32(b.spindle_inversion));
        self.f64(b.max_rotational_speed);
        self.f64(b.stickout);
        self.u32(b.orientation_type);
        self.zeros(4);
        self.f64(b.adaptive_item_size);
        self.u32(b.frames.len() as u32);
        self.u32(b.tool_attachment_points as u32);
        self.u32(bool32(b.live));
        self.f64(b.gear_ratio);
        self.zeros(32);
        for (name, f) in &b.frames {
            self.u32(super::tag::FRAME);
            self.narrow(name)?;
            self.narrow("")?;
            for v in f {
                self.v3d(*v);
            }
        }
        for (n, v) in [
            ("tool-block-description", &b.description),
            ("tool-block-comment", &b.comment),
            ("tool-block-vendor", &b.vendor),
            ("tool-block-product-id", &b.product_id),
            ("tool-block-product-link", &b.product_link),
        ] {
            self.wide_param(n, v)?;
        }
        if !b.machine_side_connection.is_empty()
            && b.machine_side_connection != UNSPECIFIED_CONNECTION
        {
            self.wide_param(
                "tool-block-machine-side-connection",
                &b.machine_side_connection,
            )?;
        }
        Ok(())
    }

    fn write_mesh(&mut self, m: &ToolMesh) -> io::Result<()> {
        self.u32(tag::GEOMETRY);
        self.u32(m.kind);
        self.u32(u32::from(m.payload == MeshPayload::Reference));
        self.f64(m.tolerance);
        self.wide(&m.name)?;
        if let MeshPayload::Data {
            matrices,
            segments,
            frames,
        } = &m.payload
        {
            self.u32(tag::GEOMETRY_DATA);
            self.u32(1);
            self.f64(m.tolerance);
            for mat in matrices.iter() {
                for v in mat {
                    self.f64(*v);
                }
            }
            self.u32(segments.len() as u32);
            for s in segments {
                self.u32(s.class);
                self.u32(s.sub_kind);
                self.u32(s.facets.len() as u32);
                for f in &s.facets {
                    for vert in f {
                        for v in vert {
                            self.f32(*v);
                        }
                    }
                }
            }
            self.u32(frames.len() as u32);
            for (id, f) in frames {
                self.u32(*id);
                for v in f {
                    self.f64(*v);
                }
            }
            self.u32(tag::GEOMETRY_END);
        }
        Ok(())
    }

    /// Writes a tool in the modern layout.
    ///
    /// # Errors
    /// A string longer than the stream allows.
    pub fn write_tool(&mut self, t: &NciTool) -> io::Result<()> {
        self.write_extensions(&t.extensions);
        let kind = t.kind_tag();
        self.u32(kind);
        let numeric = numeric_tool_id(&t.tool_id);
        match kind {
            tag::EXTENDED | tag::TURNING => self.write_kind_block(&t.kind_block, numeric),
            tag::DEPOSITING => {
                let d = &t.depositing;
                self.u32(numeric);
                self.f64(d.bead_width);
                self.f64(d.layer_thickness);
                self.f64(d.standoff);
            }
            tag::JET => {
                let j = &t.jet;
                for v in [
                    j.kerf_width,
                    j.jet_diameter,
                    j.cut_height,
                    j.pierce_height,
                    0.0,
                    j.pressure,
                    j.pierce_time,
                    j.abrasive_flow_rate,
                    j.cut_power,
                    j.pierce_power,
                ] {
                    self.f64(v);
                }
                self.wide(&j.assist_gas)?;
                self.wide(&j.machine_quality_control)?;
                self.wide(&t.tool_id)?;
            }
            _ => {}
        }
        self.write_core(&t.core, t.shaft.len(), t.holder.len());
        for (a, d) in t.shaft.iter().chain(&t.holder) {
            self.f32(*a);
            self.f32(*d);
        }
        if is_turning_type(t.core.tool_type) {
            self.write_turning(&t.turning.unwrap_or_default());
        }
        match &t.tool_block {
            Some(b) => self.write_tool_block(b)?,
            None if t.core.tool_type == TOOL_BLOCK_ONLY_TYPE => {
                self.write_tool_block(&ToolBlock::default())?
            }
            None => {}
        }
        let s = &t.strings;
        for (n, v) in [
            ("tool-description", &s.description),
            ("tool-comment", &s.comment),
            ("tool-vendor", &s.vendor),
            ("tool-product-id", &s.product_id),
            ("tool-holder-description", &s.holder_description),
            ("tool-holder-comment", &s.holder_comment),
            ("tool-holder-vendor", &s.holder_vendor),
            ("tool-holder-product-id", &s.holder_product_id),
        ] {
            self.wide_param(n, v)?;
        }
        if !s.aggregate_id.is_empty() {
            self.wide_param("tool-aggregate-id", &s.aggregate_id)?;
        }
        for m in &t.meshes {
            self.write_mesh(m)?;
        }
        Ok(())
    }
}

/// The placeholder machine-side connection that is never written.
pub const UNSPECIFIED_CONNECTION: &str = "Unspecified";

/// Reads one extension record into the staging values (applied to the next tool).
pub(super) fn stage_extension(
    t: u32,
    c: &mut Cursor<'_>,
    e: &mut ToolExtensions,
) -> Result<(), NciError> {
    match t {
        tag::EXT_GAUGE => e.gauge_lengths = Some((c.f64()?, c.f64()?)),
        tag::EXT_SECOND_TAPER => e.second_taper = Some((c.f64()?, c.f64()?)),
        tag::EXT_THREAD => e.thread = Some((c.u32()?, c.f64()?)),
        tag::EXT_PROFILE => e.profile = Some([c.f64()?, c.f64()?, c.f64()?, c.f64()?]),
        tag::EXT_SHOULDER => e.shoulder_diameter = Some(c.f64()?),
        tag::EXT_MAX_DIAMETER => e.max_cutter_diameter = Some(c.f64()?),
        _ => e.chamfer = Some((c.f64()?, c.f64()?)),
    }
    Ok(())
}

fn read_kind_block(c: &mut Cursor<'_>) -> Result<(KindBlock, u32), NciError> {
    let manual_tool_change = c.u32()? != 0;
    let break_control = c.u32()? != 0;
    let secondary_length_offset = c.u32()?;
    let secondary_compensation_offset = c.u32()?;
    let not_live = c.u32()? != 0;
    let numeric = c.u32()?;
    c.take(16)?;
    let b = KindBlock {
        manual_tool_change,
        break_control,
        secondary_length_offset,
        secondary_compensation_offset,
        not_live,
        max_spindle_speed: c.f64()?,
        jet_diameter: c.f64()?,
        jet_distance: c.f64()?,
    };
    c.take(40)?;
    Ok((b, numeric))
}

fn read_core(c: &mut Cursor<'_>) -> Result<(ToolCore, usize, usize), NciError> {
    let tool_type = c.u32()?;
    let mut g = [0.0; 8];
    for v in &mut g {
        *v = c.f64()?;
    }
    let mut core = ToolCore {
        tool_type,
        cutter_diameter: g[0],
        tip_diameter: g[1],
        corner_radius: g[2],
        taper_angle: g[3],
        flute_length: g[4],
        shoulder_length: g[5],
        shaft_diameter: g[6],
        body_length: g[7],
        number: c.u32()?,
        turret: c.u32()?,
        rpm: c.f64()?,
        clockwise: c.u32()? != 0,
        ramping_rpm: c.f64()?,
        surface_speed: c.f64()?,
        diameter_offset: c.u32()?,
        length_offset: c.u32()?,
        compensation_offset: c.u32()?,
        coolant: c.u32()?,
        flutes: c.u32()?,
        ..ToolCore::default()
    };
    let shafts = c.u32()? as usize;
    let holders = c.u32()? as usize;
    core.capabilities = c.u32()?;
    core.unit = c.u32()?;
    core.boring_bar_orientation = c.f64()?;
    core.thread_pitch = c.f64()?;
    Ok((core, shafts, holders))
}

fn read_pairs(c: &mut Cursor<'_>, n: usize) -> Result<Vec<(f32, f32)>, NciError> {
    (0..n).map(|_| Ok((c.f32()?, c.f32()?))).collect()
}

fn read_turning(c: &mut Cursor<'_>, full: bool, t: u32) -> Result<TurningBlock, NciError> {
    let mut b = TurningBlock {
        spindle_mode: c.u32()?,
        insert_type: c.u32()?,
        insert_angle: c.f64()?,
        inscribed_size: c.f64()?,
        nose_radius: c.f64()?,
        relief_angle: c.f64()?,
        tolerance: c.u32()?,
        cross_section: c.u32()?,
        thickness: c.f64()?,
        holder_type: c.u32()?,
        clamping: c.u32()?,
        hand: c.u32()?,
        overall_length: c.f64()?,
        head_length: c.f64()?,
        shank_height: c.f64()?,
        shank_width: c.f64()?,
        cutting_width: c.f64()?,
        compensation_mode: c.u32()?,
        tool_angle: c.f64()?,
        flag: c.u32()?,
        constant: c.u32()?,
        ..TurningBlock::default()
    };
    if b.spindle_mode > 1 {
        return Err(NciError::BadValue(t));
    }
    if full {
        b.groove_width = c.f64()?;
        b.insert_width = c.f64()?;
        b.thread_pitch = c.f64()?;
        b.internal_thread = c.u32()? != 0;
        b.shaft_axis_angle = c.f32()?;
        b.holder_overall_length = c.f64()?;
        b.holder_head_length = c.f64()?;
        b.round_shank = c.u32()? != 0;
        for v in &mut b.holder_values {
            *v = c.f64()?;
        }
    }
    Ok(b)
}

fn read_tool_block(c: &mut Cursor<'_>) -> Result<ToolBlock, NciError> {
    let mut b = ToolBlock {
        attached: c.u32()? != 0,
        half_index: c.u32()?,
        station: c.u32()?,
        spindle_inversion: c.u32()? != 0,
        max_rotational_speed: c.f64()?,
        stickout: c.f64()?,
        orientation_type: c.u32()?,
        ..ToolBlock::default()
    };
    c.take(4)?;
    b.adaptive_item_size = c.f64()?;
    let n = c.i32()?.max(0);
    b.tool_attachment_points = c.i32()?;
    b.live = c.u32()? != 0;
    b.gear_ratio = c.f64()?;
    c.take(32)?;
    for _ in 0..n {
        if c.u32()? != super::tag::FRAME {
            return Err(NciError::BadValue(tag::TOOL_BLOCK));
        }
        let name = c.narrow()?;
        let _base = c.narrow()?;
        b.frames.push((name, [c.v3d()?, c.v3d()?, c.v3d()?]));
    }
    Ok(b)
}

fn read_mesh(c: &mut Cursor<'_>) -> Result<ToolMesh, NciError> {
    let kind = c.u32()?;
    let reference = c.u32()? == 1;
    let tolerance = c.f64()?;
    let name = c.wide()?;
    if name.is_empty() {
        return Err(NciError::BadValue(tag::GEOMETRY));
    }
    let payload = if reference {
        MeshPayload::Reference
    } else {
        if c.u32()? != tag::GEOMETRY_DATA || c.u32()? != 1 {
            return Err(NciError::BadValue(tag::GEOMETRY_DATA));
        }
        let _tol = c.f64()?;
        let mut matrices = [[0.0; 16]; 3];
        for m in &mut matrices {
            for v in m.iter_mut() {
                *v = c.f64()?;
            }
        }
        let ns = c.u32()?;
        let mut segments = Vec::new();
        for _ in 0..ns {
            let class = c.u32()?;
            let sub_kind = c.u32()?;
            let nf = c.u32()?;
            let mut facets = Vec::new();
            for _ in 0..nf {
                let mut f = [[0.0f32; 6]; 3];
                for vert in &mut f {
                    for v in vert.iter_mut() {
                        *v = c.f32()?;
                    }
                }
                facets.push(f);
            }
            segments.push(MeshSegment {
                class,
                sub_kind,
                facets,
            });
        }
        let nfr = c.u32()?;
        let mut frames = Vec::new();
        for _ in 0..nfr {
            let id = c.u32()?;
            let mut f = [0.0; 9];
            for v in &mut f {
                *v = c.f64()?;
            }
            frames.push((id, f));
        }
        if c.u32()? != tag::GEOMETRY_END {
            return Err(NciError::BadValue(tag::GEOMETRY_END));
        }
        MeshPayload::Data {
            matrices: Box::new(matrices),
            segments,
            frames,
        }
    };
    Ok(ToolMesh {
        kind,
        tolerance,
        name,
        payload,
    })
}

fn apply_string(t: &mut NciTool, name: &str, value: String) {
    let Some(key) = name.strip_prefix(STRING_PREFIX) else {
        return;
    };
    let s = &mut t.strings;
    let slot = match key {
        "tool-description" => &mut s.description,
        "tool-comment" => &mut s.comment,
        "tool-vendor" => &mut s.vendor,
        "tool-product-id" => &mut s.product_id,
        "tool-holder-description" => &mut s.holder_description,
        "tool-holder-comment" => &mut s.holder_comment,
        "tool-holder-vendor" => &mut s.holder_vendor,
        "tool-holder-product-id" => &mut s.holder_product_id,
        "tool-aggregate-id" => &mut s.aggregate_id,
        _ => {
            let Some(b) = t.tool_block.as_mut() else {
                return;
            };
            match key {
                "tool-block-description" => &mut b.description,
                "tool-block-comment" => &mut b.comment,
                "tool-block-vendor" => &mut b.vendor,
                "tool-block-product-id" => &mut b.product_id,
                "tool-block-product-link" => &mut b.product_link,
                "tool-block-machine-side-connection" => &mut b.machine_side_connection,
                _ => return,
            }
        }
    };
    *slot = value;
}

fn read_tail(c: &mut Cursor<'_>, tool: &mut NciTool) -> Result<(), NciError> {
    while c.p < c.b.len() {
        let save = c.p;
        match c.u32()? {
            tag::TOOL_BLOCK => tool.tool_block = Some(read_tool_block(c)?),
            tag::GEOMETRY => tool.meshes.push(read_mesh(c)?),
            super::tag::PARAM_WSTR => {
                let name = c.narrow()?;
                let value = c.wide()?;
                apply_string(tool, &name, value);
            }
            _ => {
                c.p = save;
                break;
            }
        }
    }
    Ok(())
}

/// Reads a tool after its kind tag, then its tail records (0x418, 0x419, wide string
/// parameters), and merges the staged extension values. The tag that ends the tool is left
/// unread for the main loop.
///
/// Types above 0x30 (modern tags) or 0x14 (legacy tags) are replaced by a milling type picked
/// from the geometry. Turning blocks follow only modern tags and 0x406, for turning types.
pub(super) fn read_tool(
    t: u32,
    c: &mut Cursor<'_>,
    staging: &mut ToolExtensions,
) -> Result<NciTool, NciError> {
    let mut kind_block = KindBlock::default();
    let mut depositing = DepositingBlock::default();
    let mut jet = JetBlock::default();
    let mut numeric: Option<u32> = None;
    let mut jet_id = String::new();
    match t {
        tag::EXTENDED | tag::TURNING => {
            let (b, n) = read_kind_block(c)?;
            kind_block = b;
            numeric = Some(n);
        }
        tag::DEPOSITING => {
            numeric = Some(c.u32()?);
            depositing = DepositingBlock {
                bead_width: c.f64()?,
                layer_thickness: c.f64()?,
                standoff: c.f64()?,
            };
        }
        tag::JET => {
            let mut v = [0.0; 10];
            for x in &mut v {
                *x = c.f64()?;
            }
            jet = JetBlock {
                kerf_width: v[0],
                jet_diameter: v[1],
                cut_height: v[2],
                pierce_height: v[3],
                pressure: v[5],
                pierce_time: v[6],
                abrasive_flow_rate: v[7],
                cut_power: v[8],
                pierce_power: v[9],
                assist_gas: c.wide()?,
                machine_quality_control: c.wide()?,
            };
            jet_id = c.wide()?;
        }
        _ => {}
    }
    let modern = (tag::PLAIN..=tag::JET).contains(&t);
    let mut tool = if modern {
        let (core, ns, nh) = read_core(c)?;
        let mut tool = NciTool::new(core);
        tool.shaft = read_pairs(c, ns)?;
        tool.holder = read_pairs(c, nh)?;
        tool
    } else {
        read_legacy_body(t, c)?
    };
    let threshold = if modern { 0x30 } else { 0x14 };
    if t != tag::LEGACY_F32 {
        tool.core.tool_type = remap(tool.core.tool_type, threshold, &tool.core);
    }
    if (modern || t == tag::LEGACY_FULL) && is_turning_type(tool.core.tool_type) {
        let full = t == tag::TURNING;
        tool.turning = Some(read_turning(c, full, t)?);
    }
    tool.source_tag = t;
    tool.kind_block = kind_block;
    tool.depositing = depositing;
    tool.jet = jet;
    tool.tool_id = match numeric {
        Some(n) => n.to_string(),
        None if t == tag::JET => jet_id,
        None if modern => String::new(),
        None => format!("T{}", tool.core.number),
    };
    read_tail(c, &mut tool)?;
    if tool.tool_id.is_empty() {
        tool.tool_id = tool.core.number.to_string();
    }
    tool.extensions.merge_from(staging);
    *staging = ToolExtensions::default();
    Ok(tool)
}

/// The fixed block and pairs of a legacy record.
///
/// 0x15: seven floats (cutter diameter, corner radius, taper, flute length, shoulder length,
/// shaft diameter, body length), number, float rpm, diameter and length offsets, coolant
/// (9 and above read as 0), flutes, holder count, capabilities, unit; its type comes from the
/// geometry. 0x16: a type, then the same. 0x17: a type, eight doubles as in the core, number,
/// double rpm, diameter and length offsets, coolant, flutes, holder count, capabilities, unit;
/// 0x19 adds the boring-bar orientation, 0x1a the thread pitch, 0x1b a shaft count before the
/// holder count with shaft pairs before the holder pairs, and 0x406 is 0x1b with the
/// compensation offset set to the number.
fn read_legacy_body(t: u32, c: &mut Cursor<'_>) -> Result<NciTool, NciError> {
    let mut core = ToolCore {
        clockwise: true,
        ..ToolCore::default()
    };
    let (shafts, holders);
    if t == tag::LEGACY_F32 || t == tag::LEGACY_F32_TYPED {
        let typed = if t == tag::LEGACY_F32_TYPED {
            Some(c.u32()?)
        } else {
            None
        };
        let mut g = [0.0f64; 7];
        for v in &mut g {
            *v = f64::from(c.f32()?);
        }
        core.cutter_diameter = g[0];
        core.corner_radius = g[1];
        core.taper_angle = g[2];
        core.flute_length = g[3];
        core.shoulder_length = g[4];
        core.shaft_diameter = g[5];
        core.body_length = g[6];
        core.number = c.u32()?;
        core.rpm = f64::from(c.f32()?);
        core.diameter_offset = c.u32()?;
        core.length_offset = c.u32()?;
        let coolant = c.u32()?;
        core.coolant = if coolant >= 9 { 0 } else { coolant };
        core.flutes = c.u32()?;
        shafts = 0;
        holders = c.u32()? as usize;
        core.capabilities = c.u32()?;
        core.unit = c.u32()?;
        core.tool_type = match typed {
            Some(ty) => ty,
            None => type_from_geometry(core.cutter_diameter, core.corner_radius, core.taper_angle),
        };
        core.clockwise = typed != Some(0x10);
    } else {
        core.tool_type = c.u32()?;
        let mut g = [0.0; 8];
        for v in &mut g {
            *v = c.f64()?;
        }
        core.cutter_diameter = g[0];
        core.tip_diameter = g[1];
        core.corner_radius = g[2];
        core.taper_angle = g[3];
        core.flute_length = g[4];
        core.shoulder_length = g[5];
        core.shaft_diameter = g[6];
        core.body_length = g[7];
        core.number = c.u32()?;
        core.rpm = c.f64()?;
        core.diameter_offset = c.u32()?;
        core.length_offset = c.u32()?;
        core.coolant = c.u32()?;
        core.flutes = c.u32()?;
        shafts = if matches!(t, tag::LEGACY_F64_SHAFT | tag::LEGACY_FULL) {
            c.u32()? as usize
        } else {
            0
        };
        holders = c.u32()? as usize;
        core.capabilities = c.u32()?;
        core.unit = c.u32()?;
        if t != tag::LEGACY_F64 {
            core.boring_bar_orientation = c.f64()?;
        }
        if !matches!(t, tag::LEGACY_F64 | tag::LEGACY_F64_ORIENTATION) {
            core.thread_pitch = c.f64()?;
        }
        if t == tag::LEGACY_FULL {
            core.compensation_offset = core.number;
        }
    }
    let mut tool = NciTool::new(core);
    tool.shaft = read_pairs(c, shafts)?;
    tool.holder = read_pairs(c, holders)?;
    Ok(tool)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nci::{NciRecord, NciWriter, read};

    fn core(tool_type: u32) -> ToolCore {
        ToolCore {
            tool_type,
            cutter_diameter: 6.0,
            corner_radius: 0.5,
            flute_length: 20.0,
            number: 7,
            rpm: 8000.0,
            clockwise: true,
            unit: 1,
            ..ToolCore::default()
        }
    }

    fn round_trip(t: &NciTool) -> (Vec<u8>, NciTool) {
        let mut w = NciWriter::new();
        w.write(&NciRecord::Tool(Box::new(t.clone()))).unwrap();
        w.write(&NciRecord::SectionEnd).unwrap();
        let bytes = w.into_bytes();
        let recs = read(&bytes).unwrap();
        assert_eq!(recs.len(), 2, "the tool ends at the next record");
        assert_eq!(recs[1], NciRecord::SectionEnd);
        match &recs[0] {
            NciRecord::Tool(r) => (bytes, (**r).clone()),
            other => panic!("not a tool: {other:?}"),
        }
    }

    #[test]
    fn kind_tag_follows_the_tool_type() {
        let mut t = NciTool::new(core(5));
        assert_eq!(t.kind_tag(), tag::PLAIN);
        t.tool_id = "12".into();
        assert_eq!(t.kind_tag(), tag::EXTENDED);
        t.tool_id.clear();
        t.kind_block.max_spindle_speed = 1.0;
        assert_eq!(t.kind_tag(), tag::EXTENDED);
        for (ty, want) in [
            (0x16, tag::TURNING),
            (0x1a, tag::TURNING),
            (0x27, tag::DEPOSITING),
            (0x29, tag::DEPOSITING),
            (0x1d, tag::JET),
            (0x24, tag::JET),
        ] {
            assert_eq!(NciTool::new(core(ty)).kind_tag(), want, "type {ty}");
        }
    }

    #[test]
    fn numeric_ids_accept_only_plain_digits() {
        assert_eq!(numeric_tool_id("42"), 42);
        assert_eq!(numeric_tool_id(""), 0);
        assert_eq!(numeric_tool_id("+4"), 0);
        assert_eq!(numeric_tool_id("4 "), 0);
        assert_eq!(numeric_tool_id("T4"), 0);
        assert_eq!(numeric_tool_id("4294967295"), u32::MAX);
        assert_eq!(numeric_tool_id("4294967296"), 0);
    }

    #[test]
    fn plain_tool_round_trips_with_strings_and_extensions() {
        let mut t = NciTool::new(core(7));
        t.shaft = vec![(0.0, 6.0)];
        t.holder = vec![(30.0, 20.0), (50.0, 32.0)];
        t.extensions.thread = Some((3, 60.0));
        t.extensions.chamfer = Some((1.0, 45.0));
        t.strings.description = "bull nose".into();
        t.strings.holder_vendor = "acme".into();
        let (bytes, r) = round_trip(&t);
        // Extensions come before the kind tag.
        let after_header = NAMESPACE_LEN + 4 + 3;
        assert_eq!(
            u32::from_le_bytes(bytes[after_header..after_header + 4].try_into().unwrap()),
            tag::EXT_THREAD
        );
        assert_eq!(r.source_tag, tag::PLAIN);
        assert_eq!(r.core, t.core);
        assert_eq!(r.shaft, t.shaft);
        assert_eq!(r.holder, t.holder);
        assert_eq!(r.extensions, t.extensions);
        assert_eq!(r.strings, t.strings);
        // A plain tool without an id takes its number.
        assert_eq!(r.tool_id, "7");
        assert!(r.turning.is_none());
    }

    const NAMESPACE_LEN: usize = 4 + crate::nci::NAMESPACE.len();

    #[test]
    fn extended_and_turning_blocks() {
        let mut t = NciTool::new(core(5));
        t.tool_id = "abc".into();
        t.kind_block.manual_tool_change = true;
        t.kind_block.max_spindle_speed = 12000.0;
        let (_, r) = round_trip(&t);
        assert_eq!(r.source_tag, tag::EXTENDED);
        assert_eq!(r.kind_block, t.kind_block);
        // A non-numeric id is written as 0 and comes back as "0".
        assert_eq!(r.tool_id, "0");

        let mut tt = NciTool::new(core(0x16));
        tt.tool_id = "31".into();
        tt.turning = Some(TurningBlock {
            nose_radius: 0.8,
            groove_width: 3.0,
            holder_values: [0.0, 0.0, 95.0, 0.0, 0.0],
            ..TurningBlock::default()
        });
        let (bytes, r) = round_trip(&tt);
        assert_eq!(r.source_tag, tag::TURNING);
        assert_eq!(r.turning, tt.turning);
        assert_eq!(r.tool_id, "31");
        // Kind block 0x68 + core 0x9c + turning 0xdc + 8 strings.
        let strings: usize = [
            "tool-description",
            "tool-comment",
            "tool-vendor",
            "tool-product-id",
            "tool-holder-description",
            "tool-holder-comment",
            "tool-holder-vendor",
            "tool-holder-product-id",
        ]
        .iter()
        .map(|n| 4 + 4 + STRING_PREFIX.len() + n.len() + 4)
        .sum();
        assert_eq!(
            bytes.len(),
            NAMESPACE_LEN + 7 + 4 + 0x68 + 0x9c + TURNING_BLOCK_FULL + strings + 4
        );
    }

    #[test]
    fn turning_spindle_mode_must_be_zero_or_one() {
        let mut tt = NciTool::new(core(0x18));
        tt.turning = Some(TurningBlock {
            spindle_mode: 2,
            ..TurningBlock::default()
        });
        let mut w = NciWriter::new();
        w.write(&NciRecord::Tool(Box::new(tt))).unwrap();
        assert_eq!(read(&w.into_bytes()), Err(NciError::BadValue(tag::TURNING)));
    }

    #[test]
    fn depositing_and_jet() {
        let mut d = NciTool::new(core(0x28));
        d.tool_id = "5".into();
        d.depositing = DepositingBlock {
            bead_width: 1.2,
            layer_thickness: 0.4,
            standoff: 10.0,
        };
        let (_, r) = round_trip(&d);
        assert_eq!(r.source_tag, tag::DEPOSITING);
        assert_eq!(r.depositing, d.depositing);
        assert_eq!(r.tool_id, "5");

        let mut j = NciTool::new(core(0x1d));
        j.jet = JetBlock {
            kerf_width: 0.9,
            pressure: 3800.0,
            assist_gas: "air".into(),
            ..JetBlock::default()
        };
        let (_, r) = round_trip(&j);
        assert_eq!(r.source_tag, tag::JET);
        assert_eq!(r.jet, j.jet);
        // An empty jet id is filled from the number.
        assert_eq!(r.tool_id, "7");
    }

    #[test]
    fn modern_types_above_0x30_are_picked_from_geometry() {
        let mut c = core(0x31);
        c.corner_radius = 3.0; // 2r == d: not a ball.
        let (_, r) = round_trip(&NciTool::new(c));
        assert_eq!(r.core.tool_type, 7);
        assert_eq!(type_from_geometry(6.0, 3.0 + 1e-6, 0.0), 6);
        assert_eq!(type_from_geometry(6.0, 0.0, 1.0), 0x0d);
        assert_eq!(type_from_geometry(6.0, 0.0, 0.0), 5);
        assert_eq!(type_from_geometry(6.0, f64::NAN, f64::NAN), 5);
        // 0x30 itself is kept.
        let (_, r) = round_trip(&NciTool::new(core(0x30)));
        assert_eq!(r.core.tool_type, 0x30);
    }

    #[test]
    fn tool_block_frames_strings_and_connection_placeholder() {
        let mut t = NciTool::new(core(5));
        t.tool_block = Some(ToolBlock {
            attached: true,
            station: 3,
            gear_ratio: 2.0,
            frames: vec![(
                "TOOL_BLOCK_REFERENCE".into(),
                [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            )],
            description: "block".into(),
            machine_side_connection: UNSPECIFIED_CONNECTION.into(),
            ..ToolBlock::default()
        });
        let (_, r) = round_trip(&t);
        let b = r.tool_block.unwrap();
        assert_eq!(b.frames, t.tool_block.as_ref().unwrap().frames);
        assert_eq!(b.description, "block");
        assert_eq!(b.station, 3);
        // The placeholder is not written, so it reads back empty.
        assert_eq!(b.machine_side_connection, "");

        let mut t2 = t.clone();
        t2.tool_block.as_mut().unwrap().machine_side_connection = "HSK63".into();
        assert_eq!(
            round_trip(&t2)
                .1
                .tool_block
                .unwrap()
                .machine_side_connection,
            "HSK63"
        );

        // The tool-block-only type always carries a block.
        let (_, r) = round_trip(&NciTool::new(core(TOOL_BLOCK_ONLY_TYPE)));
        assert!(r.tool_block.is_some());
    }

    #[test]
    fn tool_block_frame_count_must_match() {
        let mut w = NciWriter::new();
        w.write(&NciRecord::Tool(Box::new(NciTool::new(core(5)))))
            .unwrap();
        let mut bytes = w.into_bytes();
        // Append a tool-block record announcing one frame but followed by a section end.
        bytes.extend_from_slice(&tag::TOOL_BLOCK.to_le_bytes());
        let mut block = vec![0u8; 100];
        block[0x30..0x34].copy_from_slice(&1u32.to_le_bytes());
        bytes.extend_from_slice(&block);
        bytes.extend_from_slice(&crate::nci::tag::SECTION_END.to_le_bytes());
        assert_eq!(read(&bytes), Err(NciError::BadValue(tag::TOOL_BLOCK)));
    }

    #[test]
    fn meshes_data_and_reference() {
        let mut t = NciTool::new(core(5));
        let mut m = [[0.0; 16]; 3];
        for (i, mat) in m.iter_mut().enumerate() {
            mat[0] = 1.0;
            mat[5] = 1.0;
            mat[10] = 1.0;
            mat[15] = 1.0;
            mat[12] = i as f64;
        }
        t.meshes = vec![
            ToolMesh {
                kind: 0,
                tolerance: mesh_tolerance(1),
                name: "holder".into(),
                payload: MeshPayload::Data {
                    matrices: Box::new(m),
                    segments: vec![MeshSegment {
                        class: 0,
                        sub_kind: 2,
                        facets: vec![[
                            [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                            [0.0, 0.0, 1.0, 1.0, 0.0, 0.0],
                            [0.0, 0.0, 1.0, 0.0, 1.0, 0.0],
                        ]],
                    }],
                    frames: vec![(7, [0.0; 9])],
                },
            },
            ToolMesh {
                kind: 0,
                tolerance: mesh_tolerance(1),
                name: "holder".into(),
                payload: MeshPayload::Reference,
            },
        ];
        let (_, r) = round_trip(&t);
        assert_eq!(r.meshes, t.meshes);
        assert!((mesh_tolerance(0) - 0.01 / 25.4).abs() < 1e-18);

        let mut empty = t.clone();
        empty.meshes.truncate(1);
        empty.meshes[0].name.clear();
        let mut w = NciWriter::new();
        w.write(&NciRecord::Tool(Box::new(empty))).unwrap();
        assert_eq!(
            read(&w.into_bytes()),
            Err(NciError::BadValue(tag::GEOMETRY))
        );
    }

    #[test]
    fn staged_extensions_before_a_later_tool() {
        // Extension records before the kind tag reach the tool; unknown wide strings are
        // dropped.
        let mut w = NciWriter::new();
        let mut t = NciTool::new(core(5));
        t.extensions.shoulder_diameter = Some(5.5);
        w.write(&NciRecord::Tool(Box::new(t))).unwrap();
        w.write(&NciRecord::ParamStr {
            name: format!("{STRING_PREFIX}tool-unknown"),
            value: "x".into(),
            wide: true,
        })
        .unwrap();
        let recs = read(&w.into_bytes()).unwrap();
        assert_eq!(recs.len(), 1);
        let NciRecord::Tool(r) = &recs[0] else {
            panic!()
        };
        assert_eq!(r.extensions.shoulder_diameter, Some(5.5));
    }

    fn legacy_f64_bytes(t: u32, tool_type: u32, shafts: u32, holders: u32) -> Vec<u8> {
        let mut b = Vec::new();
        b.extend_from_slice(&t.to_le_bytes());
        b.extend_from_slice(&tool_type.to_le_bytes());
        for v in [10.0f64, 0.0, 1.0, 0.0, 25.0, 30.0, 10.0, 60.0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(&4u32.to_le_bytes()); // number
        b.extend_from_slice(&5000.0f64.to_le_bytes());
        for v in [4u32, 4, 1, 3] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        if matches!(t, tag::LEGACY_F64_SHAFT | tag::LEGACY_FULL) {
            b.extend_from_slice(&shafts.to_le_bytes());
        }
        b.extend_from_slice(&holders.to_le_bytes());
        b.extend_from_slice(&0u32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        if t != tag::LEGACY_F64 {
            b.extend_from_slice(&90.0f64.to_le_bytes());
        }
        if !matches!(t, tag::LEGACY_F64 | tag::LEGACY_F64_ORIENTATION) {
            b.extend_from_slice(&1.5f64.to_le_bytes());
        }
        for i in 0..shafts + holders {
            b.extend_from_slice(&(i as f32).to_le_bytes());
            b.extend_from_slice(&8.0f32.to_le_bytes());
        }
        b
    }

    fn stream(body: &[u8]) -> Vec<u8> {
        let mut bytes = NciWriter::new().into_bytes();
        bytes.extend_from_slice(body);
        bytes
    }

    #[test]
    fn legacy_double_records() {
        for (t, size) in [
            (tag::LEGACY_F64, 0x6c),
            (tag::LEGACY_F64_ORIENTATION, 0x74),
            (tag::LEGACY_F64_PITCH, 0x7c),
            (tag::LEGACY_F64_SHAFT, 0x80),
            (tag::LEGACY_FULL, 0x80),
        ] {
            let body = legacy_f64_bytes(t, 5, 1, 2);
            let pairs = if matches!(t, tag::LEGACY_F64_SHAFT | tag::LEGACY_FULL) {
                3
            } else {
                2
            };
            let body = if pairs == 2 {
                legacy_f64_bytes(t, 5, 0, 2)
            } else {
                body
            };
            assert_eq!(body.len(), 4 + size + pairs * 8, "tag {t:#x}");
            let recs = read(&stream(&body)).unwrap();
            let NciRecord::Tool(r) = &recs[0] else {
                panic!()
            };
            assert_eq!(r.tool_id, "T4");
            assert_eq!(r.core.cutter_diameter, 10.0);
            assert_eq!(r.holder.len(), 2);
            assert_eq!(
                r.core.compensation_offset,
                if t == tag::LEGACY_FULL { 4 } else { 0 }
            );
        }
        // Legacy types above 0x14 come from the geometry (r = 1 < d/2: bull nose).
        let recs = read(&stream(&legacy_f64_bytes(tag::LEGACY_F64, 0x15, 0, 0))).unwrap();
        let NciRecord::Tool(r) = &recs[0] else {
            panic!()
        };
        assert_eq!(r.core.tool_type, 7);
    }

    #[test]
    fn legacy_float_record_infers_its_type() {
        let mut b = Vec::new();
        b.extend_from_slice(&tag::LEGACY_F32.to_le_bytes());
        for v in [6.0f32, 3.5, 0.0, 20.0, 25.0, 6.0, 50.0] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        b.extend_from_slice(&9u32.to_le_bytes());
        b.extend_from_slice(&3000.0f32.to_le_bytes());
        for v in [9u32, 9, 12, 2, 0, 0, 1] {
            b.extend_from_slice(&v.to_le_bytes());
        }
        assert_eq!(b.len(), 4 + 0x40);
        let recs = read(&stream(&b)).unwrap();
        let NciRecord::Tool(r) = &recs[0] else {
            panic!()
        };
        assert_eq!(r.core.tool_type, 6);
        assert_eq!(r.core.coolant, 0, "coolant 9 and above reads as 0");
        assert_eq!(r.tool_id, "T9");
        assert!(r.core.clockwise);
    }
}
