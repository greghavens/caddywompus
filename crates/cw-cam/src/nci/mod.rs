//! Compact NCI: the binary intermediate NC stream handed to the post engine.
//!
//! Every record is a 4-byte little-endian tag followed by its payload (no record length).
//! Strings are a 4-byte length then the bytes (narrow) or UTF-16LE units (wide); motion
//! geometry is 32-bit floats, parameters, points, frames and axis values are doubles.

pub mod context;
pub mod tool;

use std::io;

pub use context::NciContext;
pub use tool::NciTool;

/// Format namespace written in the header.
pub const NAMESPACE: &str = "http://www.cimco-software.com/namespace/nc/format/compact-nci";
/// Parameter URI that sets the writer's force-tool-change flag.
pub const FORCE_TOOL_CHANGE: &str =
    "http://www.cimco-software.com/namespace/nc/parameter/force-tool-change";
/// Longest string the writer accepts (in units).
pub const MAX_STRING: usize = 0x20000;

/// Record tags.
pub mod tag {
    /// Narrow string parameter.
    pub const PARAM_STR: u32 = 0x0a;
    /// Wide string parameter.
    pub const PARAM_WSTR: u32 = 0x0b;
    /// Integer parameter.
    pub const PARAM_INT: u32 = 0x0c;
    /// Float parameter (reader only; delivered as a double).
    pub const PARAM_FLOAT: u32 = 0x0d;
    /// Stock box.
    pub const STOCK: u32 = 0x0e;
    /// Double parameter.
    pub const PARAM_DOUBLE: u32 = 0x0f;
    /// Narrow comment.
    pub const COMMENT: u32 = 0x10;
    /// Wide comment.
    pub const WCOMMENT: u32 = 0x11;
    /// Point parameter.
    pub const PARAM_POINT: u32 = 0x12;
    /// Section start.
    pub const SECTION: u32 = 0x1e;
    /// Section end.
    pub const SECTION_END: u32 = 0x1f;
    /// Tool change.
    pub const TOOL_CHANGE: u32 = 0x20;
    /// Linear.
    pub const LINEAR: u32 = 0x64;
    /// Rapid.
    pub const RAPID: u32 = 0x65;
    /// Dwell.
    pub const DWELL: u32 = 0x66;
    /// Spindle speed.
    pub const SPINDLE_SPEED: u32 = 0x67;
    /// Coolant.
    pub const COOLANT: u32 = 0x68;
    /// Counter-clockwise arc.
    pub const CCW_ARC: u32 = 0x6e;
    /// Clockwise arc.
    pub const CW_ARC: u32 = 0x6f;
    /// Counter-clockwise full circle.
    pub const CCW_CIRCLE: u32 = 0x70;
    /// Clockwise full circle.
    pub const CW_CIRCLE: u32 = 0x71;
    /// Circular with signed sweep.
    pub const CIRCULAR: u32 = 0x72;
    /// 5-axis linear.
    pub const LINEAR_5D: u32 = 0x78;
    /// 5-axis rapid.
    pub const RAPID_5D: u32 = 0x79;
    /// 5-axis linear with tool frame and contact normal.
    pub const LINEAR_5D_FRAME: u32 = 0x7a;
    /// 5-axis rapid with tool frame and contact normal.
    pub const RAPID_5D_FRAME: u32 = 0x7b;
    /// Command.
    pub const COMMAND: u32 = 0x82;
    /// Machine command.
    pub const MACHINE_COMMAND: u32 = 0x83;
    /// Linear extrusion.
    pub const LINEAR_EXTRUDE: u32 = 0x8c;
    /// Circular extrusion.
    pub const CIRCULAR_EXTRUDE: u32 = 0x96;
    /// Counter-clockwise arc extrusion.
    pub const CCW_ARC_EXTRUDE: u32 = 0x97;
    /// Clockwise arc extrusion.
    pub const CW_ARC_EXTRUDE: u32 = 0x98;
    /// Narrow pass-through.
    pub const PASS_THROUGH: u32 = 0xc8;
    /// Wide pass-through.
    pub const WPASS_THROUGH: u32 = 0xc9;
    /// Group start.
    pub const GROUP: u32 = 0x12c;
    /// Group end.
    pub const GROUP_END: u32 = 0x12d;
    /// Machine axis ordering.
    pub const AXIS_ORDERING: u32 = 0x190;
    /// Machine axis values.
    pub const AXIS_VALUES: u32 = 0x191;
    /// Tagged frame.
    pub const FRAME: u32 = 0x1f4;
}

/// Arc direction/kind of the arc records sharing one layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArcKind {
    /// Counter-clockwise arc.
    CcwArc,
    /// Clockwise arc.
    CwArc,
    /// Counter-clockwise circle.
    CcwCircle,
    /// Clockwise circle.
    CwCircle,
}

impl ArcKind {
    fn tag(self) -> u32 {
        match self {
            ArcKind::CcwArc => tag::CCW_ARC,
            ArcKind::CwArc => tag::CW_ARC,
            ArcKind::CcwCircle => tag::CCW_CIRCLE,
            ArcKind::CwCircle => tag::CW_CIRCLE,
        }
    }
}

/// A Compact NCI record.
#[derive(Clone, Debug, PartialEq)]
pub enum NciRecord {
    /// Machining context (the tag follows from its contents).
    Context(NciContext),
    /// A tool with its extension, tail and geometry records.
    Tool(Box<NciTool>),
    /// String parameter (narrow or wide).
    ParamStr {
        /// Name.
        name: String,
        /// Value.
        value: String,
        /// Written as UTF-16.
        wide: bool,
    },
    /// Integer parameter.
    ParamInt(String, i32),
    /// Double parameter.
    ParamDouble(String, f64),
    /// Point parameter.
    ParamPoint(String, [f64; 3]),
    /// Stock corners.
    Stock([f32; 3], [f32; 3]),
    /// Comment (narrow or wide).
    Comment(String, bool),
    /// Section start.
    Section,
    /// Section end.
    SectionEnd,
    /// Tool change.
    ToolChange,
    /// Linear move.
    Linear {
        /// End.
        end: [f32; 3],
        /// Feed.
        feed: f32,
        /// Flags.
        flags: u32,
    },
    /// Rapid move.
    Rapid {
        /// End.
        end: [f32; 3],
        /// Flags.
        flags: u32,
    },
    /// Dwell.
    Dwell {
        /// Time.
        time: f32,
        /// Flags.
        flags: u32,
    },
    /// Spindle speed.
    SpindleSpeed(f32),
    /// Coolant and level.
    Coolant(u32, u32),
    /// Arc or circle.
    Arc {
        /// Kind.
        kind: ArcKind,
        /// End.
        end: [f32; 3],
        /// Centre.
        center: [f32; 3],
        /// Plane normal.
        normal: [f32; 3],
        /// Feed.
        feed: f32,
        /// Flags.
        flags: u32,
    },
    /// Circular with signed sweep.
    Circular {
        /// End.
        end: [f32; 3],
        /// Centre.
        center: [f32; 3],
        /// Normal.
        normal: [f32; 3],
        /// Signed sweep.
        sweep: f32,
        /// Feed.
        feed: f32,
        /// Flags.
        flags: u32,
    },
    /// 5-axis linear.
    Linear5D {
        /// End.
        end: [f32; 3],
        /// Tool direction.
        direction: [f32; 3],
        /// Feed.
        feed: f32,
        /// Flags.
        flags: u32,
    },
    /// 5-axis rapid.
    Rapid5D {
        /// End.
        end: [f32; 3],
        /// Tool direction.
        direction: [f32; 3],
        /// Flags.
        flags: u32,
    },
    /// 5-axis linear with tool z, x and contact normal.
    Linear5DFrame {
        /// End.
        end: [f32; 3],
        /// Tool axis.
        z: [f32; 3],
        /// Tool x.
        x: [f32; 3],
        /// Contact normal.
        n: [f32; 3],
        /// Feed.
        feed: f32,
        /// Flags.
        flags: u32,
    },
    /// 5-axis rapid with tool z, x and contact normal.
    Rapid5DFrame {
        /// End.
        end: [f32; 3],
        /// Tool axis.
        z: [f32; 3],
        /// Tool x.
        x: [f32; 3],
        /// Contact normal.
        n: [f32; 3],
        /// Flags.
        flags: u32,
    },
    /// Command (`COMMAND_*`).
    Command(u32),
    /// Machine command code.
    MachineCommand(u32),
    /// Linear extrusion (no flags).
    LinearExtrude {
        /// End.
        end: [f32; 3],
        /// Feed.
        feed: f32,
        /// Extrusion.
        extrusion: f32,
    },
    /// Circular extrusion.
    CircularExtrude {
        /// End.
        end: [f32; 3],
        /// Centre.
        center: [f32; 3],
        /// Normal.
        normal: [f32; 3],
        /// Signed sweep.
        sweep: f32,
        /// Feed.
        feed: f32,
        /// Extrusion.
        extrusion: f32,
        /// Flags.
        flags: u32,
    },
    /// Arc extrusion (clockwise when `cw`).
    ArcExtrude {
        /// Clockwise.
        cw: bool,
        /// End.
        end: [f32; 3],
        /// Centre.
        center: [f32; 3],
        /// Normal.
        normal: [f32; 3],
        /// Feed.
        feed: f32,
        /// Extrusion.
        extrusion: f32,
        /// Flags.
        flags: u32,
    },
    /// Pass-through text (narrow or wide).
    PassThrough(String, bool),
    /// Group start.
    Group(String),
    /// Group end.
    GroupEnd,
    /// Machine axis ordering (name, part id).
    AxisOrdering(Vec<(String, String)>),
    /// Machine axis values.
    AxisValues(Vec<f64>),
    /// Tagged frame: tag, base tag, origin, x axis, z axis.
    Frame {
        /// Tag.
        tag: String,
        /// Base tag.
        base: String,
        /// Origin, x axis, z axis.
        frame: [[f64; 3]; 3],
    },
}

/// Writer of a Compact NCI stream.
#[derive(Debug)]
pub struct NciWriter {
    buf: Vec<u8>,
    force_tool_change: bool,
}

fn too_long() -> io::Error {
    io::Error::other("a string is too long for the intermediate NC stream")
}

impl NciWriter {
    /// Starts a stream with its header: namespace, version 1 and the revision triplet 2 4 0.
    #[must_use]
    pub fn new() -> Self {
        let mut w = NciWriter {
            buf: Vec::new(),
            force_tool_change: false,
        };
        w.narrow(NAMESPACE).expect("namespace fits");
        w.u32(1);
        w.buf.extend_from_slice(&[2, 4, 0]);
        w
    }

    /// True when a force-tool-change parameter set the flag (cleared by a section start).
    #[must_use]
    pub fn force_tool_change(&self) -> bool {
        self.force_tool_change
    }

    fn u32(&mut self, v: u32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn f32(&mut self, v: f32) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn f64(&mut self, v: f64) {
        self.buf.extend_from_slice(&v.to_le_bytes());
    }

    fn v3f(&mut self, v: [f32; 3]) {
        for x in v {
            self.f32(x);
        }
    }

    fn v3d(&mut self, v: [f64; 3]) {
        for x in v {
            self.f64(x);
        }
    }

    fn narrow(&mut self, s: &str) -> io::Result<()> {
        if s.len() > MAX_STRING {
            return Err(too_long());
        }
        self.u32(s.len() as u32);
        self.buf.extend_from_slice(s.as_bytes());
        Ok(())
    }

    fn wide(&mut self, s: &str) -> io::Result<()> {
        let units: Vec<u16> = s.encode_utf16().collect();
        if units.len() > MAX_STRING {
            return Err(too_long());
        }
        self.u32(units.len() as u32);
        for u in units {
            self.buf.extend_from_slice(&u.to_le_bytes());
        }
        Ok(())
    }

    fn text(&mut self, s: &str, wide: bool) -> io::Result<()> {
        if wide { self.wide(s) } else { self.narrow(s) }
    }

    /// Writes one record.
    ///
    /// # Errors
    /// A string longer than [`MAX_STRING`] units.
    pub fn write(&mut self, r: &NciRecord) -> io::Result<()> {
        match r {
            NciRecord::Context(c) => self.write_context(c),
            NciRecord::Tool(t) => self.write_tool(t)?,
            NciRecord::ParamStr { name, value, wide } => {
                self.u32(if *wide {
                    tag::PARAM_WSTR
                } else {
                    tag::PARAM_STR
                });
                self.narrow(name)?;
                self.text(value, *wide)?;
            }
            NciRecord::ParamInt(name, v) => {
                self.u32(tag::PARAM_INT);
                self.narrow(name)?;
                self.buf.extend_from_slice(&v.to_le_bytes());
                if name == FORCE_TOOL_CHANGE {
                    self.force_tool_change = *v != 0;
                }
            }
            NciRecord::ParamDouble(name, v) => {
                self.u32(tag::PARAM_DOUBLE);
                self.narrow(name)?;
                self.f64(*v);
            }
            NciRecord::ParamPoint(name, p) => {
                self.u32(tag::PARAM_POINT);
                self.narrow(name)?;
                self.v3d(*p);
            }
            NciRecord::Stock(a, b) => {
                self.u32(tag::STOCK);
                self.v3f(*a);
                self.v3f(*b);
            }
            NciRecord::Comment(t, wide) => {
                self.u32(if *wide { tag::WCOMMENT } else { tag::COMMENT });
                self.text(t, *wide)?;
            }
            NciRecord::Section => {
                self.u32(tag::SECTION);
                self.buf.extend_from_slice(&[0u8; 12]);
                self.force_tool_change = false;
            }
            NciRecord::SectionEnd => self.u32(tag::SECTION_END),
            NciRecord::ToolChange => self.u32(tag::TOOL_CHANGE),
            NciRecord::Linear { end, feed, flags } => {
                self.u32(tag::LINEAR);
                self.v3f(*end);
                self.f32(*feed);
                self.u32(*flags);
            }
            NciRecord::Rapid { end, flags } => {
                self.u32(tag::RAPID);
                self.v3f(*end);
                self.u32(*flags);
            }
            NciRecord::Dwell { time, flags } => {
                self.u32(tag::DWELL);
                self.f32(*time);
                self.u32(*flags);
            }
            NciRecord::SpindleSpeed(s) => {
                self.u32(tag::SPINDLE_SPEED);
                self.f32(*s);
            }
            NciRecord::Coolant(c, l) => {
                self.u32(tag::COOLANT);
                self.u32(*c);
                self.u32(*l);
            }
            NciRecord::Arc {
                kind,
                end,
                center,
                normal,
                feed,
                flags,
            } => {
                self.u32(kind.tag());
                self.v3f(*end);
                self.v3f(*center);
                self.v3f(*normal);
                self.f32(*feed);
                self.u32(*flags);
            }
            NciRecord::Circular {
                end,
                center,
                normal,
                sweep,
                feed,
                flags,
            } => {
                self.u32(tag::CIRCULAR);
                self.v3f(*end);
                self.v3f(*center);
                self.v3f(*normal);
                self.f32(*sweep);
                self.f32(*feed);
                self.u32(*flags);
            }
            NciRecord::Linear5D {
                end,
                direction,
                feed,
                flags,
            } => {
                self.u32(tag::LINEAR_5D);
                self.v3f(*end);
                self.v3f(*direction);
                self.f32(*feed);
                self.u32(*flags);
            }
            NciRecord::Rapid5D {
                end,
                direction,
                flags,
            } => {
                self.u32(tag::RAPID_5D);
                self.v3f(*end);
                self.v3f(*direction);
                self.u32(*flags);
            }
            NciRecord::Linear5DFrame {
                end,
                z,
                x,
                n,
                feed,
                flags,
            } => {
                self.u32(tag::LINEAR_5D_FRAME);
                for v in [end, z, x, n] {
                    self.v3f(*v);
                }
                self.f32(*feed);
                self.u32(*flags);
            }
            NciRecord::Rapid5DFrame {
                end,
                z,
                x,
                n,
                flags,
            } => {
                self.u32(tag::RAPID_5D_FRAME);
                for v in [end, z, x, n] {
                    self.v3f(*v);
                }
                self.u32(*flags);
            }
            NciRecord::Command(c) => {
                self.u32(tag::COMMAND);
                self.u32(*c);
            }
            NciRecord::MachineCommand(c) => {
                self.u32(tag::MACHINE_COMMAND);
                self.u32(*c);
            }
            NciRecord::LinearExtrude {
                end,
                feed,
                extrusion,
            } => {
                self.u32(tag::LINEAR_EXTRUDE);
                self.v3f(*end);
                self.f32(*feed);
                self.f32(*extrusion);
            }
            NciRecord::CircularExtrude {
                end,
                center,
                normal,
                sweep,
                feed,
                extrusion,
                flags,
            } => {
                self.u32(tag::CIRCULAR_EXTRUDE);
                self.v3f(*end);
                self.v3f(*center);
                self.v3f(*normal);
                self.f32(*sweep);
                self.f32(*feed);
                self.f32(*extrusion);
                self.u32(*flags);
            }
            NciRecord::ArcExtrude {
                cw,
                end,
                center,
                normal,
                feed,
                extrusion,
                flags,
            } => {
                self.u32(if *cw {
                    tag::CW_ARC_EXTRUDE
                } else {
                    tag::CCW_ARC_EXTRUDE
                });
                self.v3f(*end);
                self.v3f(*center);
                self.v3f(*normal);
                self.f32(*feed);
                self.f32(*extrusion);
                self.u32(*flags);
            }
            NciRecord::PassThrough(t, wide) => {
                self.u32(if *wide {
                    tag::WPASS_THROUGH
                } else {
                    tag::PASS_THROUGH
                });
                self.text(t, *wide)?;
            }
            NciRecord::Group(uri) => {
                self.u32(tag::GROUP);
                self.narrow(uri)?;
            }
            NciRecord::GroupEnd => self.u32(tag::GROUP_END),
            NciRecord::AxisOrdering(list) => {
                self.u32(tag::AXIS_ORDERING);
                self.u32(list.len() as u32);
                for (n, p) in list {
                    self.narrow(n)?;
                    self.narrow(p)?;
                }
            }
            NciRecord::AxisValues(v) => {
                self.u32(tag::AXIS_VALUES);
                self.u32(v.len() as u32);
                for x in v {
                    self.f64(*x);
                }
            }
            NciRecord::Frame {
                tag: t,
                base,
                frame,
            } => {
                self.u32(tag::FRAME);
                self.narrow(t)?;
                self.narrow(base)?;
                for v in frame {
                    self.v3d(*v);
                }
            }
        }
        Ok(())
    }

    /// The stream bytes.
    #[must_use]
    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }
}

impl Default for NciWriter {
    fn default() -> Self {
        Self::new()
    }
}

/// Why reading failed.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum NciError {
    /// The header is not a Compact NCI header this reader accepts.
    BadHeader,
    /// A tag this reader does not know (alignment is lost, so the import fails).
    UnknownTag(u32),
    /// The stream ended inside a record.
    Truncated,
    /// A field of the record with this tag holds a value the reader refuses.
    BadValue(u32),
}

struct Cursor<'a> {
    b: &'a [u8],
    p: usize,
}

impl Cursor<'_> {
    fn take(&mut self, n: usize) -> Result<&[u8], NciError> {
        if self.p + n > self.b.len() {
            return Err(NciError::Truncated);
        }
        let s = &self.b[self.p..self.p + n];
        self.p += n;
        Ok(s)
    }
    fn u32(&mut self) -> Result<u32, NciError> {
        Ok(u32::from_le_bytes(
            self.take(4)?.try_into().map_err(|_| NciError::Truncated)?,
        ))
    }
    fn i32(&mut self) -> Result<i32, NciError> {
        Ok(self.u32()? as i32)
    }
    fn f32(&mut self) -> Result<f32, NciError> {
        Ok(f32::from_le_bytes(
            self.take(4)?.try_into().map_err(|_| NciError::Truncated)?,
        ))
    }
    fn f64(&mut self) -> Result<f64, NciError> {
        Ok(f64::from_le_bytes(
            self.take(8)?.try_into().map_err(|_| NciError::Truncated)?,
        ))
    }
    fn v3f(&mut self) -> Result<[f32; 3], NciError> {
        Ok([self.f32()?, self.f32()?, self.f32()?])
    }
    fn v3d(&mut self) -> Result<[f64; 3], NciError> {
        Ok([self.f64()?, self.f64()?, self.f64()?])
    }
    fn narrow(&mut self) -> Result<String, NciError> {
        let n = self.u32()? as usize;
        Ok(String::from_utf8_lossy(self.take(n)?).into_owned())
    }
    fn wide(&mut self) -> Result<String, NciError> {
        let n = self.u32()? as usize;
        let raw = self.take(n * 2)?;
        let units: Vec<u16> = raw
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| u16::from_le_bytes([c[0], c[1]]))
            .collect();
        Ok(String::from_utf16_lossy(&units))
    }
}

/// Accepts a header: the namespace must match, version 1, and the revision triplet's major
/// below 2, or 2 with a minor of at most 4 (the third byte is not checked).
fn read_header(c: &mut Cursor<'_>) -> Result<(), NciError> {
    let ns = c.narrow().map_err(|_| NciError::BadHeader)?;
    let version = c.u32().map_err(|_| NciError::BadHeader)?;
    let t = c.take(3).map_err(|_| NciError::BadHeader)?;
    let (major, minor) = (t[0], t[1]);
    if ns != NAMESPACE || version != 1 || !(major < 2 || (major == 2 && minor <= 4)) {
        return Err(NciError::BadHeader);
    }
    Ok(())
}

/// Reads a whole stream.
///
/// # Errors
/// A rejected header, an unknown tag or a truncated record.
pub fn read(bytes: &[u8]) -> Result<Vec<NciRecord>, NciError> {
    let mut c = Cursor { b: bytes, p: 0 };
    read_header(&mut c)?;
    let mut out = Vec::new();
    let mut staging = tool::ToolExtensions::default();
    while c.p < c.b.len() {
        let t = c.u32()?;
        if tool::is_extension_tag(t) {
            tool::stage_extension(t, &mut c, &mut staging)?;
            continue;
        }
        if tool::is_tool_tag(t) {
            out.push(NciRecord::Tool(Box::new(tool::read_tool(
                t,
                &mut c,
                &mut staging,
            )?)));
            continue;
        }
        if context::is_context_tag(t) {
            out.push(NciRecord::Context(context::read_context(t, &mut c)?));
            continue;
        }
        let r = match t {
            tag::PARAM_STR | tag::PARAM_WSTR => {
                let name = c.narrow()?;
                let wide = t == tag::PARAM_WSTR;
                let value = if wide { c.wide()? } else { c.narrow()? };
                NciRecord::ParamStr { name, value, wide }
            }
            tag::PARAM_INT => {
                let n = c.narrow()?;
                NciRecord::ParamInt(n, c.i32()?)
            }
            tag::PARAM_FLOAT => {
                let n = c.narrow()?;
                NciRecord::ParamDouble(n, f64::from(c.f32()?))
            }
            tag::PARAM_DOUBLE => {
                let n = c.narrow()?;
                NciRecord::ParamDouble(n, c.f64()?)
            }
            tag::PARAM_POINT => {
                let n = c.narrow()?;
                NciRecord::ParamPoint(n, c.v3d()?)
            }
            tag::STOCK => NciRecord::Stock(c.v3f()?, c.v3f()?),
            tag::COMMENT => NciRecord::Comment(c.narrow()?, false),
            tag::WCOMMENT => NciRecord::Comment(c.wide()?, true),
            tag::SECTION => {
                c.take(12)?;
                NciRecord::Section
            }
            tag::SECTION_END => NciRecord::SectionEnd,
            tag::TOOL_CHANGE => NciRecord::ToolChange,
            tag::LINEAR => NciRecord::Linear {
                end: c.v3f()?,
                feed: c.f32()?,
                flags: c.u32()?,
            },
            tag::RAPID => NciRecord::Rapid {
                end: c.v3f()?,
                flags: c.u32()?,
            },
            tag::DWELL => NciRecord::Dwell {
                time: c.f32()?,
                flags: c.u32()?,
            },
            tag::SPINDLE_SPEED => NciRecord::SpindleSpeed(c.f32()?),
            tag::COOLANT => NciRecord::Coolant(c.u32()?, c.u32()?),
            tag::CCW_ARC | tag::CW_ARC | tag::CCW_CIRCLE | tag::CW_CIRCLE => NciRecord::Arc {
                kind: match t {
                    tag::CCW_ARC => ArcKind::CcwArc,
                    tag::CW_ARC => ArcKind::CwArc,
                    tag::CCW_CIRCLE => ArcKind::CcwCircle,
                    _ => ArcKind::CwCircle,
                },
                end: c.v3f()?,
                center: c.v3f()?,
                normal: c.v3f()?,
                feed: c.f32()?,
                flags: c.u32()?,
            },
            tag::CIRCULAR => NciRecord::Circular {
                end: c.v3f()?,
                center: c.v3f()?,
                normal: c.v3f()?,
                sweep: c.f32()?,
                feed: c.f32()?,
                flags: c.u32()?,
            },
            tag::LINEAR_5D => NciRecord::Linear5D {
                end: c.v3f()?,
                direction: c.v3f()?,
                feed: c.f32()?,
                flags: c.u32()?,
            },
            tag::RAPID_5D => NciRecord::Rapid5D {
                end: c.v3f()?,
                direction: c.v3f()?,
                flags: c.u32()?,
            },
            tag::LINEAR_5D_FRAME => NciRecord::Linear5DFrame {
                end: c.v3f()?,
                z: c.v3f()?,
                x: c.v3f()?,
                n: c.v3f()?,
                feed: c.f32()?,
                flags: c.u32()?,
            },
            tag::RAPID_5D_FRAME => NciRecord::Rapid5DFrame {
                end: c.v3f()?,
                z: c.v3f()?,
                x: c.v3f()?,
                n: c.v3f()?,
                flags: c.u32()?,
            },
            tag::COMMAND => NciRecord::Command(c.u32()?),
            tag::MACHINE_COMMAND => NciRecord::MachineCommand(c.u32()?),
            tag::LINEAR_EXTRUDE => NciRecord::LinearExtrude {
                end: c.v3f()?,
                feed: c.f32()?,
                extrusion: c.f32()?,
            },
            tag::CIRCULAR_EXTRUDE => NciRecord::CircularExtrude {
                end: c.v3f()?,
                center: c.v3f()?,
                normal: c.v3f()?,
                sweep: c.f32()?,
                feed: c.f32()?,
                extrusion: c.f32()?,
                flags: c.u32()?,
            },
            tag::CCW_ARC_EXTRUDE | tag::CW_ARC_EXTRUDE => NciRecord::ArcExtrude {
                cw: t == tag::CW_ARC_EXTRUDE,
                end: c.v3f()?,
                center: c.v3f()?,
                normal: c.v3f()?,
                feed: c.f32()?,
                extrusion: c.f32()?,
                flags: c.u32()?,
            },
            tag::PASS_THROUGH => NciRecord::PassThrough(c.narrow()?, false),
            tag::WPASS_THROUGH => NciRecord::PassThrough(c.wide()?, true),
            tag::GROUP => NciRecord::Group(c.narrow()?),
            tag::GROUP_END => NciRecord::GroupEnd,
            tag::AXIS_ORDERING => {
                let n = c.u32()?;
                let mut list = Vec::new();
                for _ in 0..n {
                    let name = c.narrow()?;
                    list.push((name, c.narrow()?));
                }
                NciRecord::AxisOrdering(list)
            }
            tag::AXIS_VALUES => {
                let n = c.u32()?;
                NciRecord::AxisValues((0..n).map(|_| c.f64()).collect::<Result<_, _>>()?)
            }
            tag::FRAME => NciRecord::Frame {
                tag: c.narrow()?,
                base: c.narrow()?,
                frame: [c.v3d()?, c.v3d()?, c.v3d()?],
            },
            other => return Err(NciError::UnknownTag(other)),
        };
        out.push(r);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> Vec<NciRecord> {
        vec![
            NciRecord::ParamStr {
                name: "a".into(),
                value: "b".into(),
                wide: false,
            },
            NciRecord::ParamStr {
                name: "w".into(),
                value: "été".into(),
                wide: true,
            },
            NciRecord::ParamInt(FORCE_TOOL_CHANGE.into(), 1),
            NciRecord::ParamDouble("d".into(), 0.1),
            NciRecord::ParamPoint("p".into(), [1.0, 2.0, 3.0]),
            NciRecord::Stock([0.0; 3], [1.0, 2.0, 3.0]),
            NciRecord::Comment("c".into(), false),
            NciRecord::Comment("ç".into(), true),
            NciRecord::Section,
            NciRecord::ToolChange,
            NciRecord::Rapid {
                end: [0.0, 0.0, 5.0],
                flags: 0,
            },
            NciRecord::Linear {
                end: [1.0, 0.0, 0.0],
                feed: 1000.0,
                flags: 0x2_0000,
            },
            NciRecord::Dwell {
                time: 2.0,
                flags: 0,
            },
            NciRecord::SpindleSpeed(12000.0),
            NciRecord::Coolant(1, 0),
            NciRecord::Arc {
                kind: ArcKind::CwArc,
                end: [2.0, 0.0, 0.0],
                center: [1.5, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                feed: 500.0,
                flags: 0,
            },
            NciRecord::Circular {
                end: [2.0, 0.0, 0.0],
                center: [1.5, 0.0, 0.0],
                normal: [0.0, 0.0, 1.0],
                sweep: -3.0,
                feed: 500.0,
                flags: 0,
            },
            NciRecord::Linear5D {
                end: [0.0; 3],
                direction: [0.0, 0.0, 1.0],
                feed: 1.0,
                flags: 0,
            },
            NciRecord::Rapid5D {
                end: [0.0; 3],
                direction: [0.0, 1.0, 0.0],
                flags: 0,
            },
            NciRecord::Linear5DFrame {
                end: [0.0; 3],
                z: [0.0, 0.0, 1.0],
                x: [1.0, 0.0, 0.0],
                n: [0.0, 1.0, 0.0],
                feed: 2.0,
                flags: 3,
            },
            NciRecord::Rapid5DFrame {
                end: [0.0; 3],
                z: [0.0, 0.0, 1.0],
                x: [1.0, 0.0, 0.0],
                n: [0.0, 1.0, 0.0],
                flags: 3,
            },
            NciRecord::Command(5),
            NciRecord::MachineCommand(8),
            NciRecord::LinearExtrude {
                end: [1.0; 3],
                feed: 1.0,
                extrusion: 0.5,
            },
            NciRecord::CircularExtrude {
                end: [1.0; 3],
                center: [0.0; 3],
                normal: [0.0, 0.0, 1.0],
                sweep: 1.0,
                feed: 1.0,
                extrusion: 0.5,
                flags: 0,
            },
            NciRecord::ArcExtrude {
                cw: true,
                end: [1.0; 3],
                center: [0.0; 3],
                normal: [0.0, 0.0, 1.0],
                feed: 1.0,
                extrusion: 0.5,
                flags: 0,
            },
            NciRecord::PassThrough("M0".into(), false),
            NciRecord::PassThrough("M1".into(), true),
            NciRecord::Group("g".into()),
            NciRecord::GroupEnd,
            NciRecord::AxisOrdering(vec![("X".into(), "x".into())]),
            NciRecord::AxisValues(vec![1.5]),
            NciRecord::Frame {
                tag: "WorkCS".into(),
                base: String::new(),
                frame: [[0.0; 3], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
            },
            NciRecord::SectionEnd,
        ]
    }

    #[test]
    fn round_trip_and_layout() {
        let mut w = NciWriter::new();
        for r in sample() {
            w.write(&r).unwrap();
            if matches!(r, NciRecord::ParamInt(..)) {
                assert!(w.force_tool_change());
            }
            if r == NciRecord::Section {
                assert!(!w.force_tool_change());
            }
        }
        let bytes = w.into_bytes();
        assert_eq!(&bytes[0..4], &(NAMESPACE.len() as u32).to_le_bytes());
        assert_eq!(NAMESPACE.len(), 61);
        assert_eq!(&bytes[65..72], &[1, 0, 0, 0, 2, 4, 0]);
        // The first record follows the header.
        assert_eq!(&bytes[72..76], &tag::PARAM_STR.to_le_bytes());
        assert_eq!(read(&bytes).unwrap(), sample());
    }

    #[test]
    fn arc_end_point_precedes_center() {
        let mut w = NciWriter::new();
        let start = w.buf.len();
        w.write(&NciRecord::Arc {
            kind: ArcKind::CcwArc,
            end: [7.0, 0.0, 0.0],
            center: [9.0, 0.0, 0.0],
            normal: [0.0, 0.0, 1.0],
            feed: 1.0,
            flags: 0,
        })
        .unwrap();
        let b = w.into_bytes();
        assert_eq!(&b[start..start + 4], &0x6eu32.to_le_bytes());
        assert_eq!(&b[start + 4..start + 8], &7.0f32.to_le_bytes());
        assert_eq!(b.len() - start, 4 + 36 + 4 + 4);
    }

    #[test]
    fn header_acceptance() {
        let mk = |ns: &str, v: u32, t: [u8; 3]| {
            let mut b = (ns.len() as u32).to_le_bytes().to_vec();
            b.extend_from_slice(ns.as_bytes());
            b.extend_from_slice(&v.to_le_bytes());
            b.extend_from_slice(&t);
            b
        };
        assert!(read(&mk(NAMESPACE, 1, [2, 4, 9])).is_ok());
        assert!(read(&mk(NAMESPACE, 1, [1, 99, 0])).is_ok());
        assert_eq!(read(&mk(NAMESPACE, 1, [2, 5, 0])), Err(NciError::BadHeader));
        assert_eq!(read(&mk(NAMESPACE, 1, [3, 0, 0])), Err(NciError::BadHeader));
        assert_eq!(read(&mk(NAMESPACE, 2, [2, 4, 0])), Err(NciError::BadHeader));
        assert_eq!(
            read(&mk("urn:other", 1, [2, 4, 0])),
            Err(NciError::BadHeader)
        );
        let mut b = mk(NAMESPACE, 1, [2, 4, 0]);
        b.extend_from_slice(&0x0du32.to_le_bytes());
        b.extend_from_slice(&1u32.to_le_bytes());
        b.push(b'f');
        b.extend_from_slice(&0.5f32.to_le_bytes());
        assert_eq!(
            read(&b).unwrap(),
            vec![NciRecord::ParamDouble("f".into(), 0.5)]
        );
        b.extend_from_slice(&0x9999u32.to_le_bytes());
        assert_eq!(read(&b), Err(NciError::UnknownTag(0x9999)));
        let mut w = NciWriter::new();
        assert!(
            w.write(&NciRecord::Comment("x".repeat(MAX_STRING + 1), false))
                .is_err()
        );
    }
}
